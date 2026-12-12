"""Continuous freedrive path recording, deterministic conditioning, and durable cell/paths storage.

Captures joint trajectories q(t) (with timestamps and optional measured joint torques tau(t)) at the controller's
telemetry rate while freedrive is active, conditions them deterministically using Python's standard library only:
  1. Trim leading and trailing stationary dead-time (|dq| < eps) while keeping exact onset and end poses.
  2. Smooth hand-tremor jitter with a zero-phase Savitzky-Golay filter preserving start and end poses EXACTLY.
  3. Simplify with adaptive joint-space & 3D TCP-space Ramer-Douglas-Peucker (RDP) to a bounded tolerance
     (default 1.5 mm TCP / 0.5 deg joint).
  4. Compute exact path metrics (sample count -> knot count, 3D TCP arc length, max joint swing, duration,
     minimum clearance, and whole-path collision preview).

Saved durably in cell/paths/<name>.json with atomic writes and revision checks, matching cell/programs/.
Standard library only.
"""
from __future__ import annotations

import copy
import json
import math
import os
import tempfile
import threading
import time

import cell as cellmod
import kinematics as kin
import planner as plannermod

VERSION = 1
DEFAULT_TRIM_EPS_DEG = 0.08
DEFAULT_SMOOTH_WINDOW = 5
DEFAULT_TOL_MM = 1.5
DEFAULT_TOL_DEG = 0.5
MIN_TOL_MM, MAX_TOL_MM = 0.05, 50.0
MIN_TOL_DEG, MAX_TOL_DEG = 0.05, 15.0
MAX_RAW_SAMPLES = 60000  # 10 min at 100 Hz
MAX_KNOTS = 1000
MIN_MOTION_DEG = 0.15  # less total motion than this is considered stationary


class PathError(Exception):
    """Fail-closed validation, conditioning, recording, or storage error for recorded paths."""


def _finite(value, what, low=None, high=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise PathError(f"Unsupported {what}: {value!r} (expected a finite number).")
    v = float(value)
    if low is not None and v < low:
        raise PathError(f"Unsupported {what}: {v:g} (must be at least {low:g}).")
    if high is not None and v > high:
        raise PathError(f"Unsupported {what}: {v:g} (must be at most {high:g}).")
    return v


def check_tolerances(tol_mm=None, tol_deg=None):
    """Validate simplification tolerances fail-closed."""
    t_mm = DEFAULT_TOL_MM if tol_mm is None else _finite(tol_mm, "simplify tolerance (mm)", MIN_TOL_MM, MAX_TOL_MM)
    t_deg = DEFAULT_TOL_DEG if tol_deg is None else _finite(tol_deg, "simplify tolerance (deg)", MIN_TOL_DEG, MAX_TOL_DEG)
    return t_mm, t_deg


def _sanitize_sample(sample, index):
    if not isinstance(sample, dict):
        raise PathError(f"Sample {index} must be an object with 'q_deg' and 't_s'.")
    q = sample.get("q_deg")
    if not isinstance(q, (list, tuple)) or len(q) != 6:
        raise PathError(f"Sample {index} must have 6 joint angles in 'q_deg'.")
    q_clean = [_finite(v, f"sample {index} J{j + 1} (deg)", -360.0, 360.0) for j, v in enumerate(q)]
    t_s = _finite(sample.get("t_s", 0.0), f"sample {index} timestamp (s)", 0.0, 86400.0)
    out = {"q_deg": q_clean, "t_s": t_s}
    tau = sample.get("tau_nm")
    if tau is not None:
        if not isinstance(tau, (list, tuple)) or len(tau) != 6:
            raise PathError(f"Sample {index} 'tau_nm' must be 6 numbers when present.")
        if all(not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(v) for v in tau):
            out["tau_nm"] = [float(v) for v in tau]
    return out


def _max_joint_diff(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def _joint_chord_error(q, a, b):
    """Worst-joint distance (deg) from q to the joint-space segment a -> b."""
    d = [y - x for x, y in zip(a, b)]
    dd = sum(v * v for v in d)
    s = 0.0 if dd < 1e-12 else max(0.0, min(1.0, sum((qi - ai) * di for qi, ai, di in zip(q, a, d)) / dd))
    return max(abs(qi - (ai + s * di)) for qi, ai, di in zip(q, a, d)), s


def _tcp_chord_error(p, a, b):
    """3D Euclidean distance (mm) from point p to segment a -> b."""
    d = [y - x for x, y in zip(a, b)]
    dd = sum(v * v for v in d)
    s = 0.0 if dd < 1e-12 else max(0.0, min(1.0, sum((pi - ai) * di for pi, ai, di in zip(p, a, d)) / dd))
    return math.dist(p, [ai + s * di for ai, di in zip(a, d)])


def trim_dead_time(samples, eps_deg=DEFAULT_TRIM_EPS_DEG):
    """Trim leading and trailing stationary dead-time (|dq| < eps_deg).

    Keeps the last stationary sample immediately before motion begins and the first stationary sample where
    motion finishes, preserving the exact start and end poses and re-zeroing t_s to 0.0.
    """
    if len(samples) < 2:
        return [copy.deepcopy(s) for s in samples]
    q_start = samples[0]["q_deg"]
    first_moving = None
    for i in range(1, len(samples)):
        if _max_joint_diff(samples[i]["q_deg"], q_start) >= eps_deg:
            first_moving = i
            break
    if first_moving is None:
        return [copy.deepcopy(samples[0]), copy.deepcopy(samples[-1])]
    start_idx = max(0, first_moving - 1)

    q_end = samples[-1]["q_deg"]
    last_moving = None
    for i in range(len(samples) - 2, start_idx - 1, -1):
        if _max_joint_diff(samples[i]["q_deg"], q_end) >= eps_deg:
            last_moving = i
            break
    end_idx = len(samples) - 1 if last_moving is None else min(len(samples) - 1, last_moving + 1)
    if end_idx <= start_idx:
        end_idx = min(len(samples) - 1, start_idx + 1)

    trimmed = [copy.deepcopy(s) for s in samples[start_idx:end_idx + 1]]
    t0 = trimmed[0]["t_s"]
    for s in trimmed:
        s["t_s"] = max(0.0, round(s["t_s"] - t0, 5))
    return trimmed


def smooth_samples(samples, window=DEFAULT_SMOOTH_WINDOW):
    """Zero-phase Savitzky-Golay / symmetric smoothing of interior joint samples.

    Preserves samples[0]['q_deg'] and samples[-1]['q_deg'] BIT-EXACTLY (zero endpoint drift).
    Uses the 5-point quadratic/cubic Savitzky-Golay kernel [-3, 12, 17, 12, -3]/35 (or 7-point
    [-2, 3, 6, 7, 6, 3, -2]/21 when window >= 7) on deep interior samples and a zero-phase
    [1, 2, 1]/4 kernel near boundaries.
    """
    n = len(samples)
    out = [copy.deepcopy(s) for s in samples]
    if n <= 2 or window < 3:
        return out
    use_7 = window >= 7 and n >= 7
    k7 = (-2.0, 3.0, 6.0, 7.0, 6.0, 3.0, -2.0)
    k5 = (-3.0, 12.0, 17.0, 12.0, -3.0)
    k3 = (1.0, 2.0, 1.0)
    for i in range(1, n - 1):
        if use_7 and 3 <= i <= n - 4:
            weights, half, denom = k7, 3, 21.0
        elif window >= 5 and 2 <= i <= n - 3:
            weights, half, denom = k5, 2, 35.0
        else:
            weights, half, denom = k3, 1, 4.0
        smoothed_q = []
        for j in range(6):
            acc = 0.0
            for offset, w in enumerate(weights, -half):
                acc += w * samples[i + offset]["q_deg"][j]
            smoothed_q.append(acc / denom)
        out[i]["q_deg"] = smoothed_q
    # Bit-exact endpoint guarantee.
    out[0]["q_deg"] = list(samples[0]["q_deg"])
    out[-1]["q_deg"] = list(samples[-1]["q_deg"])
    return out


def rdp_simplify(samples, tcp_points_mm=None, tol_mm=DEFAULT_TOL_MM, tol_deg=DEFAULT_TOL_DEG):
    """Iterative adaptive Ramer-Douglas-Peucker simplification in joint space AND 3D TCP space.

    Returns (kept_indices, max_err_mm, max_err_deg). Always keeps index 0 and len(samples) - 1.
    Every discarded intermediate point lies within tol_deg of the joint-space chord AND within
    tol_mm of the 3D TCP chord (when tcp_points_mm is supplied).
    """
    n = len(samples)
    if n <= 2:
        return list(range(n)), 0.0, 0.0
    keep = {0, n - 1}
    stack = [(0, n - 1)]
    while stack:
        lo, hi = stack.pop()
        if hi - lo <= 1:
            continue
        qa, qb = samples[lo]["q_deg"], samples[hi]["q_deg"]
        pa = tcp_points_mm[lo] if tcp_points_mm is not None else None
        pb = tcp_points_mm[hi] if tcp_points_mm is not None else None
        best_idx = -1
        best_score = 1.0
        for i in range(lo + 1, hi):
            e_deg, _ = _joint_chord_error(samples[i]["q_deg"], qa, qb)
            e_mm = _tcp_chord_error(tcp_points_mm[i], pa, pb) if pa is not None else 0.0
            score = max(e_deg / tol_deg, e_mm / tol_mm)
            if score > best_score:
                best_score = score
                best_idx = i
        if best_idx >= 0:
            keep.add(best_idx)
            stack.append((lo, best_idx))
            stack.append((best_idx, hi))

    kept = sorted(keep)
    max_err_deg = 0.0
    max_err_mm = 0.0
    for lo, hi in zip(kept, kept[1:]):
        qa, qb = samples[lo]["q_deg"], samples[hi]["q_deg"]
        pa = tcp_points_mm[lo] if tcp_points_mm is not None else None
        pb = tcp_points_mm[hi] if tcp_points_mm is not None else None
        for i in range(lo + 1, hi):
            e_deg, _ = _joint_chord_error(samples[i]["q_deg"], qa, qb)
            if e_deg > max_err_deg:
                max_err_deg = e_deg
            if pa is not None:
                e_mm = _tcp_chord_error(tcp_points_mm[i], pa, pb)
                if e_mm > max_err_mm:
                    max_err_mm = e_mm
    return kept, max_err_mm, max_err_deg


def _drawable_hit(hit):
    if not hit:
        return None
    return {
        "part": hit["part"],
        "other": hit["other"],
        "obstacle": hit.get("obstacle"),
        "pose": [round(v, 3) for v in hit["pose"]],
        "points": [[round(v, 5) for v in p] for p in hit["points"]],
    }


def compute_metrics(knots, *, model=None, tool=kin.IDENTITY, collision_model=None):
    """Compute exact 3D TCP arc length, joint swing, duration, TCP points (m), min clearance, and collision preview."""
    if not knots:
        return {
            "knot_count": 0, "tcp_length_mm": 0.0, "max_joint_swing_deg": 0.0, "duration_s": 0.0,
            "tcp_points_m": [], "min_clearance_mm": None,
            "collision_preview": {"clear": True, "hit": None, "reason": None},
        }
    qs = [k["q_deg"] for k in knots]
    swing = 0.0
    for j in range(6):
        col = [q[j] for q in qs]
        swing = max(swing, max(col) - min(col))
    duration_s = max(0.0, float(knots[-1]["t_s"]) - float(knots[0]["t_s"]))

    tcp_points_m = []
    tcp_length_mm = 0.0
    if model is not None:
        k_solver = kin.Kinematics(model)
        pts_mm = [kin.position(k_solver.tool_pose(q, tool)) for q in qs]
        tcp_points_m = [[round(v / 1000.0, 5) for v in p] for p in pts_mm]
        tcp_length_mm = sum(math.dist(a, b) for a, b in zip(pts_mm, pts_mm[1:]))

    cmodel = collision_model or model
    min_clearance_mm = None
    preview = {"clear": True, "hit": None, "reason": None}
    for idx, q in enumerate(qs):
        for j, v in enumerate(q):
            lo, hi = plannermod.DRAG_LIMITS_DEG[j]
            if not lo <= v <= hi:
                preview = {
                    "clear": False, "hit": None,
                    "reason": f"Knot {idx + 1} has J{j + 1} at {v:.1f}\u00b0, outside {lo:g}\u00b0 to {hi:g}\u00b0.",
                }
                break
        if not preview["clear"]:
            break

    if cmodel is not None:
        gaps = []
        for q in qs:
            clr = cmodel.clearances(q)
            if clr:
                gaps.append(clr[0][0] * 1000.0)
        if gaps:
            min_clearance_mm = round(min(gaps), 1)
        if preview["clear"] and len(qs) >= 2:
            # Single start_limits allowance for the whole path (docs/decisions.md D124).
            limits = cmodel.start_limits(qs[0])
            for seg_i, (a, b) in enumerate(zip(qs, qs[1:]), 1):
                hit = cmodel.check_path(a, b, limits=limits)
                if hit is not None:
                    preview = {
                        "clear": False,
                        "hit": _drawable_hit(hit),
                        "reason": f"Segment {seg_i}: {plannermod.blocked(hit)}.",
                    }
                    break

    return {
        "knot_count": len(knots),
        "tcp_length_mm": round(tcp_length_mm, 1),
        "max_joint_swing_deg": round(swing, 2),
        "duration_s": round(duration_s, 2),
        "tcp_points_m": tcp_points_m,
        "min_clearance_mm": min_clearance_mm,
        "collision_preview": preview,
    }


def condition_path(samples, *, model=None, tool=kin.IDENTITY, collision_model=None,
                   trim_eps_deg=DEFAULT_TRIM_EPS_DEG, smooth_window=DEFAULT_SMOOTH_WINDOW,
                   tol_mm=DEFAULT_TOL_MM, tol_deg=DEFAULT_TOL_DEG):
    """Run the full deterministic conditioning pipeline on raw freedrive samples."""
    tol_mm, tol_deg = check_tolerances(tol_mm, tol_deg)
    if not isinstance(samples, (list, tuple)) or len(samples) < 2:
        raise PathError("Record at least 2 samples of motion before stopping or saving a path.")
    clean = [_sanitize_sample(s, i) for i, s in enumerate(samples)]
    # Ensure monotonic timestamps.
    for i in range(1, len(clean)):
        if clean[i]["t_s"] < clean[i - 1]["t_s"]:
            clean[i]["t_s"] = clean[i - 1]["t_s"]

    trimmed = trim_dead_time(clean, eps_deg=trim_eps_deg)
    total_swing = max(
        max(s["q_deg"][j] for s in trimmed) - min(s["q_deg"][j] for s in trimmed)
        for j in range(6)
    )
    if total_swing < MIN_MOTION_DEG:
        raise PathError(
            f"Recorded motion is too small ({total_swing:.2f}\u00b0 max joint change); "
            "guide the arm in freedrive while recording."
        )

    smoothed = smooth_samples(trimmed, window=smooth_window)
    tcp_mm = None
    if model is not None:
        k_solver = kin.Kinematics(model)
        tcp_mm = [kin.position(k_solver.tool_pose(s["q_deg"], tool)) for s in smoothed]

    kept_idx, max_err_mm, max_err_deg = rdp_simplify(smoothed, tcp_mm, tol_mm=tol_mm, tol_deg=tol_deg)
    knots = []
    for idx in kept_idx:
        s = smoothed[idx]
        knot = {
            "q_deg": [round(v, 4) for v in s["q_deg"]],
            "t_s": round(s["t_s"], 4),
        }
        if "tau_nm" in s:
            knot["tau_nm"] = [round(v, 2) for v in s["tau_nm"]]
        knots.append(knot)

    metrics = compute_metrics(knots, model=model, tool=tool, collision_model=collision_model)
    return {
        "raw_samples": len(clean),
        "trimmed_samples": len(trimmed),
        "knots": knots,
        "simplify_tol_mm": round(tol_mm, 3),
        "simplify_tol_deg": round(tol_deg, 3),
        "max_err_mm": round(max_err_mm, 3),
        "max_err_deg": round(max_err_deg, 3),
        **metrics,
    }


def validate_knots(knots):
    """Validate an explicit knot list for durable storage fail-closed."""
    if not isinstance(knots, list) or len(knots) < 2:
        raise PathError("A path must contain at least 2 knots.")
    if len(knots) > MAX_KNOTS:
        raise PathError(f"A path may contain at most {MAX_KNOTS} knots (got {len(knots)}).")
    out = []
    prev_t = -1.0
    for i, item in enumerate(knots):
        s = _sanitize_sample(item, i)
        if s["t_s"] < prev_t:
            raise PathError(f"Knot {i} timestamp ({s['t_s']} s) goes backwards from {prev_t} s.")
        prev_t = s["t_s"]
        knot = {"q_deg": [round(v, 4) for v in s["q_deg"]], "t_s": round(s["t_s"], 4)}
        if "tau_nm" in s:
            knot["tau_nm"] = [round(v, 2) for v in s["tau_nm"]]
        out.append(knot)
    return out


class PathRecorder:
    """Thread-safe continuous freedrive path capture session fed by controller status frames."""

    def __init__(self, model=None):
        self.model = model
        self._kin = kin.Kinematics(model) if model is not None else None
        self.lock = threading.RLock()
        self.recording = False
        self.started_at = 0.0
        self.tool_name = "flange"
        self.tool_matrix = kin.IDENTITY
        self.frame_name = cellmod.BASE
        self.samples = []
        self._last_tcp_mm = None
        self.live_tcp_length_mm = 0.0
        self.live_tcp_points_m = []
        self.draft = None
        self.stopped_reason = ""

    def start(self, *, tool_name, tool_matrix, frame_name, initial_frame=None, now=None, axis=6):
        with self.lock:
            if self.recording:
                raise PathError("Path recording is already active. Stop recording first.")
            t0 = time.monotonic() if now is None else now
            self.recording = True
            self.started_at = t0
            self.tool_name = tool_name
            self.tool_matrix = tool_matrix
            self.frame_name = frame_name
            self.samples = []
            self._last_tcp_mm = None
            self.live_tcp_length_mm = 0.0
            self.live_tcp_points_m = []
            self.draft = None
            self.stopped_reason = ""
            if initial_frame is not None:
                self._append_locked(initial_frame, t0, axis)

    def _append_locked(self, frame, now, axis):
        joints = frame.get("joints")
        if not joints or len(joints) < 6:
            return
        q_deg = [math.degrees(float(v)) for v in joints[:6]]
        if not all(math.isfinite(v) for v in q_deg):
            return
        if len(self.samples) >= MAX_RAW_SAMPLES:
            self.recording = False
            self.stopped_reason = f"reached maximum {MAX_RAW_SAMPLES} samples"
            return
        sample = {"q_deg": q_deg, "t_s": max(0.0, now - self.started_at)}
        tau = frame.get("torque")
        if tau is not None and len(tau) >= 6:
            t_vals = [float(v) for v in tau[:6]]
            if all(math.isfinite(v) for v in t_vals):
                sample["tau_nm"] = t_vals
        self.samples.append(sample)
        if self._kin is not None:
            pt = kin.position(self._kin.tool_pose(q_deg, self.tool_matrix))
            if self._last_tcp_mm is not None:
                step_mm = math.dist(self._last_tcp_mm, pt)
                self.live_tcp_length_mm += step_mm
                if step_mm >= 2.0 or not self.live_tcp_points_m:
                    self.live_tcp_points_m.append([round(v / 1000.0, 5) for v in pt])
            else:
                self.live_tcp_points_m.append([round(v / 1000.0, 5) for v in pt])
            self._last_tcp_mm = pt

    def on_frame(self, frame, now, axis=6):
        """Called from the telemetry reader thread on every incoming status frame."""
        if not self.recording:
            return
        with self.lock:
            if not self.recording:
                return
            in_fd = (frame["mode"] == 2 and frame["status"] != 4 and not frame["err"])
            if not in_fd:
                self.recording = False
                self.stopped_reason = (
                    f"controller fault {frame['err']}" if frame["err"]
                    else "arm stopped" if frame["status"] == 4
                    else "freedrive ended"
                )
                return
            self._append_locked(frame, now, axis)

    def stop_on_exit(self, reason="freedrive ended"):
        """Stop active capture cleanly when freedrive ends or STOP is pressed, keeping samples."""
        with self.lock:
            if self.recording:
                self.recording = False
                self.stopped_reason = reason

    def stop(self, *, model=None, collision_model=None, tol_mm=DEFAULT_TOL_MM, tol_deg=DEFAULT_TOL_DEG):
        """Stop capture (or condition already-halted samples) and return the conditioned draft."""
        tol_mm, tol_deg = check_tolerances(tol_mm, tol_deg)
        with self.lock:
            self.recording = False
            raw = list(self.samples)
            tool_name = self.tool_name
            tool_matrix = self.tool_matrix
            frame_name = self.frame_name
        conditioned = condition_path(
            raw, model=model or self.model, tool=tool_matrix, collision_model=collision_model,
            tol_mm=tol_mm, tol_deg=tol_deg,
        )
        draft = dict(conditioned, tool=tool_name, frame=frame_name)
        with self.lock:
            self.draft = draft
        return copy.deepcopy(draft)

    def recondition(self, *, model=None, collision_model=None, tol_mm=DEFAULT_TOL_MM, tol_deg=DEFAULT_TOL_DEG):
        """Re-run conditioning on the captured raw buffer with updated simplification tolerances."""
        tol_mm, tol_deg = check_tolerances(tol_mm, tol_deg)
        with self.lock:
            if self.recording:
                raise PathError("Stop recording before changing simplification tolerance.")
            if len(self.samples) < 2:
                raise PathError("No recorded path buffer to re-simplify. Record a path in freedrive first.")
            raw = list(self.samples)
            tool_name = self.tool_name
            tool_matrix = self.tool_matrix
            frame_name = self.frame_name
        conditioned = condition_path(
            raw, model=model or self.model, tool=tool_matrix, collision_model=collision_model,
            tol_mm=tol_mm, tol_deg=tol_deg,
        )
        draft = dict(conditioned, tool=tool_name, frame=frame_name)
        with self.lock:
            self.draft = draft
        return copy.deepcopy(draft)

    def discard(self):
        with self.lock:
            self.recording = False
            self.samples = []
            self.live_tcp_length_mm = 0.0
            self.live_tcp_points_m = []
            self._last_tcp_mm = None
            self.draft = None
            self.stopped_reason = ""

    def status(self):
        """Lightweight snapshot included in GET /api/status."""
        with self.lock:
            elapsed = (time.monotonic() - self.started_at) if self.recording else (
                self.samples[-1]["t_s"] if self.samples else 0.0
            )
            out = {
                "recording": self.recording,
                "sampleCount": len(self.samples),
                "elapsedS": round(max(0.0, elapsed), 2),
                "tcpLengthMm": round(self.live_tcp_length_mm, 1),
                "hasSamples": len(self.samples) >= 2,
                "hasDraft": self.draft is not None,
                "stoppedReason": self.stopped_reason,
                "tool": self.tool_name,
                "frame": self.frame_name,
            }
            if self.recording and self.live_tcp_points_m:
                # Thin live preview to at most 120 points for light /api/status payloads.
                pts = self.live_tcp_points_m
                if len(pts) > 120:
                    step = (len(pts) - 1) / 119.0
                    pts = [pts[round(i * step)] for i in range(120)]
                out["livePointsM"] = pts
            if self.draft is not None:
                out["draft"] = {
                    "rawSamples": self.draft["raw_samples"],
                    "knotCount": self.draft["knot_count"],
                    "tcpLengthMm": self.draft["tcp_length_mm"],
                    "maxJointSwingDeg": self.draft["max_joint_swing_deg"],
                    "durationS": self.draft["duration_s"],
                    "simplifyTolMm": self.draft["simplify_tol_mm"],
                    "simplifyTolDeg": self.draft["simplify_tol_deg"],
                    "minClearanceMm": self.draft["min_clearance_mm"],
                    "clear": self.draft["collision_preview"]["clear"],
                    "reason": self.draft["collision_preview"]["reason"],
                }
            return out


class Paths:
    """Recorded freedrive paths saved durably in cell/paths/<name>.json, each with an atomic revision."""

    def __init__(self, folder):
        self.folder = os.path.join(folder, "paths")
        self.lock = threading.RLock()

    def path(self, name):
        try:
            checked = cellmod.check_name(name, "path")
        except cellmod.CellError as e:
            raise PathError(str(e))
        return os.path.join(self.folder, checked + ".json")

    def names(self):
        if not os.path.isdir(self.folder):
            return []
        return sorted(f[:-5] for f in os.listdir(self.folder) if f.endswith(".json") and not f.startswith("."))

    def load(self, name):
        try:
            with open(self.path(name), encoding="utf-8") as f:
                data = json.load(f)
        except FileNotFoundError:
            raise PathError(f"There's no recorded path called {name!r}.")
        except (ValueError, OSError) as e:
            raise PathError(f"Couldn't read recorded path {name!r}: {e}")
        if not isinstance(data, dict) or data.get("version") != VERSION:
            raise PathError(f"Recorded path {name!r} has an unsupported format.")
        return data

    def summary(self, name):
        data = self.load(name)
        return {
            "name": data["name"],
            "revision": data.get("revision", 1),
            "tool": data.get("tool", "flange"),
            "frame": data.get("frame", cellmod.BASE),
            "created_at": data.get("created_at", ""),
            "raw_samples": data.get("raw_samples", len(data.get("knots", []))),
            "knot_count": len(data.get("knots", [])),
            "tcp_length_mm": data.get("tcp_length_mm", 0.0),
            "max_joint_swing_deg": data.get("max_joint_swing_deg", 0.0),
            "duration_s": data.get("duration_s", 0.0),
            "simplify_tol_mm": data.get("simplify_tol_mm", DEFAULT_TOL_MM),
            "simplify_tol_deg": data.get("simplify_tol_deg", DEFAULT_TOL_DEG),
            "min_clearance_mm": data.get("min_clearance_mm"),
        }

    def list_summaries(self):
        out = []
        for name in self.names():
            try:
                out.append(self.summary(name))
            except PathError:
                continue
        return out

    def save(self, *, name, knots, tool="flange", frame=cellmod.BASE, raw_samples=None,
             simplify_tol_mm=DEFAULT_TOL_MM, simplify_tol_deg=DEFAULT_TOL_DEG,
             model=None, tool_matrix=kin.IDENTITY, collision_model=None, revision=None):
        with self.lock:
            fpath = self.path(name)
            checked_name = os.path.basename(fpath)[:-5]
            tol_mm, tol_deg = check_tolerances(simplify_tol_mm, simplify_tol_deg)
            checked_knots = validate_knots(knots)
            current = 0
            if os.path.exists(fpath):
                current = self.load(checked_name).get("revision", 0)
            if revision is not None and revision != current:
                raise PathError(
                    f"Path {checked_name!r} changed since this page loaded it "
                    f"(revision {revision}, now {current}). Reload and try again."
                )
            metrics = compute_metrics(
                checked_knots, model=model, tool=tool_matrix, collision_model=collision_model,
            )
            doc = {
                "version": VERSION,
                "revision": current + 1,
                "name": checked_name,
                "tool": str(tool or "flange"),
                "frame": str(frame or cellmod.BASE),
                "created_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
                "raw_samples": int(raw_samples) if raw_samples is not None else len(checked_knots),
                "knots": checked_knots,
                "tcp_length_mm": metrics["tcp_length_mm"],
                "max_joint_swing_deg": metrics["max_joint_swing_deg"],
                "duration_s": metrics["duration_s"],
                "simplify_tol_mm": round(tol_mm, 3),
                "simplify_tol_deg": round(tol_deg, 3),
                "min_clearance_mm": metrics["min_clearance_mm"],
            }
            os.makedirs(self.folder, exist_ok=True)
            fd, tmp = tempfile.mkstemp(prefix=".path-", suffix=".json", dir=self.folder)
            try:
                with os.fdopen(fd, "w", encoding="utf-8") as f:
                    json.dump(doc, f, indent=1)
                    f.write("\n")
                    f.flush()
                    os.fsync(f.fileno())
                os.replace(tmp, fpath)
            except BaseException:
                try:
                    os.remove(tmp)
                except OSError:
                    pass
                raise
            return doc, metrics

    def delete(self, name):
        with self.lock:
            try:
                os.remove(self.path(name))
            except FileNotFoundError:
                raise PathError(f"There's no recorded path called {name!r}.")
