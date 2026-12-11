"""Physics profiles and offline real-arm torque replay validation for the MuJoCo twin.

Re-exports the single-source-of-truth profile definitions from tools/utra_physics.py and provides MuJoCo replay
helpers that evaluate a compiled Twin directly against verified Session 8c (torque-ID sweep) and Session 9b
(60 s Option B2 hands-on freedrive) datasets.
"""
from __future__ import annotations

import json
import math

import numpy as np

from . import repo

_up = repo.spine("utra_physics")

AXES = _up.AXES
COGGING_HARMONIC_N = _up.COGGING_HARMONIC_N
DEFAULT_PROFILE = _up.DEFAULT_PROFILE
DRIVE_TORQUE_LIMITS_NM = _up.DRIVE_TORQUE_LIMITS_NM
EVIDENCE_LINKS = _up.EVIDENCE_LINKS
PROFILES = _up.PROFILES
S8C_ARMATURE_KG_M2 = _up.S8C_ARMATURE_KG_M2
S8C_B2_CALIBRATION_SHA256 = _up.S8C_B2_CALIBRATION_SHA256
S8C_REAL_ARM_V1 = _up.S8C_REAL_ARM_V1
S8C_REAL_ARM_V1_NO_COGGING = _up.S8C_REAL_ARM_V1_NO_COGGING
S8C_UNIFORM_MASS_SCALE = _up.S8C_UNIFORM_MASS_SCALE
URDF_EVIDENCE_INERTIALS = _up.URDF_EVIDENCE_INERTIALS
PhysicsProfile = _up.PhysicsProfile
cogging_torque = _up.cogging_torque
evidence_gravity_torque = _up.evidence_gravity_torque
friction_torque = _up.friction_torque
get_profile = _up.get_profile
gravity_torque = _up.gravity_torque
inertial_torque = _up.inertial_torque
predict_torque = _up.predict_torque


def _rms_summary(per_axis):
    per = [float(np.sqrt(np.mean(np.square(a)))) if len(a) else 0.0 for a in per_axis]
    pooled = [v for a in per_axis for v in a]
    tot = float(np.sqrt(np.mean(np.square(pooled)))) if pooled else 0.0
    return {"per_axis_nm": per, "all_axes_nm": tot}


def replay_s8c(twin, dataset_path, include_cogging=None, smooth_friction=True):
    """Replay Session 8c static holds (12 pair-averaged midpoints + 48 directional sub-holds) and velocity sweep
    (48 legs / 17,543 samples + slow ~0.04 rad/s legs) through `twin`'s compiled MuJoCo model.

    Returns exact per-axis and pooled RMS torque errors (Nm).
    """
    with open(dataset_path, encoding="utf-8") as f:
        s8c = json.load(f)

    # 1. Static pair-averaged midpoints (12 poses): cancels directional friction & 0.18 deg cogging pair -> gravity.
    mid_err = [[] for _ in range(AXES)]
    for h in s8c["static_holds"]:
        q = np.asarray(h["q_rad"], dtype=float)
        y = 0.5 * (np.asarray(h["tau_pos_approach_nm"], dtype=float) + np.asarray(h["tau_neg_approach_nm"], dtype=float))
        pred = twin.gravity_torque(q)
        for i in range(AXES):
            mid_err[i].append(float(y[i] - pred[i]))

    # 2. Directional static sub-holds (12 poses x 2 cogging offsets x 2 approach signs = 48 holds/axis).
    sub_err = [[] for _ in range(AXES)]
    c_coul = np.asarray(twin.physics.c_coul_nm, dtype=float)
    for h in s8c["static_holds"]:
        for sh in h["sub_holds"]:
            q = np.asarray(sh["q_rad"], dtype=float)
            g = twin.gravity_torque(q)
            cog = twin.cogging_torque(q, include_cogging=include_cogging)
            for sign, key in ((1.0, "tau_pos_approach_nm"), (-1.0, "tau_neg_approach_nm")):
                y = np.asarray(sh[key], dtype=float)
                pred = g + sign * c_coul + cog
                for i in range(AXES):
                    sub_err[i].append(float(y[i] - pred[i]))

    # 3. Velocity sweep legs (48 legs, 17,543 samples).
    legs = {}
    for s in s8c["velocity_samples"]:
        legs.setdefault((int(s["axis"]) - 1, int(s["leg_id"])), []).append(s)

    vel_frame_err = [[] for _ in range(AXES)]
    vel_leg_err = [[] for _ in range(AXES)]
    slow_frame_err = [[] for _ in range(AXES)]
    for (ax, _lid), items in sorted(legs.items()):
        dqm = abs(float(np.mean([float(s["dq_rad_s"]) for s in items])))
        is_slow = 0.02 <= dqm <= 0.06
        leg_buf = []
        for s in items:
            q = np.asarray(s["q_rad"], dtype=float)
            dq = np.zeros(AXES, dtype=float)
            dq[ax] = float(s["dq_rad_s"])
            pred = twin.inverse_torque(q, dq, include_cogging=include_cogging, smooth_friction=smooth_friction)
            e = float(s["tau_meas_nm"]) - float(pred[ax])
            vel_frame_err[ax].append(e)
            leg_buf.append(e)
            if is_slow:
                slow_frame_err[ax].append(e)
        vel_leg_err[ax].append(float(np.mean(leg_buf)))

    return {
        "profile": twin.physics.name,
        "cogging": twin.physics.cogging_enabled if include_cogging is None else bool(include_cogging),
        "static_midpoints": _rms_summary(mid_err),
        "static_sub_holds": _rms_summary(sub_err),
        "velocity_frames": _rms_summary(vel_frame_err),
        "velocity_legs": _rms_summary(vel_leg_err),
        "slow_velocity_frames": _rms_summary(slow_frame_err),
        "counts": {
            "static_poses": len(s8c["static_holds"]),
            "static_sub_holds_per_axis": len(sub_err[0]),
            "velocity_samples": len(s8c["velocity_samples"]),
            "velocity_legs": len(legs),
        },
    }


def _central_diff(ts, values, half_window=5):
    out = np.zeros_like(values)
    n = len(ts)
    for k in range(n):
        k0, k1 = max(0, k - half_window), min(n - 1, k + half_window)
        dt = ts[k1] - ts[k0]
        if dt > 1e-4:
            out[k] = (values[k1] - values[k0]) / dt
    return out


def replay_s9b(twin, frames_path, native_path=None, summary_path=None, include_cogging=None):
    """Replay Session 9b (60 s Option B2 hands-on freedrive) through `twin`'s compiled MuJoCo model.

    Evaluates:
      - powered_holds: arm_hold + exit_to_hold (zero human hand push),
      - handson_raw: all active handson_60s frames (gravity + cogging vs measured motor torque),
      - post_release_holds (when summary_path given): per-axis verified hands-off hold windows,
      - native_admittance (when native_path given): matched native frames comparing tau_meas against
        tau_model(q, dq) - freedrive_tau_ext (Option B2 admittance torque balance).
    """
    with open(frames_path, encoding="utf-8") as f:
        frames = [json.loads(line) for line in f if line.strip()]

    ts = np.array([float(fr["t_rel_s"]) for fr in frames], dtype=float)
    qs = np.array([fr["joint"] for fr in frames], dtype=float)
    taus = np.array([fr["tau"] for fr in frames], dtype=float)
    dqs = _central_diff(ts, qs, half_window=5)

    hold_idx = [i for i, fr in enumerate(frames) if fr.get("tag") in ("arm_hold", "exit_to_hold")]
    handson_idx = [i for i, fr in enumerate(frames) if fr.get("tag") == "handson_60s"]

    def _eval_static(indices):
        errs = [[] for _ in range(AXES)]
        for idx in indices:
            q = qs[idx]
            pred = twin.gravity_torque(q) + twin.cogging_torque(q, include_cogging=include_cogging)
            for i in range(AXES):
                errs[i].append(float(taus[idx, i] - pred[i]))
        return _rms_summary(errs)

    out = {
        "profile": twin.physics.name,
        "cogging": twin.physics.cogging_enabled if include_cogging is None else bool(include_cogging),
        "powered_holds": _eval_static(hold_idx),
        "handson_raw": _eval_static(handson_idx),
        "counts": {"powered_hold_frames": len(hold_idx), "handson_frames": len(handson_idx)},
    }

    if summary_path is not None:
        with open(summary_path, encoding="utf-8") as f:
            summary = json.load(f)
        hold_st = summary.get("post_release_hold_stability", {})
        per_axis = [[] for _ in range(AXES)]
        for ax in range(AXES):
            hs = hold_st.get(f"J{ax + 1}")
            if not hs:
                continue
            sub0 = [i for i in handson_idx if hs["t_start_s"] <= ts[i] <= hs["t_end_s"]]
            sub1 = [i for i in handson_idx if hs["t_start_s"] + 1.38 <= ts[i] <= hs["t_end_s"] + 1.38]
            q0 = float(np.mean(np.degrees(qs[sub0, ax]))) if sub0 else math.inf
            q1 = float(np.mean(np.degrees(qs[sub1, ax]))) if sub1 else math.inf
            use = sub1 if abs(q1 - hs["hold_q_deg_mean"]) < abs(q0 - hs["hold_q_deg_mean"]) else sub0
            for idx in use:
                q = qs[idx]
                pred = twin.gravity_torque(q) + twin.cogging_torque(q, include_cogging=include_cogging)
                per_axis[ax].append(float(taus[idx, ax] - pred[ax]))
        out["post_release_holds"] = _rms_summary(per_axis)

    if native_path is not None:
        with open(native_path, encoding="utf-8") as f:
            native = [json.loads(line) for line in f if line.strip()]
        nat_full_err = [[] for _ in range(AXES)]
        nat_b2_err = [[] for _ in range(AXES)]
        matched = 0
        for n in native:
            qd = np.radians(n["q_deg"])
            lo = max(0, int(np.searchsorted(ts, n["t_rel_s"] + 1.0)))
            hi = min(len(frames), int(np.searchsorted(ts, n["t_rel_s"] + 2.0)))
            if lo >= hi:
                continue
            errs_q = np.max(np.abs(qs[lo:hi] - qd), axis=1)
            best = lo + int(np.argmin(errs_q))
            if float(errs_q[best - lo]) >= 0.005:
                continue
            matched += 1
            q = qs[best]
            dq = dqs[best]
            tm = taus[best]
            tau_ext = np.asarray(n["freedrive_tau_ext"], dtype=float)
            g = twin.gravity_torque(q)
            tf = twin.friction_torque(dq, smooth=True)
            tc = twin.cogging_torque(q, include_cogging=include_cogging)
            # Option B2 balance: tau_meas = g + f_comp + cog_comp - tau_ext
            pred_full = g + tf + tc - tau_ext
            pred_b2 = g + 0.6 * tf + 0.85 * tc - tau_ext
            for i in range(AXES):
                nat_full_err[i].append(float(tm[i] - pred_full[i]))
                nat_b2_err[i].append(float(tm[i] - pred_b2[i]))
        out["native_admittance_full"] = _rms_summary(nat_full_err)
        out["native_admittance_b2"] = _rms_summary(nat_b2_err)
        out["counts"]["native_matched"] = matched

    return out
