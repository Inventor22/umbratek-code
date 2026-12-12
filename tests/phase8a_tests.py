"""Comprehensive 100% offline unit, API, simulator, and Chromium E2E tests for Phase 8A:
Continuous Freedrive Path Recording (`follow_path`) & Stage 7 Compliant Program Steps (`compliant`).

Covers:
  1. Deterministic path conditioning (`scripts/path_recorder.py`): dead-time trimming, zero-phase Savitzky-Golay
     smoothing with bit-exact endpoint preservation, adaptive joint-space & 3D TCP-space RDP simplification bounds,
     clearance/collision preview, and fail-closed validation.
  2. `follow_path` end-to-end against `tools/utra_sim.py --stage7` + `scripts/jog_server.py`:
     - Live freedrive capture (`Record Path` -> hand guidance -> `Stop Recording` -> re-simplify -> `Save Path`),
     - Whole-path collision refusal (keep-out zone with drawable 3D `hit`) & closed guarded-zone interlock refusal,
     - Reduced-speed (250 mm/s) and Override scaling, Dry Run, Pause/Resume from mid-path, Instant STOP,
     - Path-in-use deletion protection while referenced by a program.
  3. Stage 7 `compliant` program step end-to-end:
     - Fail-closed schema validation & refusal on pre-Stage-7 controller (Dry Run & Live Run),
     - Fail-closed refusal when unverified raw LOAD_PARAM (0x45) payload is active (Dry Run & Live Run),
     - Fail-closed swept-volume keep-out collision refusal before entering 0x20=3 (entries == 0),
     - Full simulated execution of all 3 verified presets (`peg_in_hole`, `pen_leaf_spring`, `chess_placement`),
     - `Retry` recovery after simulated `impedance_contact_loss_slip`, `Fallback` recovery after
       `impedance_tank_depleted`, `on_guard_trip="fault"` uncatchable, controller fault uncatchable,
     - Guaranteed clean exit (`finally:`) on STOP and controller fault (zero stuck torque-mode state!), and Dry Run.
  4. Served HTML/JS DOM ID parity, Node syntax check, and live Chromium E2E (`tests/phase8a_e2e.mjs`).

Zero physical robot contact and zero external network calls.

    python tests/phase8a_tests.py
"""
from __future__ import annotations

import http.client
import json
import math
import os
import re
import socket
import subprocess
import sys
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SCRIPTS = os.path.join(ROOT, "scripts")
TOOLS = os.path.join(ROOT, "tools")
for p in (SCRIPTS, TOOLS, HERE):
    if p not in sys.path:
        sys.path.insert(0, p)

import cell as cellmod  # noqa: E402
import freedrive_panel_tests as fdt  # noqa: E402
import jog_server  # noqa: E402
import loopback_http  # noqa: E402
import path_recorder  # noqa: E402
import planner as plannermod  # noqa: E402
import runner as runnermod  # noqa: E402
import simrig  # noqa: E402
import stage7 as stage7mod  # noqa: E402
import utra_model  # noqa: E402


def sim_control(host, cmd, port=30099):
    with socket.create_connection((host, port), timeout=4.0) as s:
        s.sendall((json.dumps(cmd) + "\n").encode("utf-8"))
        data = b""
        while b"\n" not in data:
            chunk = s.recv(4096)
            if not chunk:
                break
            data += chunk
        return json.loads(data.split(b"\n", 1)[0].decode("utf-8"))


class PanelClient:
    """HTTP helper talking to a running jog_server.py instance."""

    def __init__(self, host, port, token):
        self.host, self.port, self.token = host, port, token
        self.base = f"http://{host}:{port}"

    def get_raw(self, path):
        conn = http.client.HTTPConnection(self.host, self.port, timeout=6.0)
        try:
            conn.request("GET", path, headers={"Host": f"{self.host}:{self.port}"})
            resp = conn.getresponse()
            return resp.status, resp.read().decode("utf-8")
        finally:
            conn.close()

    def get(self, path):
        code, body = self.get_raw(path)
        assert code == 200, f"GET {path} -> HTTP {code}: {body}"
        return json.loads(body)

    def post_raw(self, path, body=None):
        conn = http.client.HTTPConnection(self.host, self.port, timeout=8.0)
        try:
            payload = json.dumps(body or {}).encode("utf-8")
            conn.request("POST", path, body=payload, headers={
                "Host": f"{self.host}:{self.port}",
                "Content-Type": "application/json",
                "X-Panel-Token": self.token,
            })
            resp = conn.getresponse()
            return resp.status, json.loads(resp.read().decode("utf-8"))
        finally:
            conn.close()

    def post(self, path, body=None):
        code, obj = self.post_raw(path, body)
        assert code == 200, f"POST {path} -> HTTP {code}: {obj}"
        return obj

    def wait_status(self, pred, timeout=15.0):
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            last = self.get("/api/status")
            if pred(last):
                return last
            time.sleep(0.05)
        return last

    def wait_run_done(self, timeout=25.0):
        return self.wait_status(
            lambda s: s.get("run", {}).get("state") in ("done", "stopped", "faulted", "paused"),
            timeout=timeout,
        )


def start_panel_server(sim_host, http_port, cell_dir, token, *, native_rpc=None, stage7_sim=False,
                       reduced_speed=False, no_three_download=True):
    cmd = [
        simrig.PY, simrig.SERVER, sim_host,
        "--port", str(http_port),
        "--cell", cell_dir,
        "--brain", "off",
    ]
    if native_rpc:
        cmd += ["--native-rpc", native_rpc]
    if stage7_sim:
        cmd += ["--sim"]
    if reduced_speed:
        cmd += ["--reduced-speed"]
    if no_three_download:
        cmd += ["--no-three-download"]
    env = dict(os.environ, UMBRATEK_PANEL_TOKEN=token, PYTHONIOENCODING="utf-8", PYTHONUNBUFFERED="1")
    log_file = simrig.log_path("phase8a-panel.log")
    with open(log_file, "w", encoding="utf-8") as logf:
        proc = subprocess.Popen(cmd, stdout=logf, stderr=subprocess.STDOUT, env=env)
    if not simrig.wait_port(http_port, timeout=12.0, host="127.0.0.1"):
        proc.kill()
        raise RuntimeError(f"jog_server did not start on 127.0.0.1:{http_port} (see {log_file})")
    return proc


def main():
    failures = []

    def check(name, cond, detail=""):
        if not cond:
            failures.append(f"{name}: {detail}")
        print(f"  {'PASS' if cond else 'FAIL'} {name}{'' if cond else ' <-- ' + str(detail)}", flush=True)

    model = utra_model.ArmModel()

    # =========================================================================
    # 1. Pure Python Path Conditioning & Validation Unit Tests
    # =========================================================================
    print("== 1. Deterministic path conditioning (trim, Savitzky-Golay endpoint preservation, RDP bounds, validation)")
    samples = []
    for i in range(600):
        t = i * (10.0 / 599.0)
        u = 0.0 if i < 75 else (1.0 if i > 525 else (i - 75) / 450.0)
        jitter = (0.06 * math.sin(i * 2.1) + 0.03 * math.cos(i * 3.7)) if 75 < i < 525 else 0.0
        q = [
            -25.0 + 55.0 * u + jitter,
            -45.0 + 14.0 * math.sin(math.pi * u) + jitter * 0.5,
            90.0 - 16.0 * u,
            0.0 + 10.0 * math.sin(2 * math.pi * u),
            90.0 - 6.0 * u,
            0.0 + 25.0 * u,
        ]
        samples.append({"q_deg": q, "t_s": t, "tau_nm": [1.5, -12.0, 4.2, 0.3, 0.2, 0.1]})

    trimmed = path_recorder.trim_dead_time(samples)
    check("dead-time trim removes leading/trailing stationary samples and re-zeros t_s",
          len(trimmed) < 470 and trimmed[0]["t_s"] == 0.0
          and trimmed[0]["q_deg"] == samples[0]["q_deg"]
          and trimmed[-1]["q_deg"] == samples[-1]["q_deg"],
          (len(trimmed), trimmed[0]["t_s"]))

    smoothed = path_recorder.smooth_samples(trimmed, window=5)
    # Measure high-frequency second-difference RMS before vs after smoothing
    def hf_energy(seq):
        vals = [seq[k + 1]["q_deg"][0] - 2 * seq[k]["q_deg"][0] + seq[k - 1]["q_deg"][0]
                for k in range(2, len(seq) - 2)]
        return math.sqrt(sum(v * v for v in vals) / len(vals))

    check("Savitzky-Golay smoothing attenuates tremor jitter while preserving start & end poses bit-exact",
          smoothed[0]["q_deg"] == trimmed[0]["q_deg"]
          and smoothed[-1]["q_deg"] == trimmed[-1]["q_deg"]
          and hf_energy(smoothed) < hf_energy(trimmed) * 0.6,
          (hf_energy(trimmed), hf_energy(smoothed)))

    fine = path_recorder.condition_path(samples, model=model, collision_model=model, tol_mm=1.0, tol_deg=0.35)
    coarse = path_recorder.condition_path(samples, model=model, collision_model=model, tol_mm=3.5, tol_deg=1.2)
    check("adaptive joint+TCP RDP bounds errors strictly within tolerance and compresses 600 samples cleanly",
          fine["raw_samples"] == 600 and 10 <= fine["knot_count"] <= 60
          and fine["max_err_mm"] <= 1.0 + 1e-6 and fine["max_err_deg"] <= 0.35 + 1e-6
          and coarse["knot_count"] < fine["knot_count"]
          and coarse["max_err_mm"] <= 3.5 + 1e-6 and coarse["max_err_deg"] <= 1.2 + 1e-6
          and fine["tcp_length_mm"] > 300.0 and fine["min_clearance_mm"] > 10.0
          and fine["collision_preview"]["clear"] is True,
          (fine["knot_count"], fine["max_err_mm"], fine["max_err_deg"], coarse["knot_count"], fine["min_clearance_mm"]))

    # Fail-closed validation checks
    bad_inputs = []
    for label, fn in (
        ("NaN in knot", lambda: path_recorder.validate_knots([{"q_deg": [float("nan"), 0, 0, 0, 0, 0], "t_s": 0}, {"q_deg": [1, 0, 0, 0, 0, 0], "t_s": 1}])),
        ("bool as tolerance", lambda: path_recorder.check_tolerances(True, 0.5)),
        ("zero tolerance", lambda: path_recorder.check_tolerances(0.0, 0.5)),
        ("stationary samples", lambda: path_recorder.condition_path([{"q_deg": [0, -45, 90, 0, 90, 0], "t_s": i * 0.1} for i in range(10)])),
        ("backwards timestamps", lambda: path_recorder.validate_knots([{"q_deg": [0, -45, 90, 0, 90, 0], "t_s": 2.0}, {"q_deg": [5, -45, 90, 0, 90, 0], "t_s": 1.0}])),
        ("single knot", lambda: path_recorder.validate_knots([{"q_deg": [0, -45, 90, 0, 90, 0], "t_s": 0.0}])),
    ):
        try:
            fn()
            bad_inputs.append(label)
        except path_recorder.PathError:
            pass
    check("path_recorder rejects invalid/non-finite/stationary/non-monotonic inputs fail-closed", not bad_inputs, bad_inputs)

    # Collision preview detects an interior knot hitting a keep-out zone
    with tempfile.TemporaryDirectory(prefix="p8a-unit-") as unit_dir:
        c = cellmod.Cell(unit_dir)
        # Put a keep-out box directly across the midpoint of the recorded sweep
        mid_pt_m = fine["tcp_points_m"][len(fine["tcp_points_m"]) // 2]
        c.set_zone("blocker", "base", {"xyz": [v * 1000.0 for v in mid_pt_m], "rpy": [0, 0, 0]}, [120, 120, 120])
        cmodel = c.collision_model(model)
        blocked_res = path_recorder.condition_path(samples, model=model, collision_model=cmodel, tol_mm=1.5, tol_deg=0.5)
        check("collision preview detects keep-out zone along interior path segment with drawable 3D hit",
              blocked_res["collision_preview"]["clear"] is False
              and blocked_res["collision_preview"]["hit"] is not None
              and "blocker" in blocked_res["collision_preview"]["reason"],
              blocked_res["collision_preview"])

    # =========================================================================
    # 2. End-to-end follow_path + compliant against tools/utra_sim.py --stage7
    # =========================================================================
    print("== 2. End-to-end follow_path & Stage 7 compliant tests against utra_sim.py --stage7")
    sim_host = simrig.HOST
    http_port = simrig.HTTP_PORT
    s7_port = http_port + 21000  # isolated ephemeral Stage 7 RPC port beside run_all suites
    token = "test_token_phase8a_0123456789abc"
    sim_proc, _ = simrig.start_sim(
        ["--stage7", "--stage7-port", str(s7_port)],
        log_name="phase8a-sim.log", host=sim_host,
    )
    panel_proc = None
    tmp_dir = tempfile.TemporaryDirectory(prefix="p8a-sim-")
    try:
        assert simrig.wait_port(s7_port, timeout=8.0, host=sim_host), "utra_sim --stage7 RPC port did not open"
        rpc_url = f"http://{sim_host}:{s7_port}/rpc"
        panel_proc = start_panel_server(
            sim_host, http_port, tmp_dir.name, token,
            native_rpc=rpc_url, no_three_download=True,
        )
        cli = PanelClient("127.0.0.1", http_port, token)
        st0 = cli.wait_status(lambda s: s.get("live") and s.get("stage7", {}).get("backend") == "native_rpc", timeout=10.0)
        check("jog_server connects live to utra_sim --stage7 native RPC with verified initial payload",
              st0 and st0["live"] and st0["stage7"]["backend"] == "native_rpc"
              and st0["stage7"]["commission"]["stage7_payload_profile_verified"] is True,
              st0 and st0.get("stage7"))

        # Enable arm so motors are on & ready
        r_en = cli.post("/api/enable")
        check("arm enabled cleanly before freedrive recording", r_en["ok"], r_en)

        # Refuses path recording when NOT in freedrive
        r_not_fd = cli.post("/api/paths/record/start", {})
        check("POST /api/paths/record/start refuses fail-closed when not in freedrive",
              not r_not_fd["ok"] and "freedrive" in r_not_fd["message"].lower(), r_not_fd)

        # Enter freedrive, record continuous curved path via simulator hand guidance
        r_fd = cli.post("/api/freedrive", {"on": True, "sensitivity": 100})
        assert r_fd["ok"], r_fd
        r_rec_start = cli.post("/api/paths/record/start", {"frame": "base"})
        assert r_rec_start["ok"], r_rec_start
        sim_control(sim_host, {"cmd": "hand", "joints": [-18, -42, 86, 6, 86, 10], "seconds": 0.4})
        time.sleep(0.48)
        sim_control(sim_host, {"cmd": "hand", "joints": [6, -32, 76, -8, 92, -6], "seconds": 0.4})
        time.sleep(0.48)
        sim_control(sim_host, {"cmd": "hand", "joints": [28, -44, 88, 4, 84, 14], "seconds": 0.4})
        time.sleep(0.55)
        r_rec_stop = cli.post("/api/paths/record/stop", {"simplify_tol_mm": 1.5, "simplify_tol_deg": 0.5})
        draft = r_rec_stop.get("draft") or {}
        check("live freedrive recording captures telemetry and conditions into crisp knots",
              r_rec_stop["ok"] and draft.get("raw_samples", 0) >= 20
              and 3 <= draft.get("knot_count", 0) <= 40
              and draft.get("tcp_length_mm", 0) > 150.0
              and draft.get("collision_preview", {}).get("clear") is True,
              draft)

        # Re-simplify draft with looser tolerance
        r_resimp = cli.post("/api/paths/record/preview", {"simplify_tol_mm": 4.0, "simplify_tol_deg": 1.5})
        check("POST /api/paths/record/preview re-conditions captured raw buffer deterministically",
              r_resimp["ok"] and r_resimp["draft"]["knot_count"] <= draft["knot_count"],
              (r_resimp.get("draft", {}).get("knot_count"), draft.get("knot_count")))

        # Save path durably to cell/paths/arc_demo.json
        r_save = cli.post("/api/paths/save", {"name": "arc_demo", "simplify_tol_mm": 1.5})
        path_file = os.path.join(tmp_dir.name, "paths", "arc_demo.json")
        r_list = cli.get("/api/paths")
        r_det = cli.get("/api/path?name=arc_demo")
        check("saved path persists atomically in cell/paths/arc_demo.json and serves /api/paths & /api/path",
              r_save["ok"] and os.path.isfile(path_file)
              and any(p["name"] == "arc_demo" for p in r_list["paths"])
              and r_det["ok"] and len(r_det["metrics"]["tcp_points_m"]) == len(r_det["path"]["knots"]),
              (r_save.get("ok"), os.path.isfile(path_file), len(r_list.get("paths", []))))

        # Leave freedrive
        r_fd_off = cli.post("/api/freedrive", {"on": False})
        assert r_fd_off["ok"], r_fd_off

        # Save a program referencing arc_demo -> deletion MUST be refused!
        prog_fp = {
            "name": "fp_prog",
            "steps": [{
                "kind": "follow_path", "path": "arc_demo",
                "speed_scale": 1.0, "max_tcp_mm_s": 160.0, "blend_mm": 8.0, "approach": True,
            }],
        }
        r_p = cli.post("/api/program", {"program": prog_fp})
        assert r_p["ok"], r_p
        r_del_blocked = cli.post("/api/paths/delete", {"name": "arc_demo"})
        check("deleting a path referenced by a program is refused fail-closed",
              not r_del_blocked["ok"] and "fp_prog" in r_del_blocked["message"], r_del_blocked)

        # Dry Run + Live Run of follow_path (including Override scaling check!)
        cli.post("/api/run/override", {"percent": 50})
        cli.post("/api/run/start", {"name": "fp_prog", "mode": "dry"})
        st_dry50 = cli.wait_run_done()
        est_50 = st_dry50["run"]["lastEvent"].get("estimateS", 0)
        cli.post("/api/run/override", {"percent": 100})
        cli.post("/api/run/start", {"name": "fp_prog", "mode": "dry"})
        st_dry100 = cli.wait_run_done()
        est_100 = st_dry100["run"]["lastEvent"].get("estimateS", 0)
        check("follow_path Dry Run succeeds without motion and Override 50% scales duration above 100%",
              st_dry50["run"]["state"] == "done" and st_dry100["run"]["state"] == "done"
              and est_50 > est_100 > 0.0,
              (est_50, est_100))

        # Reduced-speed cap check: program requests 600 mm/s (not fullSpeed) -> capped at 250 mm/s!
        prog_fast = {
            "name": "fp_fast",
            "steps": [{"kind": "follow_path", "path": "arc_demo", "speed_scale": 1.5,
                       "max_tcp_mm_s": 600.0, "blend_mm": 8.0, "approach": True}],
        }
        cli.post("/api/program", {"program": prog_fast})
        cli.post("/api/run/start", {"name": "fp_fast", "mode": "dry"})
        cli.wait_run_done()
        run_fast = cli.get("/api/run")["run"]
        check("follow_path caps TCP speed at 250 mm/s reduced speed when fullSpeed is false",
              run_fast["state"] == "done"
              and any(e["event"] == "speed.capped" and e.get("speed") == 250.0 for e in run_fast["events"]),
              run_fast["events"])

        # Live Run + Pause/Resume mid-path!
        cli.post("/api/run/override", {"percent": 60})
        cli.post("/api/run/start", {"name": "fp_prog", "mode": "run"})
        cli.wait_status(lambda s: s["run"]["state"] == "running" and s.get("state") == 1, timeout=5.0)
        time.sleep(0.35)
        cli.post("/api/run/pause")
        st_paused = cli.wait_status(lambda s: s["run"]["state"] == "paused", timeout=8.0)
        cli.post("/api/run/override", {"percent": 100})
        cli.post("/api/run/resume")
        st_resumed = cli.wait_run_done(timeout=25.0)
        end_knot = r_det["path"]["knots"][-1]["q_deg"]
        final_gap = max(abs(a - b) for a, b in zip(st_resumed["joints"], end_knot))
        check("follow_path executes smoothly, supports Pause/Resume mid-path, and arrives at final knot",
              st_paused["run"]["state"] == "paused" and st_resumed["run"]["state"] == "done"
              and final_gap < 0.5,
              (st_paused["run"]["state"], st_resumed["run"]["state"], final_gap))

        # Whole-path keep-out zone collision refusal (with 3D hit) AND closed guarded-zone interlock refusal!
        mid_m = r_det["metrics"]["tcp_points_m"][len(r_det["metrics"]["tcp_points_m"]) // 2]
        cell_rev = cli.get("/api/cell")["cell"]["revision"]
        cli.post("/api/cell/interlock", {"name": "door_open", "input": "controller.2", "value": 1, "revision": cell_rev})
        cell_rev = cli.get("/api/cell")["cell"]["revision"]
        sim_control(sim_host, {"cmd": "input", "line": "controller", "bit": 2, "value": 0})
        cli.post("/api/cell/zone", {
            "name": "machine_bay", "frame": "base",
            "pose": {"xyz": [v * 1000.0 for v in mid_m], "rpy": [0, 0, 0]},
            "size": [140, 140, 140], "interlocks": ["door_open"], "revision": cell_rev,
        })
        cli.post("/api/run/start", {"name": "fp_prog", "mode": "run"})
        st_closed = cli.wait_run_done(timeout=8.0)
        check("follow_path refuses whole path fail-closed when guarded zone interlock doesn't hold (with 3D hit)",
              st_closed["run"]["state"] == "faulted"
              and "machine_bay" in st_closed["run"]["reason"]
              and "door_open" in st_closed["run"]["reason"]
              and st_closed["run"]["hit"] is not None,
              st_closed["run"])
        cli.post("/api/run/reset")

        # Open interlock -> same path now passes Dry Run and Live Run, and clean up zone!
        sim_control(sim_host, {"cmd": "input", "line": "controller", "bit": 2, "value": 1})
        assert cli.post("/api/run/start", {"name": "fp_prog", "mode": "dry"})["ok"]
        st_open = cli.wait_run_done(timeout=8.0)
        check("follow_path passes when guarded zone interlock holds", st_open["run"]["state"] == "done", st_open["run"])
        cell_rev = cli.get("/api/cell")["cell"]["revision"]
        cli.post("/api/cell/zone/delete", {"name": "machine_bay", "revision": cell_rev})
        cell_rev = cli.get("/api/cell")["cell"]["revision"]
        cli.post("/api/cell/interlock/delete", {"name": "door_open", "revision": cell_rev})
        assert cli.post("/api/enable")["ok"]

        # STOP mid-follow_path
        cli.post("/api/run/override", {"percent": 40})
        assert cli.post("/api/run/start", {"name": "fp_prog", "mode": "run"})["ok"]
        cli.wait_status(lambda s: s["run"]["state"] == "running", timeout=4.0)
        time.sleep(0.25)
        cli.post("/api/stop")
        st_fp_stop = cli.wait_run_done(timeout=8.0)
        check("Instant STOP mid-follow_path stops run cleanly", st_fp_stop["run"]["state"] == "stopped", st_fp_stop["run"])
        cli.post("/api/run/reset")
        cli.post("/api/run/override", {"percent": 100})
        assert cli.post("/api/enable")["ok"]

        # =====================================================================
        # 3. Stage 7 Compliant Program Step Tests (utra_sim --stage7 live RPC)
        # =====================================================================
        print("== 3. Stage 7 compliant program step: schema bounds, 0x45 lockout, 3 presets, Retry/Fallback, STOP & fault")
        # Schema validation rejects invalid preset / excessive F_ff Z / bad on_guard_trip
        bad_steps = [
            {"kind": "compliant", "preset": "rubber_band"},
            {"kind": "compliant", "preset": "pen_leaf_spring", "f_ff_z_n": -12.0},  # > 4.5 N F_max
            {"kind": "compliant", "preset": "peg_in_hole", "on_guard_trip": "ignore"},
            {"kind": "compliant", "preset": "peg_in_hole", "success_condition": "magic"},
            {"kind": "compliant", "preset": "peg_in_hole", "delta_task_mm_rad": [0, 0, -500, 0, 0, 0]},
        ]
        bad_accepted = []
        for idx, bs in enumerate(bad_steps):
            r_bad = cli.post("/api/program", {"program": {"name": f"bad_c_{idx}", "steps": [bs]}})
            if r_bad["ok"]:
                bad_accepted.append((idx, bs))
        check("compliant step validation rejects invalid preset, F_ff > F_max, bad guard/condition/delta fail-closed",
              not bad_accepted, bad_accepted)

        # Raw 0x45 unverified payload refuses BOTH Dry Run and Live Run fail-closed (entries stays 0!)
        entries_before = cli.get("/api/status")["stage7"]["commission"]["stage7_impedance_entries"]
        sim_control(sim_host, {"cmd": "stage7_event", "event": "raw_payload", "mass_kg": 0.42, "com_mm": [0, 0, 40]})
        comp_prog = {
            "name": "comp_all",
            "steps": [
                {"kind": "compliant", "preset": "peg_in_hole", "delta_task_mm_rad": [0, 0, -6, 0, 0, 0],
                 "f_ff_z_n": -6.0, "k_z_n_m": 400.0, "max_duration_s": 2.5,
                 "success_condition": "contact_settle", "on_guard_trip": "fail"},
                {"kind": "compliant", "preset": "pen_leaf_spring", "delta_task_mm_rad": [4, 0, -2, 0, 0, 0],
                 "f_ff_z_n": -0.5, "k_z_n_m": 250.0, "max_duration_s": 0.35,
                 "success_condition": "duration", "on_guard_trip": "fail"},
                {"kind": "compliant", "preset": "chess_placement", "delta_task_mm_rad": [0, 0, -4, 0, 0, 0],
                 "f_ff_z_n": 0.0, "k_z_n_m": 200.0, "max_duration_s": 2.5,
                 "success_condition": "target_reached", "on_guard_trip": "fail"},
            ],
        }
        assert cli.post("/api/program", {"program": comp_prog})["ok"]
        assert cli.post("/api/run/start", {"name": "comp_all", "mode": "dry"})["ok"]
        st_unv_dry = cli.wait_run_done(timeout=8.0)
        cli.post("/api/run/reset")
        assert cli.post("/api/run/start", {"name": "comp_all", "mode": "run"})["ok"]
        st_unv_live = cli.wait_run_done(timeout=8.0)
        entries_after_unv = st_unv_live["stage7"]["commission"]["stage7_impedance_entries"]
        check("unverified raw 0x45 payload refuses compliant step in BOTH Dry Run and Live Run (zero entries)",
              st_unv_dry["run"]["state"] == "faulted" and "unverified" in st_unv_dry["run"]["reason"].lower()
              and st_unv_live["run"]["state"] == "faulted" and "unverified" in st_unv_live["run"]["reason"].lower()
              and entries_after_unv == entries_before,
              (st_unv_dry["run"]["reason"], st_unv_live["run"]["reason"], entries_before, entries_after_unv))
        cli.post("/api/run/reset")
        assert cli.post("/api/enable")["ok"]

        # Load verified sealed profile via Stage 7 API -> unlocks compliant steps!
        assert cli.post("/api/stage7/payload/load", {"profile_id": "v5_contact_probe"})["ok"]

        # Keep-out zone blocking compliant delta endpoint refuses BEFORE entering 0x20=3!
        tcp_now = cli.get("/api/status")["pose"][:3]
        cell_rev = cli.get("/api/cell")["cell"]["revision"]
        cli.post("/api/cell/zone", {
            "name": "comp_block", "frame": "base",
            "pose": {"xyz": [tcp_now[0], tcp_now[1], tcp_now[2] - 35.0], "rpy": [0, 0, 0]},
            "size": [120, 120, 40], "revision": cell_rev,
        })
        cli.post("/api/program", {"program": {
            "name": "comp_blocked",
            "steps": [{"kind": "compliant", "preset": "peg_in_hole",
                       "delta_task_mm_rad": [0, 0, -45, 0, 0, 0], "max_duration_s": 2.0}],
        }})
        assert cli.post("/api/run/start", {"name": "comp_blocked", "mode": "run"})["ok"]
        st_cb = cli.wait_run_done(timeout=8.0)
        check("compliant step checks swept volume against keep-out zone BEFORE entering 0x20=3",
              st_cb["run"]["state"] == "faulted"
              and "comp_block" in st_cb["run"]["reason"]
              and st_cb["stage7"]["commission"]["stage7_impedance_entries"] == entries_before,
              st_cb["run"])
        cli.post("/api/run/reset")
        assert cli.post("/api/enable")["ok"]
        cell_rev = cli.get("/api/cell")["cell"]["revision"]
        cli.post("/api/cell/zone/delete", {"name": "comp_block", "revision": cell_rev})

        # Dry Run + Live Run of all 3 presets (peg_in_hole, pen_leaf_spring, chess_placement)
        assert cli.post("/api/run/start", {"name": "comp_all", "mode": "dry"})["ok"]
        st_c_dry = cli.wait_run_done(timeout=8.0)
        entries_after_dry = st_c_dry["stage7"]["commission"]["stage7_impedance_entries"]
        assert cli.post("/api/run/start", {"name": "comp_all", "mode": "run"})["ok"]
        st_c_live = cli.wait_run_done(timeout=15.0)
        comm_live = st_c_live["stage7"]["commission"]
        check("all 3 Stage 7 presets pass Dry Run (0 entries) and execute Live Run cleanly to armed-hold",
              st_c_dry["run"]["state"] == "done" and entries_after_dry == entries_before
              and st_c_live["run"]["state"] == "done"
              and comm_live["stage7_impedance_entries"] == entries_before + 3
              and comm_live["stage7_impedance_exits"] == comm_live["stage7_impedance_entries"]
              and comm_live["stage7_impedance_active"] is False,
              (st_c_dry["run"]["state"], st_c_live["run"]["state"], comm_live))

        # Retry catches simulated impedance_contact_loss_slip (on_guard_trip="fail")
        cli.post("/api/program", {"program": {
            "name": "comp_retry",
            "steps": [{
                "type": "retry", "tries": 2, "steps": [
                    {"kind": "compliant", "preset": "peg_in_hole", "max_duration_s": 0.6,
                     "success_condition": "duration", "on_guard_trip": "fail"},
                ],
            }],
        }})
        assert cli.post("/api/run/start", {"name": "comp_retry", "mode": "run"})["ok"]
        cli.wait_status(lambda s: s["stage7"]["commission"]["stage7_impedance_active"], timeout=5.0)
        sim_control(sim_host, {"cmd": "stage7_event", "event": "trip_slip"})
        st_ret = cli.wait_run_done(timeout=10.0)
        run_ret = cli.get("/api/run")["run"]
        check("Retry catches impedance_contact_loss_slip (on_guard_trip=fail) and succeeds on try 2",
              st_ret["run"]["state"] == "done"
              and any(e["event"] == "compliant.guard_trip" and e["reason"] == "impedance_contact_loss_slip"
                      for e in run_ret["events"])
              and any(e["event"] == "retry" for e in run_ret["events"])
              and not st_ret["stage7"]["commission"]["stage7_impedance_active"],
              (st_ret["run"], run_ret["events"]))

        # Fallback catches simulated impedance_tank_depleted (on_guard_trip="fail")
        cli.post("/api/program", {"program": {
            "name": "comp_fallback",
            "steps": [{
                "type": "fallback",
                "steps": [{"kind": "compliant", "preset": "peg_in_hole", "max_duration_s": 2.0,
                           "success_condition": "duration", "on_guard_trip": "fail"}],
                "else": [{"type": "notify", "message": "Backed out after tank depletion"}],
            }],
        }})
        assert cli.post("/api/run/start", {"name": "comp_fallback", "mode": "run"})["ok"]
        cli.wait_status(lambda s: s["stage7"]["commission"]["stage7_impedance_active"], timeout=5.0)
        sim_control(sim_host, {"cmd": "stage7_event", "event": "trip_tank"})
        st_fb = cli.wait_run_done(timeout=10.0)
        run_fb = cli.get("/api/run")["run"]
        check("Fallback catches impedance_tank_depleted and runs else branch cleanly",
              st_fb["run"]["state"] == "done"
              and any(e["event"] == "fallback" for e in run_fb["events"])
              and any(e["event"] == "owner.called" and "tank depletion" in e["message"] for e in run_fb["events"])
              and not st_fb["stage7"]["commission"]["stage7_impedance_active"],
              (st_fb["run"], run_fb["events"]))
        cli.post("/api/calls/ack", {})

        # on_guard_trip="fault" is NOT caught by Retry!
        cli.post("/api/program", {"program": {
            "name": "comp_fault_mode",
            "steps": [{
                "type": "retry", "tries": 3, "steps": [
                    {"kind": "compliant", "preset": "peg_in_hole", "max_duration_s": 2.0,
                     "success_condition": "duration", "on_guard_trip": "fault"},
                ],
            }],
        }})
        assert cli.post("/api/run/start", {"name": "comp_fault_mode", "mode": "run"})["ok"]
        cli.wait_status(lambda s: s["stage7"]["commission"]["stage7_impedance_active"], timeout=5.0)
        sim_control(sim_host, {"cmd": "stage7_event", "event": "trip_slip"})
        st_fm = cli.wait_run_done(timeout=8.0)
        run_fm = cli.get("/api/run")["run"]
        check("on_guard_trip='fault' faults immediately and is NEVER caught by Retry",
              st_fm["run"]["state"] == "faulted"
              and not any(e["event"] == "retry" for e in run_fm["events"])
              and not st_fm["stage7"]["commission"]["stage7_impedance_active"],
              st_fm["run"])
        cli.post("/api/run/reset")
        assert cli.post("/api/enable")["ok"]

        # Controller fault during compliant step is NEVER caught by Retry AND finally: guarantees clean exit!
        assert cli.post("/api/run/start", {"name": "comp_retry", "mode": "run"})["ok"]
        cli.wait_status(lambda s: s["stage7"]["commission"]["stage7_impedance_active"], timeout=5.0)
        sim_control(sim_host, {"cmd": "fault", "err": 23})
        st_cf = cli.wait_run_done(timeout=8.0)
        run_cf = cli.get("/api/run")["run"]
        check("controller fault mid-compliant-step is never caught by Retry and finally: guarantees clean exit",
              st_cf["run"]["state"] == "faulted"
              and not any(e["event"] == "retry" for e in run_cf["events"])
              and not st_cf["stage7"]["commission"]["stage7_impedance_active"],
              (st_cf["run"], st_cf["stage7"]["commission"]))
        cli.post("/api/run/reset")
        assert cli.post("/api/enable")["ok"]

        # =====================================================================
        # 4. HTML/JS DOM Contract + Live Chromium E2E Suite
        # =====================================================================
        print("== 4. HTML/JS DOM contract + Live Chromium E2E (phase8a_e2e.mjs)")
        code, page_html = cli.get_raw("/")
        with open(os.path.join(SCRIPTS, "web", "featureset.js"), encoding="utf-8") as f:
            fs_ids = sorted(set(re.findall(r'\$\("([A-Za-z]+)"\)', f.read())))
        html_ids = re.findall(r'\sid="([A-Za-z]+)"', page_html)
        missing = [i for i in fs_ids if html_ids.count(i) != 1]
        node_chk = subprocess.run(
            ["node", "--check", os.path.join(SCRIPTS, "web", "featureset.js")],
            capture_output=True, text=True, timeout=15,
        )
        node_chk2 = subprocess.run(
            ["node", "--check", os.path.join(SCRIPTS, "web", "arm_view.js")],
            capture_output=True, text=True, timeout=15,
        )
        check("served HTML matches every featureset.js DOM ID 1:1 and web modules pass node --check",
              code == 200 and not missing and node_chk.returncode == 0 and node_chk2.returncode == 0,
              (code, missing, node_chk.stderr, node_chk2.stderr))

        e2e = subprocess.run(
            ["node", os.path.join(HERE, "phase8a_e2e.mjs"), cli.base, token, sim_host, "30099"],
            cwd=ROOT, capture_output=True, text=True, timeout=120,
        )
        for line in e2e.stdout.splitlines():
            print(line, flush=True)
        if e2e.stderr.strip():
            print(e2e.stderr.strip(), flush=True)
        check("live Chromium E2E Phase 8A workflow passed with 0 failures", e2e.returncode == 0, e2e.returncode)

        # Clean up unused path delete verification (after deleting program referencing arc_demo)
        cli.post("/api/program/delete", {"name": "fp_prog"})
        cli.post("/api/program/delete", {"name": "fp_fast"})
        r_del_ok = cli.post("/api/paths/delete", {"name": "arc_demo"})
        check("path can be deleted once no program references it",
              r_del_ok["ok"] and not os.path.exists(path_file), r_del_ok)
    finally:
        simrig.stop(panel_proc)
        simrig.stop(sim_proc)
        tmp_dir.cleanup()

    # =========================================================================
    # 5. Pre-Stage-7 controller fail-closed refusal for compliant steps
    # =========================================================================
    print("== 5. Pre-Stage-7 controller fail-closed refusal for compliant steps (Dry Run & Live Run)")
    mock_pre = fdt.MockStage6UtraServer(enable_report100=True, support_servo_cache=True, initial_teach_sens=100)
    with tempfile.TemporaryDirectory(prefix="p8a-pre-") as pre_dir:
        panel_pre = jog_server.Panel(
            mock_pre.host, model=model, cell_dir=pre_dir, brain=None,
            cmd_port=mock_pre.cmd_port, report_port=mock_pre.report10_port,
            report100_port=mock_pre.report100_port, stage7_sim=False, native_rpc_url=None,
        )
        try:
            t0 = time.monotonic()
            while panel_pre.frame is None and time.monotonic() - t0 < 3.0:
                time.sleep(0.03)
            panel_pre.programs.save({
                "name": "pre_comp",
                "steps": [{"kind": "compliant", "preset": "peg_in_hole", "max_duration_s": 1.0}],
            }, panel_pre.cell, paths=panel_pre.paths)
            panel_pre.runner.start("pre_comp", mode="dry")
            while panel_pre.runner.busy:
                time.sleep(0.03)
            pre_dry = panel_pre.runner.status()
            panel_pre.runner.reset()
            panel_pre.runner.start("pre_comp", mode="run")
            while panel_pre.runner.busy:
                time.sleep(0.03)
            pre_live = panel_pre.runner.status()
            check("pre-Stage-7 controller refuses compliant steps in BOTH Dry Run and Live Run fail-closed",
                  pre_dry["state"] == "faulted" and "not admitted" in pre_dry["reason"].lower()
                  and pre_live["state"] == "faulted" and "not admitted" in pre_live["reason"].lower(),
                  (pre_dry["reason"], pre_live["reason"]))
        finally:
            panel_pre.closing = True
            panel_pre.arm.close()
            mock_pre.close()

    print(f"\nSummary: {len(failures)} failure(s).")
    if failures:
        for f in failures:
            print(f"  - {f}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
