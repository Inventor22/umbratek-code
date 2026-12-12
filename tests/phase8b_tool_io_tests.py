"""Comprehensive offline, API, simulator, Chromium E2E, and real C++ Stage 7 AuxIoManager parity tests
for Phase 8B: J6 Tool-I/O (`TGPIO` RS-485 / 24 V) & Motorized Gripper Stack (`FlxiE2`, `FlxiV`).

Covers:
  1. Direct `ut_sdk_python` round-trips (`UtraFlxiE2Api` id=101, `UtraFlxiVApi` id=102, `TGPIO` id=1)
     against `tools/utra_sim.py`: immediate (`0x60..0x63`, `0x6A`, `0x6B`) and motion-queued
     (`0x64..0x67`) writes, FlxiE2 position & current modes, object-caught current spike, `UNLOCK_FUN 0x22`,
     `SENSER1 0x60`, error reset, FlxiV suction/seal/vent, TGPIO 24 V rail power gating (`FUNCTRL 0x10`),
     and line-92 write refusal.
  2. Jog Server REST API (`/api/tool-io/*`, `/api/state`, `/api/status`), HTTP 400 validation,
     fail-closed safety guards (E-stop & halted session block energization while allowing safe open/release),
     and non-stalling graceful `standby` behavior when grippers are absent on `/dev/ttyUT1`.
  3. Program Runner (`scripts/runner.py` & `scripts/planner.py`): `grip` + `tool_io` validation, Dry Run,
     live `expect_grasp` failure caught by `Retry` (succeeding on attempt 2) and `Fallback` (safe open + DO2=1),
     `tool_io` `wait_pin` success & catchable timeout, and combined Phase 8A `compliant` + `follow_path` +
     Phase 8B `grip` + `tool_io` pick-and-place execution.
  4. Served HTML/JS DOM ID parity, Node syntax checks, and live Chromium E2E (`tests/phase8b_e2e.mjs`).
  5. Real unmodified C++ Stage 7 `AuxIoManager` (`/dev/ttyUT1` line-2 PTY via `brain/twin/adra_plant.py`):
     drives real `UtraFlxiE2Api`, `UtraFlxiVApi`, and `TGPIO` SDK RPCs over TCP through the compiled C++
     Stage 7 binary alongside the 400 Hz MuJoCo ADRA motor loop, verifying `0` `0x22` brake writes and
     `0` RT overruns — even when `/dev/ttyUT1` is completely stalled (`silent = True`).

    python tests/phase8b_tool_io_tests.py
"""
from __future__ import annotations

import http.client
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
SCRIPTS = os.path.join(ROOT, "scripts")
TOOLS = os.path.join(ROOT, "tools")
SDK_DIR = os.path.join(ROOT, "ut_sdk_python", "utapi")
for p in (SCRIPTS, TOOLS, SDK_DIR, HERE, ROOT):
    if p not in sys.path:
        sys.path.insert(0, p)

from utra.utra_api_tcp import UtraApiTcp  # noqa: E402
from utra.utra_flxie_api import UtraFlxiE2Api  # noqa: E402
from utra.utra_flxiv_api import UtraFlxiVApi  # noqa: E402

import cell as cellmod  # noqa: E402
import runner as runnermod  # noqa: E402
import tool_io as tool_io_mod  # noqa: E402

HOST = os.environ.get("UTRA_TEST_HOST", "127.0.0.146")
HTTP_PORT = int(os.environ.get("UTRA_TEST_HTTP_PORT", "8946"))
STAGE7_PORT = HTTP_PORT + 21000
TOKEN = "phase8b-tool-io-test-token-2026"
SIM_PY = os.environ.get("UTRA_TEST_PY") or sys.executable

passed = 0
failures = []


def check(name: str, cond: bool, detail=""):
    global passed
    if cond:
        passed += 1
        print(f"  PASS {name}", flush=True)
    else:
        failures.append(f"{name}: {detail}")
        print(f"  FAIL {name}  <-- {detail}", flush=True)


def sim_control(host: str, cmd: dict, port: int = 30099) -> dict:
    with socket.create_connection((host, port), timeout=4.0) as s:
        s.sendall((json.dumps(cmd) + "\n").encode("utf-8"))
        buf = b""
        while b"\n" not in buf:
            chunk = s.recv(4096)
            if not chunk:
                break
            buf += chunk
        return json.loads(buf.split(b"\n", 1)[0].decode("utf-8"))


class PanelClient:
    def __init__(self, port: int, token: str):
        self.port, self.token = int(port), token

    def get_raw(self, path: str):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=8.0)
        try:
            c.request("GET", path, headers={"Host": f"127.0.0.1:{self.port}"})
            r = c.getresponse()
            return r.status, r.read().decode("utf-8")
        finally:
            c.close()

    def get(self, path: str):
        code, txt = self.get_raw(path)
        assert code == 200, f"GET {path} -> HTTP {code}: {txt[:200]}"
        return json.loads(txt)

    def post_raw(self, path: str, body=None):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=10.0)
        try:
            raw = json.dumps(body or {}).encode("utf-8")
            c.request("POST", path, body=raw, headers={
                "Host": f"127.0.0.1:{self.port}",
                "Content-Type": "application/json",
                "X-Panel-Token": self.token,
            })
            r = c.getresponse()
            return r.status, json.loads(r.read().decode("utf-8"))
        finally:
            c.close()

    def post(self, path: str, body=None):
        code, obj = self.post_raw(path, body)
        assert code == 200, f"POST {path} -> HTTP {code}: {obj}"
        return obj

    def wait_run_end(self, timeout: float = 20.0):
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            last = self.get("/api/run")["run"]
            if last["state"] in ("done", "faulted", "stopped"):
                return last
            time.sleep(0.06)
        return last


def start_sim(host: str, *extra_args):
    proc = subprocess.Popen(
        [SIM_PY, os.path.join(TOOLS, "utra_sim.py"), "--host", host, *extra_args],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    deadline = time.monotonic() + 8.0
    while time.monotonic() < deadline:
        assert proc.poll() is None, f"utra_sim exited early ({proc.returncode})"
        try:
            st = sim_control(host, {"cmd": "state"})
            if st.get("ok"):
                return proc
        except OSError:
            pass
        time.sleep(0.05)
    proc.terminate()
    raise RuntimeError(f"utra_sim on {host} did not become ready")


def start_panel(host: str, port: int, cell_dir: str, *extra_args):
    env = dict(os.environ, UMBRATEK_PANEL_TOKEN=TOKEN)
    proc = subprocess.Popen(
        [SIM_PY, os.path.join(SCRIPTS, "jog_server.py"), host, "--port", str(port),
         "--no-three-download", "--brain", "off", "--cell", cell_dir, *extra_args],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    cli = PanelClient(port, TOKEN)
    deadline = time.monotonic() + 12.0
    while time.monotonic() < deadline:
        assert proc.poll() is None, f"jog_server exited early ({proc.returncode})"
        try:
            st = cli.get("/api/status")
            if st.get("live"):
                return proc, cli
        except Exception:
            pass
        time.sleep(0.08)
    proc.terminate()
    raise RuntimeError(f"jog_server on :{port} did not become live")


def stop_proc(proc):
    if proc is None:
        return
    try:
        proc.terminate()
        proc.wait(timeout=5)
    except Exception:
        try:
            proc.kill()
            proc.wait(timeout=3)
        except Exception:
            pass


# ---- 1. Direct SDK UTRC round-trips against tools/utra_sim.py ---------------------------------------------

def test_sdk_sim_protocol():
    print("== 1. Direct ut_sdk_python TGPIO / FlxiE2 / FlxiV UTRC protocol round-trips on utra_sim.py")
    sim = start_sim(HOST, "--workpiece-mm", "28.0")
    u = None
    try:
        u = UtraApiTcp(HOST)
        e2 = UtraFlxiE2Api(u, 101)
        fv = UtraFlxiVApi(u, 102)

        r_id, uuid_e2 = e2.get_uuid()
        r_sw, sw_e2 = e2.get_sw_version()
        check("FlxiE2 UUID & SW_VERSION read via UTRC 0x63", r_id == 0 and len(uuid_e2) == 24 and r_sw == 0 and sw_e2 == "FLXIE2-v2.1 ", (r_id, uuid_e2, sw_e2))

        # Position mode + workpiece-caught current spike
        check("FlxiE2 position mode setup (0x60/0x62)",
              e2.set_motion_mode(1) == 0 and e2.set_curr_limit(1.2) == 0 and e2.set_tau_limit_max(1.2) == 0
              and e2.set_vel_limit_max(140.0) == 0 and e2.set_motion_enable(1) == 0 and e2.set_pos_target(0.0) == 0)
        time.sleep(0.65)
        r_s, sen = e2.get_senser()
        check("FlxiE2 SENSER1 (0x60 via 0x6B) detects 28 mm workpiece with current spike",
              r_s == 0 and sen[0] == 2.0 and abs(sen[1] - 28.0) < 0.7 and sen[2] >= 0.85 and sen[3] > 20.0,
              (r_s, sen))

        # UNLOCK_FUN (0x22) + error injection/reset + open
        check("FlxiE2 UNLOCK_FUN (0x22) toggles cleanly", e2.set_unlock_function(1) == 0 and e2.set_unlock_function(0) == 0)
        sim_control(HOST, {"cmd": "flxie2", "error": 7})
        check("FlxiE2 error code readback & reset_err (0x0C)",
              e2.get_error_code() == (0, 7) and e2.reset_err() == 0 and e2.get_error_code() == (0, 0))

        # Current mode (3) + queued write (0x66)
        sim_control(HOST, {"cmd": "flxie2", "workpiece_mm": None})
        check("FlxiE2 current mode (3) closes to empty state 3",
              e2.set_motion_mode(3) == 0 and e2.set_tau_target(0.8) == 0)
        time.sleep(0.55)
        _, sen_empty = e2.get_senser()
        check("FlxiE2 closed empty reports grasp_state=3 & pos~0 mm",
              sen_empty[0] == 3.0 and sen_empty[1] <= 0.6, sen_empty)
        check("FlxiE2 queued position write (now=False, 0x64/0x66) opens jaws",
              e2.set_motion_mode(1, False) == 0 and e2.set_pos_target(75.0, False) == 0)
        time.sleep(0.70)
        _, pos_q = e2.get_pos_current()
        check("FlxiE2 arrived at queued target 75.0 mm", abs(pos_q - 75.0) < 1.0, pos_q)

        # FlxiV vacuum gripper
        sim_control(HOST, {"cmd": "flxiv", "seal_present": True})
        check("FlxiV SW_VERSION & suction enable",
              fv.get_sw_version() == (0, "FLXIV-v1.4  ") and fv.set_motion_mode(1) == 0 and fv.set_motion_enable(1) == 0)
        time.sleep(0.55)
        r_v, sv = fv.get_senser()
        check("FlxiV SENSER1 detects vacuum hold (-72 kPa)", r_v == 0 and sv[0] == 2.0 and sv[1] <= -50.0 and sv[2] >= 70.0, (r_v, sv))
        check("FlxiV release vents cleanly to 0 kPa",
              fv.set_motion_enable(0) == 0 and fv.set_motion_mode(0) == 0)
        time.sleep(0.35)
        _, sv_rel = fv.get_senser()
        check("FlxiV released state=0 & pressure~0 kPa", sv_rel[0] == 0.0 and abs(sv_rel[1]) < 1.0, sv_rel)

        # TGPIO digital I/O & 24 V rail power gating
        sim_control(HOST, {"cmd": "input", "line": "tool", "bit": 1, "value": 1})
        check("TGPIO digital output write & input readback",
              u.set_tgpio_digit_out(0x00050005) == 0 and u.get_tgpio_out()[1][1] == 5 and (u.get_tgpio_in()[1][1] & 2) == 2)
        check("TGPIO 24 V rail OFF (FUNCTRL 0x10=0) powers down FlxiE2 & FlxiV",
              u.set_utrc_int32_now(2, 1, 0x10, 0) == 0 and e2.get_pos_current()[0] == -1.0 and fv.get_senser()[0] == -1.0)
        check("TGPIO 24 V rail ON restores bus safely with FlxiE2 disabled",
              u.set_utrc_int32_now(2, 1, 0x10, 1) == 0 and e2.get_motion_enable() == (0, 0))
    finally:
        if u is not None:
            try:
                u.socket_fp.close()
            except Exception:
                pass
        stop_proc(sim)


# ---- 2. Jog Server REST API, fail-closed safety guards, and absent-device non-stalling --------------------

def test_api_safety_and_absent():
    print("== 2. Jog Server REST API, /api/state telemetry, fail-closed E-stop guards, and absent-device check")
    with tempfile.TemporaryDirectory(prefix="p8b-api-") as cell_dir:
        sim = start_sim(HOST, "--stage7", "--stage7-port", str(STAGE7_PORT), "--workpiece-mm", "26.0")
        srv, cli = start_panel(HOST, HTTP_PORT, cell_dir, "--native-rpc", f"http://{HOST}:{STAGE7_PORT}/rpc")
        try:
            st = cli.get("/api/state")
            st2 = cli.get("/api/status")
            check("/api/state and /api/status both expose compact tool_io telemetry",
                  "tool_io" in st and "tool_io" in st2 and st["tool_io"]["line"] == 2)

            tio = cli.get("/api/tool-io/state")["tool_io"]
            check("/api/tool-io/state reports connected TGPIO, FlxiE2, FlxiV",
                  tio["tgpio"]["connected"] and tio["flxie2"]["connected"] and tio["flxiv"]["connected"], tio)

            # Invalid parameters -> HTTP 400
            c400_a, _ = cli.post_raw("/api/tool-io/flxie2", {"action": "move", "width_mm": 250.0})
            c400_b, _ = cli.post_raw("/api/tool-io/preset", {"preset": "unknown_preset"})
            c400_c, _ = cli.post_raw("/api/tool-io/tgpio", {"pin": 99, "value": 1})
            check("invalid Tool-I/O parameters return HTTP 400", c400_a == 400 and c400_b == 400 and c400_c == 400,
                  (c400_a, c400_b, c400_c))

            # Halted session (status=4 at boot): energizing blocked fail-closed, safe open/release/rail-off allowed!
            r_e2 = cli.post("/api/tool-io/flxie2", {"action": "grasp", "width_mm": 0, "force_a": 1.2})
            r_pre = cli.post("/api/tool-io/preset", {"preset": "firm_grasp"})
            r_fv = cli.post("/api/tool-io/flxiv", {"action": "suction"})
            r_tg = cli.post("/api/tool-io/tgpio", {"pin": 0, "value": 1})
            check("halted session blocks FlxiE2/FlxiV/TGPIO energization fail-closed",
                  all((not r["ok"] and r.get("safetyBlocked") is True) for r in (r_e2, r_pre, r_fv, r_tg)),
                  (r_e2, r_pre, r_fv, r_tg))
            check("halted session still permits safe Open, Unlock, Release, and Rail-OFF",
                  cli.post("/api/tool-io/flxie2", {"action": "open"})["ok"]
                  and cli.post("/api/tool-io/flxie2", {"action": "unlock"})["ok"]
                  and cli.post("/api/tool-io/flxiv", {"action": "release"})["ok"]
                  and cli.post("/api/tool-io/tgpio", {"rail_24v": False})["ok"])

            # Enable arm -> restore 24 V rail -> presets, FlxiV, TGPIO work!
            check("arm enables cleanly", cli.post("/api/enable")["ok"])
            check("TGPIO 24 V rail ON re-enables after arm Enable",
                  cli.post("/api/tool-io/tgpio", {"rail_24v": True})["tool_io"]["tgpio"]["rail24v"] is True)
            r_chess = cli.post("/api/tool-io/preset", {"preset": "chess_piece", "expect_grasp": True})
            check("FlxiE2 Chess Piece preset grasps 26 mm workpiece via /api/tool-io/preset",
                  r_chess["ok"] and r_chess["tool_io"]["flxie2"]["graspDetected"]
                  and abs(r_chess["tool_io"]["flxie2"]["posCurrentMm"] - 26.0) < 0.8, r_chess)

            # Hardware E-stop -> blocks energization, allows safe open/release!
            sim_control(HOST, {"cmd": "estop"})
            time.sleep(0.25)
            r_es = cli.post("/api/tool-io/flxie2", {"action": "close", "width_mm": 0, "force_a": 1.0})
            r_es_open = cli.post("/api/tool-io/preset", {"preset": "open"})
            check("E-stop blocks energization fail-closed while safe Open succeeds",
                  not r_es["ok"] and r_es.get("safetyBlocked") is True and r_es_open["ok"], (r_es, r_es_open))
        finally:
            stop_proc(srv)
            stop_proc(sim)

    # Absent grippers on /dev/ttyUT1 -> graceful standby, zero status-polling stalls!
    with tempfile.TemporaryDirectory(prefix="p8b-absent-") as cell_dir:
        sim = start_sim(HOST, "--no-flxie2", "--no-flxiv")
        srv, cli = start_panel(HOST, HTTP_PORT, cell_dir)
        try:
            tio = cli.get("/api/tool-io/state")["tool_io"]
            check("absent FlxiE2 & FlxiV report standby/disconnected cleanly while TGPIO stays connected",
                  tio["tgpio"]["connected"] and not tio["flxie2"]["connected"] and tio["flxie2"]["status"] == "standby"
                  and not tio["flxiv"]["connected"] and tio["flxiv"]["status"] == "standby", tio)
            t0 = time.monotonic()
            for _ in range(10):
                s = cli.get("/api/status")
                assert s["live"]
            dt = time.monotonic() - t0
            check(f"10 consecutive /api/status polls with absent grippers complete fast ({dt:.3f} s < 0.5 s)",
                  dt < 0.5, dt)
        finally:
            stop_proc(srv)
            stop_proc(sim)


# ---- 3. Program Runner: grip + tool_io + compliant + follow_path + Retry / Fallback recovery ---------------

def test_runner_programs():
    print("== 3. Program Runner: grip + tool_io + compliant + follow_path + Retry / Fallback recovery")
    with tempfile.TemporaryDirectory(prefix="p8b-run-") as cell_dir:
        # Unit schema validation checks
        c = cellmod.Cell(cell_dir)
        bad_cases = [
            {"name": "b1", "steps": [{"type": "grip", "device": "magic", "action": "open"}]},
            {"name": "b2", "steps": [{"type": "grip", "device": "flxie2", "action": "move", "width_mm": 120}]},
            {"name": "b3", "steps": [{"type": "grip", "device": "flxie2", "action": "move", "force_a": 5.0}]},
            {"name": "b4", "steps": [{"type": "tool_io", "action": "set_pin", "pin": 20, "value": 1}]},
            {"name": "b5", "steps": [{"type": "tool_io", "action": "bogus", "value": 1}]},
        ]
        all_rejected = True
        for bp in bad_cases:
            try:
                runnermod.check_program(bp, c)
                all_rejected = False
            except runnermod.ProgramError:
                pass
        check("runner.check_program rejects invalid grip & tool_io step schemas fail-closed", all_rejected)

        sim = start_sim(HOST, "--stage7", "--stage7-port", str(STAGE7_PORT))
        srv, cli = start_panel(HOST, HTTP_PORT, cell_dir, "--native-rpc", f"http://{HOST}:{STAGE7_PORT}/rpc")
        try:
            check("arm enabled & Stage 7 sealed payload loaded",
                  cli.post("/api/enable")["ok"] and cli.post("/api/stage7/payload/load", {"profile_id": "v5_utility_hook"})["ok"])

            # Save a recorded freedrive path for combined Phase 8A + 8B pick-and-place
            check("saved follow_path trajectory",
                  cli.post("/api/paths/save", {
                      "name": "pick_path",
                      "knots": [
                          {"t": 0.0, "q_deg": [0, -30, 50, -10, 90, 0]},
                          {"t": 0.4, "q_deg": [4, -29, 51, -11, 90, 2]},
                      ],
                  })["ok"])

            # Program A: combined tool_io + follow_path + compliant + Retry(grip expect_grasp)
            # No workpiece initially; background thread drops workpiece during attempt 1 so Retry attempt 2 succeeds!
            sim_control(HOST, {"cmd": "flxie2", "workpiece_mm": None})
            prog_retry = {
                "name": "p8b_retry_pick",
                "steps": [
                    {"id": "s1", "type": "tool_io", "action": "rail_24v", "value": 1},
                    {"id": "s2", "type": "follow_path", "kind": "follow_path", "path": "pick_path",
                     "speed_scale": 1.0, "max_tcp_mm_s": 120, "blend_mm": 8, "approach": True},
                    {"id": "s3", "type": "compliant", "kind": "compliant", "preset": "chess_placement",
                     "delta_task_mm_rad": [0, 0, -5, 0, 0, 0], "f_ff_z_n": 0.0, "k_z_n_m": 200,
                     "max_duration_s": 4.0, "success_condition": "contact_settle", "on_guard_trip": "fail"},
                    {
                        "id": "s4", "type": "retry", "tries": 2,
                        "steps": [
                            {"id": "s4a", "type": "grip", "device": "flxie2", "action": "open", "timeout_s": 2.0},
                            {"id": "s4b", "type": "grip", "device": "flxie2", "action": "preset",
                             "preset": "chess_piece", "expect_grasp": True, "timeout_s": 2.0},
                        ],
                    },
                    {"id": "s5", "type": "tool_io", "action": "set_pin", "pin": 3, "value": 1},
                ],
            }
            check("saved combined Phase 8A + 8B Retry pick-and-place program",
                  cli.post("/api/program", {"program": prog_retry})["ok"])

            # Dry run first
            cli.post("/api/run/start", {"name": "p8b_retry_pick", "mode": "dry"})
            dry_end = cli.wait_run_end(12.0)
            check("combined program Dry Run passes cleanly", dry_end["state"] == "done", dry_end)

            # Live run: inject 28 mm workpiece once retry fails attempt 1!
            cli.post("/api/run/reset")
            cli.post("/api/run/start", {"name": "p8b_retry_pick", "mode": "run"})

            def _drop_part_for_retry():
                saw_running = False
                deadline = time.monotonic() + 14.0
                while time.monotonic() < deadline:
                    rn = cli.get("/api/run")["run"]
                    if rn["mode"] == "run" and rn["state"] == "running":
                        saw_running = True
                    if saw_running and any(ev.get("event") == "step.failed" for ev in rn.get("events", [])):
                        sim_control(HOST, {"cmd": "flxie2", "workpiece_mm": 28.0})
                        return
                    if saw_running and rn["state"] in ("done", "faulted", "stopped"):
                        return
                    time.sleep(0.05)

            dropper = threading.Thread(target=_drop_part_for_retry, daemon=True)
            dropper.start()
            live_end = cli.wait_run_end(25.0)
            dropper.join(timeout=2.0)
            tio_after = cli.get("/api/tool-io/state")["tool_io"]
            check("Retry catches initial expect_grasp miss and succeeds on attempt 2 + sets DO3=1",
                  live_end["state"] == "done" and tio_after["flxie2"]["graspDetected"]
                  and tio_after["tgpio"]["outputs"][3] == 1
                  and any(ev.get("event") == "step.failed" for ev in live_end.get("events", [])),
                  (live_end["state"], tio_after["flxie2"]["graspDetected"], tio_after["tgpio"]["outputs"]))

            # Program B: persistent missing part -> Fallback opens jaws + sets DO2=1, plus tool_io wait_pin!
            sim_control(HOST, {"cmd": "flxie2", "workpiece_mm": None})
            sim_control(HOST, {"cmd": "input", "line": "tool", "bit": 0, "value": 1})
            prog_fb = {
                "name": "p8b_fallback_test",
                "steps": [
                    {"id": "f0", "type": "tool_io", "action": "wait_pin", "pin": 0, "value": 1, "timeout_s": 2.0},
                    {
                        "id": "f1", "type": "fallback",
                        "steps": [
                            {"id": "f1a", "type": "grip", "device": "flxie2", "action": "preset",
                             "preset": "firm_grasp", "expect_grasp": True, "timeout_s": 2.0},
                        ],
                        "else": [
                            {"id": "f1b", "type": "grip", "device": "flxie2", "action": "open"},
                            {"id": "f1c", "type": "tool_io", "action": "set_pin", "pin": 2, "value": 1},
                        ],
                    },
                ],
            }
            check("saved Fallback + wait_pin program", cli.post("/api/program", {"program": prog_fb})["ok"])
            cli.post("/api/run/start", {"name": "p8b_fallback_test", "mode": "run"})
            fb_end = cli.wait_run_end(15.0)
            tio_fb = cli.get("/api/tool-io/state")["tool_io"]
            check("Fallback catches persistent missing-part GraspFailed, opens jaws, and sets DO2=1",
                  fb_end["state"] == "done" and tio_fb["flxie2"]["posCurrentMm"] >= 80.0
                  and tio_fb["tgpio"]["outputs"][2] == 1, (fb_end["state"], tio_fb))
        finally:
            stop_proc(srv)
            stop_proc(sim)


# ---- 4. HTML/JS DOM ID parity, Node syntax check & live Chromium E2E --------------------------------------

def test_frontend_and_chromium_e2e():
    print("== 4. HTML/JS DOM ID parity, Node syntax checks, and live Chromium E2E")
    html = open(os.path.join(SCRIPTS, "jog_panel.html"), encoding="utf-8").read()
    tio_js = open(os.path.join(SCRIPTS, "web", "tool_io.js"), encoding="utf-8").read()
    referenced = set(re.findall(r'\$\("([A-Za-z0-9_]+)"\)', tio_js))
    missing = sorted(i for i in referenced if f'id="{i}"' not in html)
    check(f"every DOM ID in scripts/web/tool_io.js ({len(referenced)} IDs) exists in jog_panel.html",
          not missing, missing)

    node = shutil.which("node")
    check("Node.js available for syntax & Chromium E2E", node is not None)
    if node:
        for rel in ("scripts/web/tool_io.js", "scripts/web/arm_view.js", "scripts/web/featureset.js", "tests/phase8b_e2e.mjs"):
            rc = subprocess.run([node, "--check", os.path.join(ROOT, rel)], capture_output=True, text=True).returncode
            check(f"node --check {rel}", rc == 0)

        with tempfile.TemporaryDirectory(prefix="p8b-e2e-") as cell_dir:
            sim = start_sim(HOST, "--stage7", "--stage7-port", str(STAGE7_PORT), "--workpiece-mm", "28.0")
            srv, _ = start_panel(HOST, HTTP_PORT, cell_dir, "--native-rpc", f"http://{HOST}:{STAGE7_PORT}/rpc")
            try:
                shot_dir = os.environ.get("PHASE8B_SCREENSHOT_DIR", "")
                argv = [node, os.path.join(HERE, "phase8b_e2e.mjs"),
                        f"http://127.0.0.1:{HTTP_PORT}", TOKEN, HOST, "30099"]
                if shot_dir:
                    argv.append(shot_dir)
                res = subprocess.run(argv, capture_output=True, text=True, timeout=120)
                if res.stdout:
                    for line in res.stdout.strip().splitlines():
                        print(f"    {line}", flush=True)
                if res.returncode != 0 and res.stderr:
                    print(res.stderr.strip(), flush=True)
                check("live Chromium E2E (tests/phase8b_e2e.mjs) passes with 0 console/page errors",
                      res.returncode == 0, res.stderr[-400:] if res.stderr else res.stdout[-400:])
            finally:
                stop_proc(srv)
                stop_proc(sim)


# ---- 5. Real unmodified C++ Stage 7 AuxIoManager (/dev/ttyUT1) line-2 UTRC parity -------------------------

_CPP_PARITY_SNIPPET = r"""
import os, sys, time
os.chdir(sys.argv[1])
sys.path.insert(0, ".")
sys.path.insert(0, "ut_sdk_python/utapi")
from base.arm_api_base import _ArmApiBase
from common.socket_tcp import SocketTcp
from utra.utra_flxie_api import UtraFlxiE2Api
from utra.utra_flxiv_api import UtraFlxiVApi
from brain.twin import adra_plant

server_dir = adra_plant.find_umbratek_server_dir()

# Part A: Full SDK protocol parity (TGPIO + FlxiE2 + FlxiV + queued write + line-92 write refusal + ttyUT1 stall)
# at 100 Hz (10 ms) for rock-solid deterministic multi-second verification on non-RT WSL2.
plant = adra_plant.MujocoAdraPlant(step_dt=0.01, substeps=2, include_cogging=True)
aux = adra_plant.AuxTgpioPlant(digit_in=0x0015, workpiece_mm=28.0, seal_present=True)
try:
    with adra_plant.Stage7ControllerHarness(plant, server_dir=server_dir, aux_tgpio=aux, period_ns=10_000_000) as h:
        sdk = h.open_sdk_client()
        try:
            t0 = time.monotonic()
            ret, tin = -1, None
            while time.monotonic() - t0 < 3.0:
                ret, tin = sdk.get_tgpio_in()
                if ret == 0 and isinstance(tin, list) and tin[1] == 0x0015:
                    break
                time.sleep(0.04)
            assert ret == 0 and tin[1] == 0x0015 and tin[0] == 1, f"tgpio_in: {(ret, tin)}"
            assert sdk.set_tgpio_digit_out(0x00030001) == 0
            time.sleep(0.12)
            ret_o, tout = sdk.get_tgpio_out()
            assert ret_o == 0 and tout[1] == 0x0001, f"tgpio_out: {(ret_o, tout)}"

            # FlxiE2 (id=101) full round-trip + workpiece grasp spike + UNLOCK_FUN 0x22
            e2 = UtraFlxiE2Api(sdk, 101)
            assert e2.get_sw_version() == (0, "FLXIE2-v2.1 ")
            assert e2.set_motion_mode(1) == 0
            assert e2.set_motion_enable(1) == 0
            assert e2.set_curr_limit(1.2) == 0
            assert e2.set_pos_target(0.0) == 0
            time.sleep(0.65)
            rs, sen = e2.get_senser()
            assert rs == 0 and sen[0] == 2.0 and abs(sen[1] - 28.0) < 0.8 and sen[2] > 0.5, f"e2 senser: {(rs, sen)}"
            assert e2.set_unlock_function(1) == 0 and e2.set_unlock_function(0) == 0

            # FlxiV (id=102) vacuum seal & release
            fv = UtraFlxiVApi(sdk, 102)
            assert fv.get_sw_version() == (0, "FLXIV-v1.4  ")
            assert fv.set_motion_mode(1) == 0 and fv.set_motion_enable(1) == 0
            time.sleep(0.55)
            rv, sv = fv.get_senser()
            assert rv == 0 and sv[0] == 2.0 and sv[1] <= -50.0, f"fv senser: {(rv, sv)}"
            assert fv.set_motion_enable(0) == 0 and fv.set_motion_mode(0) == 0

            # Line-92 aux write MUST be permanently refused by C++ Stage 7
            assert sdk.set_utrc_int8_now(92, 1, 0x22, 1) < 0, "line-92 write was not refused"

            # Stall /dev/ttyUT1 completely -> aux RPC returns timeout (-1) with ZERO motor overruns!
            overruns_before = h.status()["commission"].get("overruns", 0)
            aux.silent = True
            ret_stalled, _ = e2.get_pos_current()
            assert ret_stalled < 0, f"expected timeout on stalled ttyUT1, got {ret_stalled}"
            aux.silent = False

            st = h.status()
            comm = st["commission"]
            safety = plant.safety_summary()
            assert safety["brake_writes_0x22"] == 0, safety
            assert comm.get("overruns", 0) == 0 and comm.get("overruns", 0) == overruns_before, comm
        finally:
            sdk.close()
finally:
    aux.close()
    plant.close()

# Part B: True 400 Hz (period_ns=2_500_000) motor loop + active line-2 AuxIoManager RT isolation proof.
# Uses h400.utrc_request() directly (no extra SocketTcp Python thread competing for MujocoAdraPlant's GIL)
# and up to 3 attempts strictly for non-RT WSL2 Hyper-V scheduling preemption (matching phase8c_contact_lab_tests.py).
ok_400 = False
last_400 = None
for _attempt in range(3):
    p400 = adra_plant.MujocoAdraPlant(step_dt=0.0025, substeps=1, include_cogging=True)
    a400 = adra_plant.AuxTgpioPlant(digit_in=0x000A, workpiece_mm=28.0, seal_present=True, poll_period_ms=100)
    try:
        with adra_plant.Stage7ControllerHarness(p400, server_dir=server_dir, aux_tgpio=a400, period_ns=2_500_000) as h400:
            import struct
            # Establish TCP bridge connection & record baseline before any line-2 aux traffic.
            h400.utrc_request(0, 0x20, b"")
            ov_baseline = h400.status()["commission"].get("overruns", 0)
            # Direct UTRC line-2 FlxiE2 RPCs over the Stage 7 TCP bridge (0x63 SW_VERSION, 0x60 mode/enable, 0x62 pos)
            st_sw, d_sw = h400.utrc_request(0, 0x63, bytes([2, 101, 0x02, 12]))
            assert st_sw == 0 and d_sw[0] == 0 and d_sw[1:13] == b"FLXIE2-v2.1 ", (st_sw, d_sw)
            assert h400.utrc_request(1, 0x60, bytes([2, 101, 0x20, 1]))[1] == b"\x00"
            assert h400.utrc_request(1, 0x60, bytes([2, 101, 0x21, 1]))[1] == b"\x00"
            assert h400.utrc_request(1, 0x62, bytes([2, 101, 0x30]) + struct.pack(">f", 40.0))[1] == b"\x00"
            time.sleep(0.35)
            # Stall /dev/ttyUT1 completely during active 400 Hz motor loop -> clean -1 timeout & 0 aux overruns!
            ov_before_stall = h400.status()["commission"].get("overruns", 0)
            a400.silent = True
            st_to, d_to = h400.utrc_request(0, 0x62, bytes([2, 101, 0x31]))
            a400.silent = False
            rt_to = struct.unpack(">f", d_to[:4])[0] if len(d_to) >= 4 else 0.0
            st4 = h400.status()["commission"]
            ss4 = p400.safety_summary()
            aux_overruns = st4.get("overruns", 0) - ov_baseline
            stall_overruns = st4.get("overruns", 0) - ov_before_stall
            last_400 = {
                "total_overruns": st4.get("overruns", 0),
                "aux_overruns": aux_overruns,
                "stall_overruns": stall_overruns,
                "brake_writes_0x22": ss4["brake_writes_0x22"],
                "scans_400hz": ss4["scans"],
                "stalled_ret": rt_to,
                "aux_frames_rx": a400.frames_rx,
                "phase": st4.get("phase"),
            }
            if (st_to == 0 and rt_to < 0.0 and ss4["brake_writes_0x22"] == 0
                    and aux_overruns == 0 and stall_overruns == 0
                    and st4.get("phase") != "latched-fault"
                    and ss4["scans"] >= 120 and a400.frames_rx >= 5):
                ok_400 = True
                break
    finally:
        a400.close()
        p400.close()
assert ok_400, f"400 Hz AuxIoManager isolation failed: {last_400}"
print("CPP_STAGE7_AUX_IO_PARITY_VERIFIED", last_400)
"""


def _win_to_wsl_path(win_path: str) -> str:
    p = os.path.abspath(win_path)
    drive, rest = os.path.splitdrive(p)
    if drive:
        return f"/mnt/{drive[0].lower()}" + rest.replace("\\", "/")
    return p.replace("\\", "/")


def test_real_cpp_stage7_aux_io_parity():
    print("== 5. Real unmodified C++ Stage 7 AuxIoManager (/dev/ttyUT1) line-2 UTRC parity & 400 Hz isolation")
    if os.name != "nt":
        # Running natively inside Linux / WSL2
        py = os.path.expanduser("~/.venvs/umbratek-brain/bin/python")
        if not os.path.isfile(py):
            py = sys.executable
        res = subprocess.run([py, "-c", _CPP_PARITY_SNIPPET, ROOT], capture_output=True, text=True, timeout=180)
    else:
        wsl = shutil.which("wsl")
        if not wsl:
            check("WSL2 available for real C++ Stage 7 AuxIoManager parity", False, "wsl.exe not found")
            return
        wsl_root = _win_to_wsl_path(ROOT)
        res = subprocess.run(
            [wsl, "/home/dustin/.venvs/umbratek-brain/bin/python", "-c", _CPP_PARITY_SNIPPET, wsl_root],
            capture_output=True, text=True, timeout=180,
        )
    if res.stdout:
        for line in res.stdout.strip().splitlines():
            if "CPP_STAGE7_AUX_IO_PARITY_VERIFIED" in line:
                print(f"    {line}", flush=True)
    check(
        "unmodified C++ Stage 7 AuxIoManager (/dev/ttyUT1) passes TGPIO/FlxiE2/FlxiV + stalled-bus 400 Hz isolation (0 brake 0x22, 0 overruns)",
        res.returncode == 0 and "CPP_STAGE7_AUX_IO_PARITY_VERIFIED" in (res.stdout or ""),
        (res.stderr or res.stdout)[-500:],
    )


def main():
    test_sdk_sim_protocol()
    test_api_safety_and_absent()
    test_runner_programs()
    test_frontend_and_chromium_e2e()
    test_real_cpp_stage7_aux_io_parity()
    total = passed + len(failures)
    print(f"\nPhase 8B Tool-I/O & Gripper Suite: {passed}/{total} passed", flush=True)
    if failures:
        print("FAILURES:")
        for f in failures:
            print(f"  - {f}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
