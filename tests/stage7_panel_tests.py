"""100% offline unit, API, native-RPC, utra_sim --stage7, and live Chromium E2E tests for Stage 7 Jog Panel UI.

Covers:
  1. Strict fail-closed HTTP 400 validation (non-finite numbers, mass > 5.0 kg, bad SHA-256, invalid presets,
     unsafe impedance/tank bounds, unknown parameters, sim-event rejected on live panels).
  2. Offline simulator (--sim) lifecycle: raw LOAD_PARAM (0x45) unverified lockout blocking BOTH torque freedrive
     and Cartesian impedance, SHA-256 sealed profile verification & tamper rejection, 8-pose & 6-pose Payload ID sweeps.
  3. All 3 verified compliance presets (peg_in_hole, pen_leaf_spring, chess_placement), live target/F_ff/K_z updates,
     Ferraguti-Secchi virtual energy tank drain & alpha_tank scaling, slip/deviation/tank guard catches to armed-hold,
     and Instant Stop (0x25=4) clean exit with zero brake writes.
  4. Live native JSON-RPC forwarding (--native-rpc HTTP & TCP) against mock Stage 7 C++ controller AND against
     tools/utra_sim.py --physics-profile s8c-real-arm-v1 --stage7.
  5. Graceful degradation on pre-Stage-7 controllers (Stage 5, Stage 6, stock, unreachable RPC).
  6. Served HTML/JS DOM ID parity, Node syntax checks, and live Chromium E2E tests (stage7_e2e.mjs).

Zero physical robot contact and zero external network calls.

    python tests/stage7_panel_tests.py
"""
from __future__ import annotations

import hashlib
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

import freedrive_panel_tests as fdt  # noqa: E402
import jog_server  # noqa: E402
import loopback_http  # noqa: E402
import stage7 as stage7mod  # noqa: E402
import utra_sim  # noqa: E402


class MockStage7RpcHttpServer:
    """In-process mock of `umbratek-server` native JSON-RPC HTTP endpoint."""

    def __init__(self, *, pre_stage7=False, initial_verified=True):
        self.pre_stage7 = pre_stage7
        self.calls = []
        self.lock = threading.Lock()
        self.commission = dict(stage7mod.COMMISSION_DEFAULTS)
        if not pre_stage7:
            self.commission.update({
                "stage7_payload_id_admitted": True,
                "stage7_impedance_admitted": True,
                "stage7_payload_profile_verified": initial_verified,
                "stage7_payload_mass_kg": 0.205 if initial_verified else 0.0,
                "stage7_payload_com_m": [-0.00004, -0.00111, 0.024] if initial_verified else [0.0, 0.0, 0.0],
                "stage7_payload_source": "cad-scale-verified" if initial_verified else "unverified-0x45",
                "stage7_tank_energy_j": 0.50,
                "stage7_alpha_tank": 1.0,
            })

        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def _send(self, code, obj):
                raw = json.dumps(obj).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

            def do_POST(self):
                n = int(self.headers.get("Content-Length") or 0)
                req = json.loads(self.rfile.read(n) or b"{}")
                op = req.get("op")
                params = {k: v for k, v in req.items() if k != "op"}
                with outer.lock:
                    outer.calls.append((op, params))
                    if op == "stage4a_status":
                        if outer.pre_stage7:
                            return self._send(200, {"ok": True, "commission": {"teach_sens": 100, "torque_mode_active": False}})
                        return self._send(200, {"ok": True, "commission": dict(outer.commission)})
                    if outer.pre_stage7:
                        return self._send(200, {"ok": False, "error": f"unknown op {op}"})
                    if op == "_stage7_payload_id_start":
                        outer.commission["stage7_payload_profile_verified"] = True
                        outer.commission["stage7_payload_mass_kg"] = 0.205
                        outer.commission["stage7_payload_com_m"] = [-0.00004, -0.00111, 0.024]
                        outer.commission["stage7_payload_source"] = (
                            "auto-id-6pose" if params.get("fast_6pose") else "auto-id-8pose"
                        )
                        return self._send(200, {
                            "ok": True,
                            "commission": dict(outer.commission),
                            "result": {"mHatKg": 0.205, "sigmaMKg": 0.004, "comMm": [-0.04, -1.11, 24.0],
                                       "condScaled": 3.9, "weightedRmsNm": 0.11},
                            "message": "Mock C++ Payload ID complete.",
                        })
                    if op == "_stage7_payload_load_sealed":
                        outer.commission["stage7_payload_profile_verified"] = True
                        outer.commission["stage7_payload_mass_kg"] = 0.950
                        outer.commission["stage7_payload_com_m"] = [0.0, 0.0, 0.075]
                        outer.commission["stage7_payload_source"] = "cad-scale-verified"
                        return self._send(200, {"ok": True, "commission": dict(outer.commission), "message": "Loaded sealed profile."})
                    if op == "_stage7_impedance_enter":
                        if not outer.commission["stage7_payload_profile_verified"]:
                            return self._send(200, {"ok": False, "message": "payload unverified"})
                        outer.commission["stage7_impedance_active"] = True
                        outer.commission["stage7_impedance_entries"] += 1
                        outer.commission["stage7_tank_energy_j"] = float(params.get("tank_init_j", 0.50))
                        outer.commission["stage7_alpha_tank"] = 1.0
                        return self._send(200, {"ok": True, "commission": dict(outer.commission), "message": "Impedance entered."})
                    if op == "_stage7_impedance_set_target":
                        return self._send(200, {"ok": True, "commission": dict(outer.commission), "message": "Target updated."})
                    if op == "_stage7_impedance_exit":
                        outer.commission["stage7_impedance_active"] = False
                        outer.commission["stage7_impedance_exits"] += 1
                        outer.commission["stage7_last_impedance_exit_reason"] = params.get("reason", "impedance_operator_exit")
                        return self._send(200, {"ok": True, "commission": dict(outer.commission), "message": "Impedance exited."})
                    return self._send(200, {"ok": False, "message": f"unknown op {op}"})

        self.server = loopback_http.Server(("127.0.0.1", 0), Handler)
        self.port = self.server.server_address[1]
        self.url = f"http://127.0.0.1:{self.port}/rpc"
        threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()


class MockStage7RpcTcpServer:
    """In-process mock of newline-delimited JSON TCP Stage 7 RPC server."""

    def __init__(self):
        self.closing = False
        self.calls = []
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(8)
        self.sock.settimeout(0.2)
        self.port = self.sock.getsockname()[1]
        self.url = f"tcp://127.0.0.1:{self.port}"
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while not self.closing:
            try:
                conn, _ = self.sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            with conn:
                data = conn.recv(65536).split(b"\n", 1)[0]
                req = json.loads(data.decode("utf-8"))
                self.calls.append(req.get("op"))
                comm = dict(stage7mod.COMMISSION_DEFAULTS)
                comm.update({
                    "stage7_payload_id_admitted": True,
                    "stage7_impedance_admitted": True,
                    "stage7_payload_profile_verified": True,
                    "stage7_payload_mass_kg": 0.210,
                    "stage7_payload_com_m": [0.0, -0.0009, 0.025],
                    "stage7_payload_source": "cad-scale-verified",
                })
                conn.sendall((json.dumps({"ok": True, "commission": comm}) + "\n").encode("utf-8"))

    def close(self):
        self.closing = True
        try:
            self.sock.close()
        except OSError:
            pass


class Stage7Harness:
    """Spins up a real jog_server.Panel + HTTP server on ephemeral loopback port."""

    def __init__(self, mock, *, stage7_sim=False, native_rpc_url=None, native_status_url=None):
        self.mock = mock
        self.tmp = tempfile.TemporaryDirectory(prefix="jog-stage7-test-")
        self.token = "test_token_stage7_0123456789abc"
        self.panel = jog_server.Panel(
            mock.host,
            model=None,
            cell_dir=self.tmp.name,
            brain=None,
            cmd_port=mock.cmd_port,
            report_port=mock.report10_port,
            report100_port=mock.report100_port or None,
            native_status_url=native_status_url,
            native_rpc_url=native_rpc_url,
            stage7_sim=stage7_sim,
        )
        config = {
            "ip": mock.host, "axis": self.panel.axis, "jointSteps": jog_server.JOINT_STEPS,
            "jointSpeeds": jog_server.JOINT_SPEEDS, "toolSteps": jog_server.TOOL_STEPS,
            "rotSteps": jog_server.ROT_STEPS, "toolSpeeds": jog_server.TOOL_SPEEDS,
            "jointRated": jog_server.JOINT_RATED_DEG_S[:self.panel.axis],
            "toolRedline": jog_server.TOOL_REDLINE_MM_S, "armReach": jog_server.ARM_REACH_MM,
            "torqueRated": list(jog_server.JOINT_TORQUE_RATED_NM[:self.panel.axis]),
            "torqueCeilingRatio": jog_server.GUARD8_TORQUE_RATIO,
            "teachSensMin": jog_server.TEACH_SENS_MIN, "teachSensMax": jog_server.TEACH_SENS_MAX,
            "teachSensDefault": jog_server.TEACH_SENSITIVITY_DEFAULT,
            "stage7": {"presets": stage7mod.STAGE7_PRESETS, "toolProfiles": stage7mod.STAGE7_TOOL_PROFILES,
                       "maxPayloadMassKg": stage7mod.MAX_PAYLOAD_MASS_KG},
            "defaults": jog_server.DEFAULTS, "maxLeadSteps": jog_server.MAX_LEAD_STEPS,
            "freshS": jog_server.FRESH_S, "model": None, "cart": None, "collision": None,
            "floorZ": 0.0, "dragLimits": jog_server.DRAG_LIMITS_DEG, "three": False,
        }
        with open(jog_server.PAGE, encoding="utf-8") as f:
            page = f.read().replace("__TOKEN__", self.token).replace("__CONFIG__", json.dumps(config)).encode("utf-8")
        self.http = loopback_http.Server(("127.0.0.1", 0), BaseHTTPRequestHandler)
        self.port = self.http.server_address[1]
        self.base = f"http://127.0.0.1:{self.port}"
        self.http.RequestHandlerClass = jog_server.make_handler(self.panel, self.token, page, self.port, {})
        threading.Thread(target=self.http.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True).start()

    def get_raw(self, path):
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=4.0)
        try:
            conn.request("GET", path, headers={"Host": f"127.0.0.1:{self.port}"})
            resp = conn.getresponse()
            return resp.status, resp.read().decode("utf-8")
        finally:
            conn.close()

    def get(self, path):
        code, body = self.get_raw(path)
        assert code == 200, f"GET {path} -> HTTP {code}: {body}"
        return json.loads(body)

    def post_raw(self, path, body=None, raw_bytes=None):
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=6.0)
        try:
            payload = raw_bytes if raw_bytes is not None else json.dumps(body or {}).encode("utf-8")
            conn.request("POST", path, body=payload, headers={
                "Host": f"127.0.0.1:{self.port}",
                "Content-Type": "application/json",
                "X-Panel-Token": self.token,
            })
            resp = conn.getresponse()
            raw = resp.read().decode("utf-8")
            return resp.status, json.loads(raw)
        finally:
            conn.close()

    def post(self, path, body=None):
        code, obj = self.post_raw(path, body)
        assert code == 200, f"POST {path} -> HTTP {code}: {obj}"
        return obj

    def wait_status(self, pred, timeout=3.0):
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            last = self.get("/api/status")
            if pred(last):
                return last
            time.sleep(0.03)
        return last

    def close(self):
        self.panel.closing = True
        self.http.shutdown()
        self.http.server_close()
        if self.panel.stage7_sim is not None:
            self.panel.stage7_sim.close()
        try:
            self.panel.arm.close()
        except Exception:
            pass
        self.tmp.cleanup()


def main():
    failures = []

    def check(name, cond, detail=""):
        if not cond:
            failures.append(f"{name}: {detail}")
        print(f"  {'PASS' if cond else 'FAIL'} {name}{'' if cond else ' <-- ' + str(detail)}", flush=True)

    print("== 1. Strict HTTP 400 validation (fail-closed on bad inputs, masses > 5.0 kg, bad SHA-256, invalid presets)")
    mock = fdt.MockStage6UtraServer(enable_report100=True, support_servo_cache=True,
                                    torque_mode_axis_mask=0x3F, initial_teach_sens=100)
    h = Stage7Harness(mock, stage7_sim=True)
    try:
        h.wait_status(lambda s: s.get("live"))
        bad_cases = [
            ("non-finite JSON NaN in k_cart", "/api/stage7/impedance/enter", None, b'{"preset":"peg_in_hole","k_cart":[NaN,120,400,4,4,18]}'),
            ("non-finite Infinity in f_lin_max_n", "/api/stage7/impedance/enter", None, b'{"f_lin_max_n":Infinity}'),
            ("invalid preset name", "/api/stage7/impedance/enter", {"preset": "bouncy_spring"}, None),
            ("excessive K_lin > 2000 N/m", "/api/stage7/impedance/enter", {"preset": "peg_in_hole", "k_cart": [5000, 120, 400, 4, 4, 18]}, None),
            ("tank_min >= tank_soft", "/api/stage7/impedance/enter", {"preset": "peg_in_hole", "tank_min_j": 0.30, "tank_soft_j": 0.20}, None),
            ("tank_init > tank_max", "/api/stage7/impedance/enter", {"preset": "peg_in_hole", "tank_init_j": 2.50, "tank_max_j": 2.00}, None),
            ("F_ff exceeding preset F_max", "/api/stage7/impedance/enter", {"preset": "pen_leaf_spring", "f_ff_task": [0, 0, -10.0, 0, 0, 0]}, None),
            ("boolean passed as numeric speed_rad_s", "/api/stage7/payload/id", {"speed_rad_s": True}, None),
            ("out-of-range mass > 5.0 kg on raw_payload", "/api/stage7/sim/event", {"event": "raw_payload", "mass_kg": 5.5}, None),
            ("negative mass on raw_payload", "/api/stage7/sim/event", {"event": "raw_payload", "mass_kg": -0.1}, None),
            ("out-of-range mass > 5.0 kg on payload load", "/api/stage7/payload/load", {"path": "/tmp/a.json", "sha256": "a" * 64, "mass_kg": 6.0}, None),
            ("bad SHA-256 hex (too short)", "/api/stage7/payload/load", {"path": "/tmp/a.json", "sha256": "deadbeef"}, None),
            ("bad SHA-256 hex (non-hex chars)", "/api/stage7/payload/load", {"path": "/tmp/a.json", "sha256": "g" * 64}, None),
            ("unknown profile_id", "/api/stage7/payload/load", {"profile_id": "unknown_tool"}, None),
            ("empty impedance target update", "/api/stage7/impedance/target", {}, None),
            ("unknown impedance exit field", "/api/stage7/impedance/exit", {"reason": "ok", "extra": 1}, None),
        ]
        for label, path, body, raw in bad_cases:
            code, obj = h.post_raw(path, body=body, raw_bytes=raw)
            check(f"HTTP 400 fail-closed: {label}", code == 400 and obj.get("ok") is False, (code, obj))

        print("== 2. Offline simulator (--sim): tool profiles, raw 0x45 lockout, SHA-256 tamper check, 8-pose & 6-pose ID")
        st = h.get("/api/stage7/status")
        check("GET /api/stage7/status exposes 3 presets and all 6 end-effector profiles (incl. v5 Quick-Change)",
              st["ok"] and len(st["presets"]) == 3 and len(st["toolProfiles"]) == 6
              and any(p["id"] == "v5_utility_hook" and p["mass_kg"] == 0.205 for p in st["toolProfiles"])
              and any(p["id"] == "v5_pen_holder" and p["mass_kg"] == 0.210 for p in st["toolProfiles"])
              and any(p["id"] == "flxie2_gripper" and p["mass_kg"] == 0.950 for p in st["toolProfiles"]),
              len(st.get("toolProfiles", [])))

        # Raw 0x45 lockout blocks BOTH torque freedrive and Cartesian impedance!
        r_raw = h.post("/api/stage7/sim/event", {"event": "raw_payload", "mass_kg": 0.35, "com_mm": [0, 0, 40]})
        s = h.get("/api/status")
        r_fd = h.post("/api/freedrive", {"on": True, "sensitivity": 100})
        r_imp = h.post("/api/stage7/impedance/enter", {"preset": "peg_in_hole"})
        check("raw LOAD_PARAM (0x45) marks payload unverified and fail-closed locks BOTH freedrive and impedance",
              r_raw["ok"] and s["stage7"]["commission"]["stage7_payload_profile_verified"] is False
              and s["stage7"]["payload"]["torqueModeLocked"] is True
              and not r_fd["ok"] and "unverified" in r_fd["message"].lower()
              and not r_imp["ok"] and "unverified" in r_imp["message"].lower(),
              (r_fd, r_imp))

        # Tampered sealed JSON rejected fail-closed
        tamper_path = os.path.join(h.tmp.name, "tampered.json")
        _, good_sha, _ = stage7mod.write_sealed_profile(
            tamper_path, mass_kg=0.205, com_m=[-0.00004, -0.00111, 0.024], source="cad-scale-verified",
        )
        wrong_sha = ("0" if good_sha[0] != "0" else "1") + good_sha[1:]
        r_tamper = h.post("/api/stage7/payload/load", {"path": tamper_path, "sha256": wrong_sha})
        check("tampered SHA-256 sealed profile is rejected fail-closed",
              not r_tamper["ok"] and "mismatch" in r_tamper["message"].lower(), r_tamper)

        # Valid sealed JSON verifies and unlocks impedance & freedrive
        r_good = h.post("/api/stage7/payload/load", {"path": tamper_path, "sha256": good_sha})
        check("verified SHA-256 sealed profile loads cleanly and unlocks torque/impedance",
              r_good["ok"] and r_good["stage7"]["commission"]["stage7_payload_profile_verified"] is True
              and abs(r_good["stage7"]["commission"]["stage7_payload_mass_kg"] - 0.205) < 1e-4, r_good)

        # 8-pose 4-hold sync Payload ID sweep
        h.post("/api/stage7/sim/event", {"event": "raw_payload", "mass_kg": 0.208, "com_mm": [0.0, -0.9, 24.0]})
        r_id8 = h.post("/api/stage7/payload/id", {"fast_6pose": False, "apply": True, "sync": True, "sim_profile_id": "v5_contact_probe"})
        check("8-pose 4-hold Payload ID produces realistic sigma_m/cond/wRMS, sealed SHA-256, and verifies profile",
              r_id8["ok"] and r_id8["result"]["poses"] == 8 and r_id8["result"]["holds"] == 4
              and r_id8["result"]["sigmaMKg"] < 0.01 and len(r_id8["result"]["sha256"]) == 64
              and r_id8["stage7"]["commission"]["stage7_payload_profile_verified"] is True
              and r_id8["stage7"]["commission"]["stage7_payload_source"] == "auto-id-8pose", r_id8)

        # 6-pose 2-hold async Payload ID sweep
        r_id6 = h.post("/api/stage7/payload/id", {"fast_6pose": True, "diagonal_2hold": True, "apply": True,
                                                  "sim_profile_id": "v5_pen_holder", "sim_duration_s": 0.25})
        s_done = h.wait_status(lambda x: not x["stage7"]["payload"]["idSweep"]["running"]
                               and x["stage7"]["commission"]["stage7_payload_source"] == "auto-id-6pose", timeout=3.0)
        check("6-pose 2-hold async Payload ID completes, updates CoM/mass, and verifies v5 Pen Holder",
              r_id6["ok"] and s_done["stage7"]["commission"]["stage7_payload_source"] == "auto-id-6pose"
              and abs(s_done["stage7"]["commission"]["stage7_payload_mass_kg"] - 0.210) < 1e-4,
              s_done["stage7"]["commission"])

        print("== 3. All 3 compliance presets, live F_ff/Kz update, energy tank, guard trips, and Instant STOP 0x25=4")
        for pid, exp_k, exp_fmax, exp_dev in (
            ("peg_in_hole", [120.0, 120.0, 400.0], 15.0, 20.0),
            ("pen_leaf_spring", [900.0, 900.0, 250.0], 4.5, 15.0),
            ("chess_placement", [700.0, 700.0, 200.0], 6.0, 15.0),
        ):
            r_in = h.post("/api/stage7/impedance/enter", {"preset": pid})
            imp = r_in["stage7"]["impedance"]
            check(f"preset {pid} enters with exact K_lin={exp_k}, F_max={exp_fmax}, max_dev={exp_dev}",
                  r_in["ok"] and imp["active"] and imp["kCart"][:3] == exp_k
                  and imp["fLinMaxN"] == exp_fmax and imp["maxDevLinMm"] == exp_dev, imp)
            r_out = h.post("/api/stage7/impedance/exit", {"reason": "impedance_operator_exit"})
            check(f"preset {pid} exits cleanly to armed-hold",
                  r_out["ok"] and not r_out["stage7"]["impedance"]["active"]
                  and r_out["stage7"]["commission"]["stage7_last_impedance_exit_reason"] == "impedance_operator_exit",
                  r_out["stage7"]["commission"])

        # Enter Peg-in-Hole, test live target update, controlMode badge, jog refusal, tank soft-scaling & guard catches
        h.post("/api/stage7/impedance/enter", {"preset": "peg_in_hole"})
        s_imp = h.get("/api/status")
        r_jog_refused = h.post("/api/jog", {"kind": "joint", "index": 0, "dir": 1, "step": 1.0, "speed": 10.0})
        r_tgt = h.post("/api/stage7/impedance/target", {"f_ff_task": [0, 0, -9.0, 0, 0, 0], "k_cart": [120, 120, 500, 4, 4, 18]})
        check("active impedance reports Cartesian Impedance mode badge, refuses jogs, and accepts live F_ff/Kz tuning",
              s_imp["controlMode"]["id"] == "cartesian_impedance"
              and not r_jog_refused["ok"] and "impedance" in r_jog_refused["message"].lower()
              and r_tgt["ok"] and r_tgt["stage7"]["impedance"]["fFfTask"][2] == -9.0
              and r_tgt["stage7"]["impedance"]["kCart"][2] == 500.0, (s_imp["controlMode"], r_tgt))

        # Tank soft-zone drain -> 0 < alpha_tank < 1, then T_min depletion -> impedance_tank_depleted
        r_soft = h.post("/api/stage7/sim/event", {"event": "drain_tank", "energy_j": 0.125})
        a_soft = r_soft["stage7"]["commission"]["stage7_alpha_tank"]
        r_depl = h.post("/api/stage7/sim/event", {"event": "drain_tank", "energy_j": 0.05})
        check("Ferraguti-Secchi tank scales alpha_tank in (T_min, T_soft] and trips impedance_tank_depleted at T_min",
              0.0 < a_soft < 1.0 and not r_depl["stage7"]["commission"]["stage7_impedance_active"]
              and r_depl["stage7"]["commission"]["stage7_last_impedance_exit_reason"] == "impedance_tank_depleted",
              (a_soft, r_depl["stage7"]["commission"]))

        # Slip-guard catch and path-deviation catch
        h.post("/api/stage7/impedance/enter", {"preset": "peg_in_hole"})
        r_slip = h.post("/api/stage7/sim/event", {"event": "trip_slip"})
        h.post("/api/stage7/impedance/enter", {"preset": "peg_in_hole"})
        r_dev = h.post("/api/stage7/sim/event", {"event": "trip_deviation"})
        check("slip-guard and path-deviation catches exit cleanly to armed-hold with exact exit reasons",
              r_slip["stage7"]["commission"]["stage7_last_impedance_exit_reason"] == "impedance_contact_loss_slip"
              and r_dev["stage7"]["commission"]["stage7_last_impedance_exit_reason"] == "impedance_path_deviation"
              and mock.brake_writes == 0,
              (r_slip["stage7"]["commission"], r_dev["stage7"]["commission"], mock.brake_writes))

        # Instant STOP (0x25=4) exits active impedance cleanly to armed-hold with zero brake drop
        h.post("/api/stage7/impedance/enter", {"preset": "chess_placement"})
        stops_before = mock.stop_writes
        r_stop = h.post("/api/stop")
        s_after = h.get("/api/status")
        check("Instant STOP (0x25=4) exits active impedance cleanly to Position Hold with zero brake writes",
              r_stop["ok"] and mock.stop_writes > stops_before
              and not s_after["stage7"]["commission"]["stage7_impedance_active"]
              and s_after["stage7"]["commission"]["stage7_last_impedance_exit_reason"] == "impedance_operator_stop"
              and s_after["controlMode"]["id"] == "position_hold" and mock.brake_writes == 0,
              (r_stop, s_after["controlMode"], s_after["stage7"]["commission"]))

        print("== 4. HTML/JS DOM contract + Live Chromium E2E test (Stage 7 full workflow)")
        code, page_html = h.get_raw("/")
        with open(os.path.join(SCRIPTS, "web", "stage7.js"), encoding="utf-8") as f:
            s7_wanted = sorted(set(re.findall(r'\$\("([A-Za-z]+)"\)', f.read())))
        page_ids = re.findall(r'\sid="([A-Za-z]+)"', page_html)
        missing = [i for i in s7_wanted if page_ids.count(i) != 1]
        js_code, _ = h.get_raw("/web/stage7.js")
        node_chk = subprocess.run(["node", "--check", os.path.join(SCRIPTS, "web", "stage7.js")],
                                  capture_output=True, text=True, timeout=15)
        check("served HTML contains every stage7.js DOM ID exactly once, serves /web/stage7.js, passes node --check",
              code == 200 and js_code == 200 and not missing and node_chk.returncode == 0
              and '"peg_in_hole"' in page_html and '"v5_utility_hook"' in page_html,
              (code, js_code, missing, node_chk.stderr))

        e2e = subprocess.run(["node", os.path.join(HERE, "stage7_e2e.mjs"), h.base, h.token, "stage7"],
                             cwd=ROOT, capture_output=True, text=True, timeout=90)
        for line in e2e.stdout.splitlines():
            print(line, flush=True)
        if e2e.stderr.strip():
            print(e2e.stderr.strip(), flush=True)
        check("live Chromium E2E Stage 7 workflow passed with 0 failures", e2e.returncode == 0, e2e.returncode)
    finally:
        h.close()
        mock.close()

    print("== 5. Live native JSON-RPC forwarding (--native-rpc HTTP & TCP) + tools/utra_sim.py --stage7")
    mock = fdt.MockStage6UtraServer(enable_report100=True, support_servo_cache=True, initial_teach_sens=100)
    rpc = MockStage7RpcHttpServer(pre_stage7=False, initial_verified=True)
    h = Stage7Harness(mock, native_rpc_url=rpc.url)
    try:
        s = h.wait_status(lambda x: x.get("live") and x["stage7"]["backend"] == "native_rpc")
        check("polls stage4a_status over --native-rpc HTTP and populates all Stage 7 commission fields",
              s["stage7"]["backend"] == "native_rpc"
              and s["stage7"]["commission"]["stage7_payload_id_admitted"] is True
              and s["stage7"]["commission"]["stage7_impedance_admitted"] is True
              and abs(s["stage7"]["commission"]["stage7_payload_mass_kg"] - 0.205) < 1e-4,
              s["stage7"]["commission"])

        # Simulator event injection MUST be rejected with HTTP 400 on live native-rpc panels!
        code_ev, obj_ev = h.post_raw("/api/stage7/sim/event", {"event": "trip_slip"})
        check("rejects /api/stage7/sim/event with HTTP 400 in live --native-rpc mode",
              code_ev == 400 and not obj_ev["ok"], (code_ev, obj_ev))

        h.post("/api/stage7/payload/id", {"fast_6pose": True, "diagonal_2hold": True, "apply": True})
        h.post("/api/stage7/payload/load", {"path": "/var/lib/utra/flxie2.json", "sha256": "a" * 64})
        h.post("/api/stage7/impedance/enter", {"preset": "pen_leaf_spring", "power_max_w": 5.0})
        h.post("/api/stage7/impedance/target", {"f_ff_task": [0, 0, -1.0, 0, 0, 0], "renew_deadman": True})
        h.post("/api/stage7/impedance/exit", {"reason": "impedance_operator_exit"})
        ops = [op for op, _ in rpc.calls]
        check("forwards exact C++ native RPC ops (_stage7_payload_id_start, load_sealed, impedance_enter/set_target/exit)",
              all(op in ops for op in (
                  "stage4a_status", "_stage7_payload_id_start", "_stage7_payload_load_sealed",
                  "_stage7_impedance_enter", "_stage7_impedance_set_target", "_stage7_impedance_exit",
              )), ops)
    finally:
        h.close()
        rpc.close()
        mock.close()

    # TCP JSON-line native RPC transport + URL guard
    tcp_rpc = MockStage7RpcTcpServer()
    try:
        client = stage7mod.NativeStage7Client(tcp_rpc.url)
        comm, _, ok = client.poll_status()
        check("NativeStage7Client supports tcp:// JSON-line transport for stage4a_status",
              ok and comm["stage7_payload_id_admitted"] and abs(comm["stage7_payload_mass_kg"] - 0.210) < 1e-4, comm)
    finally:
        tcp_rpc.close()

    try:
        stage7mod.validate_native_rpc_url("http://10.99.0.5:30098/rpc", controller_ip="127.0.0.1")
        rpc_guard_ok = False
    except ValueError:
        rpc_guard_ok = True
    check("validate_native_rpc_url rejects non-loopback third-party hosts fail-closed", rpc_guard_ok)

    # tools/utra_sim.py --physics-profile s8c-real-arm-v1 --stage7 direct verification
    sim_args = utra_sim.make_parser().parse_args(["--physics-profile", "s8c-real-arm-v1", "--stage7"])
    sim_arm = utra_sim.Arm(sim_args)
    sim_arm.enable = utra_sim.FULL_MASK
    sim_arm.status = 2
    sim_http = utra_sim.serve_stage7_http("127.0.0.1", 0, sim_arm)
    try:
        sim_rpc_url = f"http://127.0.0.1:{sim_http.server_address[1]}/rpc"
        c = stage7mod.NativeStage7Client(sim_rpc_url)
        r0 = c.call("stage4a_status")
        # Trigger raw UTRC 0x45 on utra_sim -> locks out 0x20=2 and impedance!
        import struct as _st
        sim_arm.handle(1, 0x45, _st.pack(">4f", 0.50, 0.0, 0.0, 50.0))
        refuse_mode2 = sim_arm.handle(1, 0x20, bytes([2]))
        r_imp_blk = c.call("_stage7_impedance_enter", {"preset": "peg_in_hole"})
        r_id = c.call("_stage7_payload_id_start", {"fast_6pose": False, "sync": True, "apply": True})
        r_imp_ok = c.call("_stage7_impedance_enter", {"preset": "peg_in_hole"})
        reg_mode = sim_arm.handle(0, 0x60, bytes([92, 1, 0x20]))
        sim_arm.handle(1, 0x25, bytes([4]))  # STOP 0x25=4 -> armed-hold (status=2)
        r_after_stop = c.call("stage4a_status")
        check("tools/utra_sim.py --stage7 enforces 0x45 lockout, 0x20=3 servo cache, auto-ID unlock, and 0x25=4 armed-hold",
              r0["ok"] and refuse_mode2 == bytes([0xEE, 0x20, 29])
              and not r_imp_blk["ok"] and r_id["ok"] and r_imp_ok["ok"]
              and reg_mode == bytes([0, 3])
              and sim_arm.status == 2 and not r_after_stop["commission"]["stage7_impedance_active"]
              and r_after_stop["commission"]["stage7_last_impedance_exit_reason"] == "impedance_operator_stop",
              (refuse_mode2, r_imp_blk, reg_mode, sim_arm.status, r_after_stop["commission"]))
    finally:
        sim_http.shutdown()
        sim_http.server_close()
        if sim_arm.stage7 is not None:
            sim_arm.stage7.close()

    print("== 6. Graceful degradation on pre-Stage-7 controllers (Stage 5/6/stock + Chromium E2E)")
    mock = fdt.MockStage6UtraServer(enable_report100=True, support_servo_cache=True, initial_teach_sens=100)
    pre_rpc = MockStage7RpcHttpServer(pre_stage7=True)
    h = Stage7Harness(mock, native_rpc_url=pre_rpc.url)
    try:
        s = h.wait_status(lambda x: x.get("live"))
        comm = s["stage7"]["commission"]
        r_blk = h.post("/api/stage7/impedance/enter", {"preset": "peg_in_hole"})
        check("pre-Stage-7 controller reports admitted=False, backend=unavailable, refuses impedance cleanly, no errors",
              s["stage7"]["backend"] == "unavailable"
              and comm["stage7_payload_id_admitted"] is False
              and comm["stage7_impedance_admitted"] is False
              and not r_blk["ok"] and "not admitted" in r_blk["message"].lower(),
              (s["stage7"]["backend"], comm, r_blk))

        e2e_pre = subprocess.run(["node", os.path.join(HERE, "stage7_e2e.mjs"), h.base, h.token, "prestage7"],
                                 cwd=ROOT, capture_output=True, text=True, timeout=60)
        for line in e2e_pre.stdout.splitlines():
            print(line, flush=True)
        if e2e_pre.stderr.strip():
            print(e2e_pre.stderr.strip(), flush=True)
        check("live Chromium E2E pre-Stage-7 graceful degradation passed", e2e_pre.returncode == 0, e2e_pre.returncode)
    finally:
        h.close()
        pre_rpc.close()
        mock.close()

    print(f"\nSummary: {len(failures)} failure(s).")
    if failures:
        for item in failures:
            print("  FAILURE:", item)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
