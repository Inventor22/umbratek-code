"""100% offline unit and integration tests for the Jog Panel Freedrive UI & Stage 5/6 TCP protocol.

Runs against an in-process mock UTRA TCP server (UTRC command port + 100 Hz / 10 Hz status streams + optional
loopback native-status HTTP endpoint). Zero external network calls and zero robot hardware contact.

    python tests/freedrive_panel_tests.py
"""
from __future__ import annotations

import http.client
import json
import os
import re
import socket
import struct
import sys
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCRIPTS = os.path.join(ROOT, "scripts")
if SCRIPTS not in sys.path:
    sys.path.insert(0, SCRIPTS)

import arm as armmod
import jog_server
import loopback_http

armmod.load_sdk()
from common import crc16  # noqa: E402

STATUS89 = struct.Struct("<HBBBIIBBH6f6f6f")
RATED_NM = [120.0, 130.0, 85.0, 32.0, 30.0, 22.0]


def _pack_utrc(src, dst, rw, cmd, data=b"", state=0):
    hdr = bytes([src, dst, ((state & 1) << 7) | ((len(data) + 1) & 0x7F), ((rw & 1) << 7) | (cmd & 0x7F)])
    body = hdr + data
    return body + crc16.crc_modbus(body)


def _refuse_utrc(cmd, rw, reason_code):
    # Matches Stage 4a/5/6 stage3b_refuse(): state=0, size=3 ([0xee, cmd, reason]) -> SDK returns -5 (LEN).
    return _pack_utrc(0x55, 0xAA, rw, cmd, bytes([0xEE, cmd & 0x7F, reason_code & 0xFF]), state=0)


class MockStage6UtraServer:
    """In-process mock of the Stage 5/6 UTRA TCP bridge (port 502 + 30001 10 Hz + 30002 100 Hz)."""

    def __init__(self, *, enable_report100=True, support_servo_cache=True,
                 torque_mode_axis_mask=0, initial_teach_sens=0, stock_stop_on_teach=False):
        self.host = "127.0.0.1"
        self.lock = threading.Lock()
        self.closing = False
        self.support_servo_cache = support_servo_cache
        self.configured_torque_mask = torque_mode_axis_mask & 0x3F
        self.stock_stop_on_teach = stock_stop_on_teach

        # Live controller state
        self.axis = 6
        self.status = 2  # armed_hold
        self.mode = 0    # 0=position, 2=freedrive
        self.enable = 0x3F
        self.brake = 0x3F
        self.err = 0
        self.warn = 0
        self.queued = 0
        self.teach_sens = initial_teach_sens
        self.tcp_control_granted = True
        self.allow_freedrive = True
        self.active_torque_mask = 0
        self.joints = [0.1, -0.35, 1.15, -0.25, 0.9, 0.15]
        self.pose = [320.0, -40.0, 410.0, 3.14, 0.0, 0.2]
        self.torque = [24.0, -45.5, 29.75, 8.0, -9.0, 4.4]

        # Audit counters
        self.brake_writes = 0
        self.motion_writes = 0
        self.stop_writes = 0
        self.mode_writes = []
        self.teach_writes = []
        self.enable_writes = 0

        self._cmd_sock = self._listen()
        self.cmd_port = self._cmd_sock.getsockname()[1]
        self._r10_sock = self._listen()
        self.report10_port = self._r10_sock.getsockname()[1]
        self._r100_sock = self._listen() if enable_report100 else None
        self.report100_port = self._r100_sock.getsockname()[1] if self._r100_sock else 0

        self._clients = []
        self._threads = [
            threading.Thread(target=self._accept_cmd, daemon=True),
            threading.Thread(target=self._accept_report, args=(self._r10_sock, 0.10), daemon=True),
        ]
        if self._r100_sock is not None:
            self._threads.append(threading.Thread(target=self._accept_report, args=(self._r100_sock, 0.01), daemon=True))
        for t in self._threads:
            t.start()

    def _listen(self):
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.bind((self.host, 0))
        s.listen(8)
        s.settimeout(0.2)
        return s

    def _status89_bytes(self):
        with self.lock:
            return STATUS89.pack(
                89, self.axis, self.status, self.mode, self.brake, self.enable,
                self.err, self.warn, self.queued,
                *self.joints, *self.pose, *self.torque,
            )

    def _accept_report(self, listener, period_s):
        while not self.closing:
            try:
                conn, _ = listener.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._clients.append(conn)
            threading.Thread(target=self._stream_report, args=(conn, period_s), daemon=True).start()

    def _stream_report(self, conn, period_s):
        try:
            while not self.closing:
                conn.sendall(self._status89_bytes())
                time.sleep(period_s)
        except OSError:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass

    def _accept_cmd(self):
        while not self.closing:
            try:
                conn, _ = self._cmd_sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._clients.append(conn)
            threading.Thread(target=self._serve_cmd, args=(conn,), daemon=True).start()

    def _serve_cmd(self, conn):
        conn.settimeout(0.5)
        buf = b""
        try:
            while not self.closing:
                try:
                    chunk = conn.recv(4096)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                buf += chunk
                while len(buf) >= 6:
                    frame_len = (buf[2] & 0x7F) + 5
                    if len(buf) < frame_len:
                        break
                    raw, buf = buf[:frame_len], buf[frame_len:]
                    reply = self._handle_utrc(raw)
                    conn.sendall(reply)
        except OSError:
            pass
        finally:
            try:
                conn.close()
            except OSError:
                pass

    def _handle_utrc(self, raw):
        rw = (raw[3] >> 7) & 1
        cmd = raw[3] & 0x7F
        data = raw[4:-2]
        with self.lock:
            has_err = 1 if self.err else 0
            # Reads
            if rw == 0:
                if cmd == 0x04:
                    return _pack_utrc(0x55, 0xAA, 0, cmd, bytes([self.axis]), has_err)
                if cmd == 0x20:
                    return _pack_utrc(0x55, 0xAA, 0, cmd, bytes([self.mode]), has_err)
                if cmd == 0x21:
                    return _pack_utrc(0x55, 0xAA, 0, cmd, struct.pack(">I", self.enable), has_err)
                if cmd == 0x22:
                    return _pack_utrc(0x55, 0xAA, 0, cmd, struct.pack(">I", self.brake), has_err)
                if cmd == 0x23:
                    return _pack_utrc(0x55, 0xAA, 0, cmd, bytes([self.err, self.warn]), has_err)
                if cmd == 0x25:
                    return _pack_utrc(0x55, 0xAA, 0, cmd, bytes([self.status]), has_err)
                if cmd == 0x26:
                    return _pack_utrc(0x55, 0xAA, 0, cmd, struct.pack(">I", self.queued), has_err)
                if cmd == 0x41:
                    return _pack_utrc(0x55, 0xAA, 0, cmd, struct.pack(">f", 200.0), has_err)
                if cmd == 0x43:
                    return _pack_utrc(0x55, 0xAA, 0, cmd, struct.pack(">f", 3.49), has_err)
                if cmd == 0x48:
                    return _pack_utrc(0x55, 0xAA, 0, cmd, bytes([self.teach_sens]), has_err)
                if cmd == 0x50:
                    return _pack_utrc(0x55, 0xAA, 0, cmd, struct.pack(">6f", *self.pose), has_err)
                if cmd == 0x51:
                    return _pack_utrc(0x55, 0xAA, 0, cmd, struct.pack(">6f", *self.joints), has_err)
                if cmd == 0x60 and len(data) == 3:
                    line, dev_id, reg = data[0], data[1], data[2]
                    if line == 92 and self.support_servo_cache and 1 <= dev_id <= self.axis and reg == 0x20:
                        bit = 1 << (dev_id - 1)
                        val = 3 if (self.mode == 2 and (self.active_torque_mask & bit)) else 1
                        return _pack_utrc(0x55, 0xAA, 0, cmd, bytes([0, val]), has_err)
                    return _refuse_utrc(cmd, 0, 4)
                return _refuse_utrc(cmd, 0, 3)

            # Writes — 0x25=4 (STOP) is ALWAYS admitted, even without TCP grant!
            if cmd == 0x25 and len(data) == 1 and data[0] == 4:
                self.stop_writes += 1
                self.mode = 0
                self.active_torque_mask = 0
                self.queued = 0
                self.status = 4 if self.stock_stop_on_teach else 2  # Stage 5/6: stop-to-hold, never drops brakes
                return _pack_utrc(0x55, 0xAA, 1, cmd, b"", 0)

            if cmd == 0x22:
                self.brake_writes += 1
                return _refuse_utrc(cmd, 1, 12)

            if not self.tcp_control_granted:
                return _refuse_utrc(cmd, 1, 20)

            if cmd == 0x0C:
                self.err = 0
                return _pack_utrc(0x55, 0xAA, 1, cmd, b"", 0)

            if self.err:
                return _refuse_utrc(cmd, 1, 25)

            if cmd == 0x21 and len(data) == 2:
                self.enable_writes += 1
                if data[0] >= 7 and data[1] == 1:
                    self.enable = 0x3F
                    self.brake = 0x3F
                    self.status = 2
                    return _pack_utrc(0x55, 0xAA, 1, cmd, b"", 0)
                return _refuse_utrc(cmd, 1, 33)

            if cmd == 0x25 and len(data) == 1 and data[0] == 0:
                self.status = 2
                return _pack_utrc(0x55, 0xAA, 1, cmd, b"", 0)

            if cmd == 0x48 and len(data) == 1:
                val = data[0]
                if not (val == 0 or 80 <= val <= 115):
                    return _refuse_utrc(cmd, 1, 54)
                self.teach_writes.append(val)
                self.teach_sens = val
                if val == 0 and self.mode == 2:
                    self.mode = 0
                    self.active_torque_mask = 0
                    self.status = 2
                elif self.stock_stop_on_teach and self.status != 4:
                    self.status = 4
                return _pack_utrc(0x55, 0xAA, 1, cmd, b"", 0)

            if cmd == 0x20 and len(data) == 1:
                m = data[0]
                self.mode_writes.append(m)
                if m == 0:
                    self.mode = 0
                    self.active_torque_mask = 0
                    self.status = 2  # Stage 5/6 clean return to armed-hold (no brake drop)
                    return _pack_utrc(0x55, 0xAA, 1, cmd, b"", 0)
                if m == 2:
                    if (not self.allow_freedrive or self.teach_sens == 0 or self.queued > 0
                            or self.enable != 0x3F or self.status not in (0, 2)):
                        return _refuse_utrc(cmd, 1, 29)
                    self.mode = 2
                    self.status = 2
                    self.active_torque_mask = self.configured_torque_mask
                    return _pack_utrc(0x55, 0xAA, 1, cmd, b"", 0)
                return _refuse_utrc(cmd, 1, 29)

            if cmd in (0x38, 0x39, 0x3A, 0x3B, 0x3C):
                self.motion_writes += 1
                return _refuse_utrc(cmd, 1, 70)

            return _refuse_utrc(cmd, 1, 99)

    def close(self):
        self.closing = True
        for s in (self._cmd_sock, self._r10_sock, self._r100_sock, *self._clients):
            if s is not None:
                try:
                    s.close()
                except OSError:
                    pass


class MockNativeStatusServer:
    """Optional loopback HTTP endpoint simulating Stage 6 native JSON status."""

    def __init__(self, payload):
        self.payload = payload

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(inner):
                body = json.dumps(self.payload).encode("utf-8")
                inner.send_response(200)
                inner.send_header("Content-Type", "application/json")
                inner.send_header("Content-Length", str(len(body)))
                inner.end_headers()
                inner.wfile.write(body)

        self.server = loopback_http.Server(("127.0.0.1", 0), Handler)
        self.port = self.server.server_address[1]
        self.url = f"http://127.0.0.1:{self.port}/status"
        threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()


class Harness:
    """Spins up a real jog_server.Panel + HTTP server against MockStage6UtraServer on loopback."""

    def __init__(self, mock, *, native_status_url=None):
        self.mock = mock
        self.tmp = tempfile.TemporaryDirectory(prefix="jog-freedrive-test-")
        self.token = "test_token_freedrive_0123456789"
        self.panel = jog_server.Panel(
            mock.host,
            model=None,
            cell_dir=self.tmp.name,
            brain=None,
            cmd_port=mock.cmd_port,
            report_port=mock.report10_port,
            report100_port=mock.report100_port or None,
            native_status_url=native_status_url,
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
            "defaults": jog_server.DEFAULTS, "maxLeadSteps": jog_server.MAX_LEAD_STEPS,
            "freshS": jog_server.FRESH_S, "model": None, "cart": None, "collision": None,
            "floorZ": 0.0, "dragLimits": jog_server.DRAG_LIMITS_DEG, "three": False,
        }
        with open(jog_server.PAGE, encoding="utf-8") as f:
            page = f.read().replace("__TOKEN__", self.token).replace("__CONFIG__", json.dumps(config)).encode("utf-8")
        # Bind on ephemeral port 0 first, then patch handler's allowed hosts to actual port.
        self.http = loopback_http.Server(("127.0.0.1", 0), BaseHTTPRequestHandler)
        self.port = self.http.server_address[1]
        self.http.RequestHandlerClass = jog_server.make_handler(self.panel, self.token, page, self.port, {})
        threading.Thread(target=self.http.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True).start()

    def get_raw(self, path):
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=3.0)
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

    def post(self, path, body=None):
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5.0)
        try:
            payload = json.dumps(body or {}).encode("utf-8")
            conn.request("POST", path, body=payload, headers={
                "Host": f"127.0.0.1:{self.port}",
                "Content-Type": "application/json",
                "X-Panel-Token": self.token,
            })
            resp = conn.getresponse()
            raw = resp.read().decode("utf-8")
            assert resp.status == 200, f"POST {path} -> HTTP {resp.status}: {raw}"
            return json.loads(raw)
        finally:
            conn.close()

    def wait_status(self, predicate, timeout=3.0):
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            last = self.get("/api/status")
            if predicate(last):
                return last
            time.sleep(0.02)
        return last

    def close(self):
        self.panel.closing = True
        self.http.shutdown()
        self.http.server_close()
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
        print(f"  {'PASS' if cond else 'FAIL'} {name}{'' if cond else ' <-- ' + str(detail)}")

    print("== 1. Stage 5 Position Freedrive, 100 Hz telemetry (30002), live TEACH_SENS (80..115 & 0), zero brake drop")
    mock = MockStage6UtraServer(enable_report100=True, support_servo_cache=True,
                                torque_mode_axis_mask=0, initial_teach_sens=0)
    h = Harness(mock)
    try:
        s = h.wait_status(lambda x: x.get("live") and x.get("reportHz") == 100)
        check("prefers 100 Hz stream (30002) when available",
              s["live"] and s["reportHz"] == 100 and s["reportPort"] == mock.report100_port,
              (s.get("reportHz"), s.get("reportPort"), mock.report100_port))
        check("reports initial TEACH_SENS=0 with teachSensDisabled=True",
              s["teachSensitivity"] == 0 and s["teachSensDisabled"] is True,
              (s.get("teachSensitivity"), s.get("teachSensDisabled")))
        check("reports Position Hold mode badge when armed-hold",
              s["controlMode"]["id"] == "position_hold" and s["controlMode"]["label"] == "Position Hold",
              s.get("controlMode"))
        check("streams per-joint torques, rated caps [120,130,85,32,30,22], 70% Guard 8 ceiling, and load %",
              s["torque"] == [24.0, -45.5, 29.75, 8.0, -9.0, 4.4]
              and s["torqueRated"] == RATED_NM
              and s["torqueCeilingRatio"] == 0.7
              and s["torqueLoadPct"] == [20.0, 35.0, 35.0, 25.0, 30.0, 20.0],
              (s.get("torque"), s.get("torqueRated"), s.get("torqueLoadPct")))

        # Validation of TEACH_SENS range
        for bad in (1, 79, 116, -10, 95.5, True, "100"):
            r = h.post("/api/teach-sensitivity", {"sensitivity": bad})
            check(f"rejects invalid TEACH_SENS={bad!r}", not r["ok"] and "Unsupported" in r["message"], r)
        r = h.post("/api/freedrive", {"on": True, "sensitivity": 0})
        check("refuses entering freedrive with TEACH_SENS=0",
              not r["ok"] and "0%" in r["message"] and "disabled" in r["message"].lower(), r)

        # Live TEACH_SENS write before freedrive
        r = h.post("/api/teach-sensitivity", {"sensitivity": 100})
        g = h.get("/api/teach-sensitivity")
        check("POST/GET /api/teach-sensitivity sets and reads back 100%",
              r["ok"] and r["sensitivity"] == 100 and not r["disabled"] and g["sensitivity"] == 100, (r, g))

        # Enter freedrive -> set_motion_mode(2)
        r = h.post("/api/freedrive", {"on": True, "sensitivity": 100})
        s = h.wait_status(lambda x: x.get("freedrive"))
        check("entering freedrive sends set_motion_mode(2) and shows Position Freedrive badge",
              r["ok"] and s["freedrive"] and s["mode"] == 2
              and s["controlMode"]["id"] == "position_freedrive"
              and s["controlMode"]["label"] == "Position Freedrive", (r, s.get("controlMode")))

        # Live TEACH_SENS changes while actively in freedrive (80..115)
        for val in (80, 108, 115, 92):
            r = h.post("/api/teach-sensitivity", {"sensitivity": val})
            check(f"live TEACH_SENS={val}% accepted during active freedrive",
                  r["ok"] and r["sensitivity"] == val and mock.teach_sens == val and mock.mode == 2,
                  (r, mock.teach_sens, mock.mode))

        # Live torque updates stream at 100 Hz including 70% Guard 8 ceiling
        with mock.lock:
            mock.torque = [90.0, -91.0, 59.5, 22.4, -21.0, 15.4]
        s = h.wait_status(lambda x: x.get("torque", [0])[0] == 90.0, timeout=0.5)
        check("100 Hz torque stream reflects Guard 8 70% ceiling values promptly",
              s["torque"] == [90.0, -91.0, 59.5, 22.4, -21.0, 15.4]
              and s["torqueLoadPct"] == [75.0, 70.0, 70.0, 70.0, 70.0, 70.0],
              (s.get("torque"), s.get("torqueLoadPct")))

        # Setting TEACH_SENS=0 during freedrive disables freedrive cleanly
        r = h.post("/api/teach-sensitivity", {"sensitivity": 0})
        s = h.wait_status(lambda x: not x.get("freedrive") and x.get("teachSensitivity") == 0)
        check("TEACH_SENS=0 disables freedrive cleanly and flags teachSensDisabled",
              r["ok"] and not s["freedrive"] and s["teachSensDisabled"] is True
              and s["controlMode"]["label"] == "Position Hold", (r, s.get("controlMode")))

        # Re-enter at 105% and leave via set_motion_mode(0) -> clean return to armed-hold, zero brake/enable/motion writes
        r = h.post("/api/freedrive", {"on": True, "sensitivity": 105})
        s = h.wait_status(lambda x: x.get("freedrive"))
        enables_before = mock.enable_writes
        r2 = h.post("/api/freedrive", {"on": False})
        s2 = h.wait_status(lambda x: not x.get("freedrive") and x.get("mode") == 0)
        check("leaving freedrive sends set_motion_mode(0), returns directly to Position Hold without dropping brakes or re-arming",
              r["ok"] and r2["ok"] and not s2["freedrive"] and s2["controlMode"]["label"] == "Position Hold"
              and mock.brake_writes == 0 and mock.motion_writes == 0 and mock.enable_writes == enables_before,
              (r2, mock.brake_writes, mock.motion_writes, mock.enable_writes - enables_before))
    finally:
        h.close()
        mock.close()

    print("== 2. Stage 6 Native Torque Mode (0x20=3) badge via port 502 servo cache + Instant Stop (0x25=4) + refusals")
    mock = MockStage6UtraServer(enable_report100=True, support_servo_cache=True,
                                torque_mode_axis_mask=0x3F, initial_teach_sens=100)
    h = Harness(mock)
    try:
        h.wait_status(lambda x: x.get("live"))
        r = h.post("/api/freedrive", {"on": True, "sensitivity": 100})
        s = h.wait_status(lambda x: x.get("controlMode", {}).get("id") == "native_torque")
        check("detects Native Torque Mode (0x20=3) over TCP 502 cached servo register 0x20",
              r["ok"] and s["controlMode"]["label"] == "Native Torque Mode (0x20=3)"
              and s["controlMode"]["torqueModeActive"] is True
              and s["controlMode"]["torqueAxisMask"] == 0x3F
              and s["controlMode"]["source"] == "servo_reg_0x20", s.get("controlMode"))

        # Instant Stop (0x25=4) works EVEN when TCP control grant is revoked!
        with mock.lock:
            mock.tcp_control_granted = False
        r = h.post("/api/stop")
        s = h.wait_status(lambda x: not x.get("freedrive") and x.get("mode") == 0)
        check("Instant Stop (0x25=4) exits Native Torque Mode even when TCP control is not granted",
              r["ok"] and mock.stop_writes >= 1 and not s["freedrive"]
              and s["controlMode"]["torqueModeActive"] is False
              and s["controlMode"]["label"] == "Position Hold"
              and mock.brake_writes == 0, (r, s.get("controlMode"), mock.stop_writes))

        # Refusal when TCP control not granted
        r_fd = h.post("/api/freedrive", {"on": True, "sensitivity": 100})
        r_ts = h.post("/api/teach-sensitivity", {"sensitivity": 95})
        check("clean refusal when TCP control is not granted (code -5)",
              not r_fd["ok"] and "-5" in r_fd["message"] and "TCP control" in r_fd["message"]
              and not r_ts["ok"] and "-5" in r_ts["message"], (r_fd, r_ts))

        # Refusal when disarmed
        with mock.lock:
            mock.tcp_control_granted = True
            mock.enable = 0
        s = h.wait_status(lambda x: not x.get("enabled"))
        r_fd = h.post("/api/freedrive", {"on": True, "sensitivity": 100})
        r_ts = h.post("/api/teach-sensitivity", {"sensitivity": 95})
        check("clean refusal & Disarmed badge when arm is disarmed",
              s["controlMode"]["id"] == "disarmed"
              and not r_fd["ok"] and "motors are off" in r_fd["message"].lower()
              and not r_ts["ok"] and "disarmed" in r_ts["message"].lower(), (s.get("controlMode"), r_fd, r_ts))

        # Refusal when in fault
        with mock.lock:
            mock.enable = 0x3F
            mock.err = 30  # tau max limit
        s = h.wait_status(lambda x: x.get("err") == 30)
        r_fd = h.post("/api/freedrive", {"on": True, "sensitivity": 100})
        r_ts = h.post("/api/teach-sensitivity", {"sensitivity": 95})
        check("clean refusal & Fault badge when arm is in fault",
              s["controlMode"]["id"] == "fault"
              and not r_fd["ok"] and "fault" in r_fd["message"].lower()
              and not r_ts["ok"] and "fault" in r_ts["message"].lower(), (s.get("controlMode"), r_fd, r_ts))
    finally:
        h.close()
        mock.close()

    print("== 3. Graceful degradation (only 502 + 30001, no 30002 and no 0x60 cache) + optional native-status")
    mock = MockStage6UtraServer(enable_report100=False, support_servo_cache=False,
                                torque_mode_axis_mask=0, initial_teach_sens=95)
    h = Harness(mock)
    try:
        s = h.wait_status(lambda x: x.get("live"))
        check("falls back cleanly to 10 Hz port 30001 when port 30002 is unavailable",
              s["live"] and s["reportHz"] == 10 and s["reportPort"] == mock.report10_port,
              (s.get("reportHz"), s.get("reportPort")))
        r = h.post("/api/freedrive", {"on": True, "sensitivity": 95})
        s = h.wait_status(lambda x: x.get("freedrive"))
        check("gracefully degrades to Position Freedrive when servo 0x60 read is unsupported",
              r["ok"] and s["controlMode"]["id"] == "position_freedrive"
              and s["controlMode"]["label"] == "Position Freedrive"
              and s["controlMode"]["source"] == "motion_mode", (r, s.get("controlMode")))
    finally:
        h.close()
        mock.close()

    # Optional --native-status loopback HTTP endpoint
    mock = MockStage6UtraServer(enable_report100=True, support_servo_cache=False,
                                torque_mode_axis_mask=0, initial_teach_sens=100)
    ns = MockNativeStatusServer({
        "commission": {
            "torque_mode_active": True,
            "torque_mode_axis_mask": 0x07,
            "teach_sens": 104,
            "tcp_control_granted": True,
        }
    })
    h = Harness(mock, native_status_url=ns.url)
    try:
        h.wait_status(lambda x: x.get("live"))
        h.post("/api/freedrive", {"on": True, "sensitivity": 104})
        s = h.wait_status(lambda x: x.get("controlMode", {}).get("source") == "native_status")
        check("optional loopback native-status detects Native Torque Mode (0x20=3) and partial axis mask 0x07",
              s["controlMode"]["id"] == "native_torque"
              and s["controlMode"]["label"] == "Native Torque Mode (0x20=3)"
              and s["controlMode"]["torqueAxisMask"] == 0x07
              and s["controlMode"]["source"] == "native_status", s.get("controlMode"))

        # Page & DOM ID checks
        code, page = h.get_raw("/")
        with open(os.path.join(SCRIPTS, "web", "featureset.js"), encoding="utf-8") as f:
            wanted = sorted(set(re.findall(r'\$\("([A-Za-z]+)"\)', f.read())))
        ids = re.findall(r'\sid="([A-Za-z]+)"', page)
        missing = [i for i in wanted if ids.count(i) != 1]
        check("served HTML contains every featureset.js DOM ID exactly once and Freedrive config",
              code == 200 and not missing
              and '"torqueRated": [120.0, 130.0, 85.0, 32.0, 30.0, 22.0]' in page
              and '"torqueCeilingRatio": 0.7' in page
              and '"teachSensMin": 80' in page and '"teachSensMax": 115' in page,
              (code, missing))
    finally:
        h.close()
        ns.close()
        mock.close()

    # Loopback-only guard for --native-status
    try:
        jog_server.validate_native_status_url("http://192.168.1.43:8080/status")
        rejected = False
    except ValueError:
        rejected = True
    check("validate_native_status_url rejects non-loopback URLs (zero hardware/network contact)", rejected)

    print("== 4. Stock-firmware compatibility (TEACH_SENS write stops arm -> automatic Enable -> mode 2)")
    mock = MockStage6UtraServer(enable_report100=False, support_servo_cache=False,
                                torque_mode_axis_mask=0, initial_teach_sens=0, stock_stop_on_teach=True)
    h = Harness(mock)
    try:
        h.wait_status(lambda x: x.get("live"))
        r = h.post("/api/freedrive", {"on": True})  # default 90%
        s = h.wait_status(lambda x: x.get("freedrive"))
        check("stock firmware default 90% recovers from 0x48 stop via Enable and enters freedrive",
              r["ok"] and s["freedrive"] and s["teachSensitivity"] == 90 and mock.enable_writes >= 1,
              (r, s.get("teachSensitivity"), mock.enable_writes))
        r_again = h.post("/api/freedrive", {"on": True, "sensitivity": 110})
        check("POST /api/freedrive while already in freedrive keeps legacy refusal message",
              not r_again["ok"] and "leave freedrive first" in r_again["message"], r_again)
    finally:
        h.close()
        mock.close()

    print(f"\nSummary: {len(failures)} failure(s).")
    if failures:
        for item in failures:
            print("  FAILED:", item)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
