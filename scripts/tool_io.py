"""J6 Tool-I/O (TGPIO RS-485 / 24 V) and Motorized Gripper Controller (`FlxiE2`, `FlxiV`).

Encapsulates all RS-485 line-2 (`RS485_LINE.TGPIO = 2` / `/dev/ttyUT1`) operations over a live
`UtraApiTcp` connection:
  - `TGPIO` (`id=1`): 24 V tool power rail (`FUNCTRL 0x10` bit 0), 16-bit digital inputs/outputs
    (`0x6E`/`0x6F` & `0x13`), and analog input channels.
  - `FlxiE2` (`id=101`): parallel motorized gripper (`UtraFlxiE2Api`: `0..100 mm` aperture, position
    mode `1` & current mode `3`, velocity/current limits, `UNLOCK_FUN 0x22`, `SENSER1 0x60` live
    grasp state / aperture / current / force, error reset).
  - `FlxiV` (`id=102`): vacuum gripper (`UtraFlxiVApi`: suction on/release, `SENSER1 0x60` vacuum
    hold & gauge pressure in kPa, error reset).

Design invariants:
  - Never stalls status polling when no device answers on `/dev/ttyUT1`: non-blocking SDK lock
    acquisition for background polls plus exponential/fixed backoff (`ABSENT_RETRY_S`) per absent device.
  - Cleanly separates safe release/open/power-off commands from energizing commands so the caller
    (`jog_server.py`) can enforce fail-closed E-stop / halted-session safety without ever blocking
    an emergency release or 24 V rail shutoff.
"""
from __future__ import annotations

import math
import os
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SDK_DIR = os.path.join(ROOT, "ut_sdk_python", "utapi")
if SDK_DIR not in sys.path:
    sys.path.insert(0, SDK_DIR)

from base.arm_reg import RS485_LINE  # noqa: E402
from utra.utra_flxie_api import UtraFlxiE2Api  # noqa: E402
from utra.utra_flxiv_api import UtraFlxiVApi  # noqa: E402

TGPIO_LINE = RS485_LINE.TGPIO  # 2 (/dev/ttyUT1)
TGPIO_ID = 1
FLXIE2_ID = 101
FLXIV_ID = 102

TGPIO_REG_FUNCTRL = 0x10
TGPIO_REG_DIGITOU = 0x13
TGPIO_REG_BUS_VOLT = 0x2A
TGPIO_REG_BUS_CURR = 0x2B
TGPIO_REG_ERROR = 0x2F
TGPIO_REG_RESET_ERR = 0x0C

POLL_INTERVAL_S = 0.80
ABSENT_RETRY_S = 3.0

GRASP_LABELS = {0: "open", 1: "moving", 2: "grasped", 3: "closed_empty"}
SUCTION_LABELS = {0: "released", 1: "searching", 2: "holding", 3: "venting"}

VALID_TOOLS = ("flxie2", "flxiv", "tgpio")

FLXIE2_PRESETS = {
    "open": {
        "id": "open",
        "name": "Open",
        "width_mm": 85.0,
        "force_a": 1.0,
        "speed_mm_s": 120.0,
        "mode": 1,
        "safe_release": True,
    },
    "soft_pinch": {
        "id": "soft_pinch",
        "name": "Soft Pinch",
        "width_mm": 12.0,
        "force_a": 0.45,
        "speed_mm_s": 70.0,
        "mode": 1,
        "safe_release": False,
    },
    "firm_grasp": {
        "id": "firm_grasp",
        "name": "Firm Grasp",
        "width_mm": 0.0,
        "force_a": 1.50,
        "speed_mm_s": 90.0,
        "mode": 1,
        "safe_release": False,
    },
    "chess_piece": {
        "id": "chess_piece",
        "name": "Chess Piece",
        "width_mm": 22.0,
        "force_a": 0.65,
        "speed_mm_s": 60.0,
        "mode": 1,
        "safe_release": False,
    },
}


class ToolIoError(Exception):
    """Recoverable Tool-I/O or gripper failure (device offline, timeout, or command rejected)."""


class ToolIoValidationError(ToolIoError):
    """Invalid user or program parameter for a Tool-I/O / gripper command (HTTP 400)."""


class ToolIoSafetyError(ToolIoError):
    """Fail-closed safety refusal (E-stop active, controller fault, or arm session halted)."""


class GraspFailed(ToolIoError):
    """Grasp verification failed (`expect_grasp=True` did not detect a held workpiece)."""


def _ok_ret(ret) -> bool:
    if isinstance(ret, bool):
        return False
    if isinstance(ret, (int, float)):
        return math.isfinite(ret) and int(round(ret)) == 0 and abs(float(ret)) < 1e-6
    return False


def _num(value, name: str, lo: float, hi: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ToolIoValidationError(f"Invalid {name}: {value!r} (expected a number from {lo:g} to {hi:g}).")
    v = float(value)
    if not lo <= v <= hi:
        raise ToolIoValidationError(f"Invalid {name}: {v:g} (expected {lo:g} to {hi:g}).")
    return v


def _pin(value, name: str = "pin") -> int:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or value != int(value):
        raise ToolIoValidationError(f"Invalid {name}: {value!r} (expected integer 0 to 15).")
    p = int(value)
    if not 0 <= p <= 15:
        raise ToolIoValidationError(f"Invalid {name}: {p} (expected 0 to 15).")
    return p


def _bit_list(mask: int, count: int = 4):
    return [(int(mask) >> i) & 1 for i in range(count)]


class ToolIoController:
    """Thread-safe controller for J6 TGPIO (`id=1`), `FlxiE2` (`id=101`), and `FlxiV` (`id=102`)."""

    def __init__(self, arm_client, sdk_lock, *, active_tool: str = "flxie2"):
        self.arm = arm_client
        self.sdk_lock = sdk_lock
        self.flxie2_api = UtraFlxiE2Api(arm_client, id=FLXIE2_ID)
        self.flxiv_api = UtraFlxiVApi(arm_client, id=FLXIV_ID)
        self._state_lock = threading.Lock()
        self.active_tool = active_tool if active_tool in VALID_TOOLS else "flxie2"

        self._last_poll = 0.0
        self._retry_after = {"tgpio": 0.0, "flxie2": 0.0, "flxiv": 0.0}
        self._updated_at = 0.0

        self._tgpio = {
            "connected": False,
            "status": "standby",
            "rail24v": True,
            "funCtrl": 1,
            "digitIn": 0,
            "digitOut": 0,
            "inputs": [0, 0, 0, 0],
            "outputs": [0, 0, 0, 0],
            "analogIn": [0.0, 0.0],
            "busVolt": 0.0,
            "busCurr": 0.0,
            "errorCode": 0,
        }
        self._flxie2 = {
            "connected": False,
            "status": "standby",
            "id": FLXIE2_ID,
            "enabled": False,
            "motionMode": 1,
            "unlocked": False,
            "posTargetMm": 85.0,
            "posCurrentMm": 85.0,
            "velLimitMmS": 120.0,
            "currLimitA": 1.5,
            "currActualA": 0.0,
            "forceEstN": 0.0,
            "graspState": 0,
            "graspLabel": "open",
            "graspDetected": False,
            "errorCode": 0,
            "busVolt": 0.0,
        }
        self._flxiv = {
            "connected": False,
            "status": "standby",
            "id": FLXIV_ID,
            "enabled": False,
            "motionMode": 0,
            "suctionOn": False,
            "pressureKpa": 0.0,
            "vacuumPct": 0.0,
            "suctionState": 0,
            "suctionLabel": "released",
            "vacuumHold": False,
            "errorCode": 0,
        }

    # ---- Tool selector & cached telemetry snapshot ------------------------------------------------------------

    def select_tool(self, tool: str) -> dict:
        if not isinstance(tool, str) or tool not in VALID_TOOLS:
            raise ToolIoValidationError(f"Unsupported tool: {tool!r} (use {', '.join(VALID_TOOLS)}).")
        with self._state_lock:
            self.active_tool = tool
        return self.snapshot()

    def snapshot(self) -> dict:
        with self._state_lock:
            return {
                "activeTool": self.active_tool,
                "line": TGPIO_LINE,
                "busDevice": "/dev/ttyUT1",
                "updatedAt": round(self._updated_at, 3),
                "tgpio": dict(self._tgpio, inputs=list(self._tgpio["inputs"]),
                              outputs=list(self._tgpio["outputs"]),
                              analogIn=list(self._tgpio["analogIn"])),
                "flxie2": dict(self._flxie2),
                "flxiv": dict(self._flxiv),
                "presets": {k: dict(v) for k, v in FLXIE2_PRESETS.items()},
            }

    # ---- Non-stalling background & forced polling -------------------------------------------------------------

    def _call_locked(self, fn, *args, force: bool = False):
        """Acquire sdk_lock for a SINGLE fast SDK call so background polling never holds the lock across RPCs."""
        acquired = self.sdk_lock.acquire(blocking=True, timeout=1.5) if force \
            else self.sdk_lock.acquire(timeout=0.01)
        if not acquired:
            return False, None
        try:
            return True, fn(*args)
        except Exception:
            return True, None
        finally:
            self.sdk_lock.release()

    def poll(self, *, force: bool = False) -> dict:
        """Refresh line-2 telemetry without blocking motion, the watchdog, or status when devices are absent."""
        now = time.monotonic()
        if not force and now - self._last_poll < POLL_INTERVAL_S:
            return self.snapshot()
        self._last_poll = now
        self._poll_tgpio(now, force=force)
        rail_on = self._tgpio["rail24v"] if self._tgpio["connected"] else True
        self._poll_flxie2(now, force=force, rail_on=rail_on)
        self._poll_flxiv(now, force=force, rail_on=rail_on)
        with self._state_lock:
            self._updated_at = time.monotonic()
        return self.snapshot()

    def _poll_tgpio(self, now: float, *, force: bool):
        if not force and now < self._retry_after["tgpio"]:
            return
        got_i, res_i = self._call_locked(self.arm.get_tgpio_in, force=force)
        if not got_i:
            return
        got_o, res_o = self._call_locked(self.arm.get_tgpio_out, force=force)
        if not got_o:
            return
        ret_i, ins = res_i if isinstance(res_i, tuple) and len(res_i) == 2 else (-1, None)
        ret_o, outs = res_o if isinstance(res_o, tuple) and len(res_o) == 2 else (-1, None)
        if not (_ok_ret(ret_i) and isinstance(ins, list) and len(ins) >= 3
                and _ok_ret(ret_o) and isinstance(outs, list) and len(outs) >= 2):
            self._retry_after["tgpio"] = now + ABSENT_RETRY_S
            with self._state_lock:
                self._tgpio["connected"] = False
                self._tgpio["status"] = "standby"
            return
        fun_ctrl = int(ins[0])
        digit_in = int(ins[1]) & 0xFFFF
        digit_out = int(outs[1]) & 0xFFFF
        acnt = max(0, min(8, int(ins[2])))
        analogs = [round(float(ins[3 + k]), 3) for k in range(acnt) if 3 + k < len(ins)]
        rail_24v = bool(fun_ctrl & 0x0001)
        bus_volt = analogs[0] if len(analogs) >= 1 else (24.0 if rail_24v else 0.0)
        bus_curr = analogs[1] if len(analogs) >= 2 else 0.0
        err_code = self._tgpio["errorCode"]
        if force or not self._tgpio["connected"]:
            got_e, res_e = self._call_locked(
                self.arm.get_utrc_int8_now, TGPIO_LINE, TGPIO_ID, TGPIO_REG_ERROR, force=force
            )
            if got_e and isinstance(res_e, tuple) and len(res_e) == 2 and _ok_ret(res_e[0]) and isinstance(res_e[1], int):
                err_code = int(res_e[1]) & 0xFF
        self._retry_after["tgpio"] = 0.0
        with self._state_lock:
            self._tgpio.update({
                "connected": True,
                "status": "connected",
                "rail24v": rail_24v,
                "funCtrl": fun_ctrl,
                "digitIn": digit_in,
                "digitOut": digit_out,
                "inputs": _bit_list(digit_in, 4),
                "outputs": _bit_list(digit_out, 4),
                "analogIn": analogs,
                "busVolt": round(bus_volt, 2),
                "busCurr": round(bus_curr, 3),
                "errorCode": err_code,
            })

    def _poll_flxie2(self, now: float, *, force: bool, rail_on: bool):
        if not rail_on:
            with self._state_lock:
                self._flxie2["connected"] = False
                self._flxie2["status"] = "unpowered"
                self._flxie2["enabled"] = False
                self._flxie2["currActualA"] = 0.0
                self._flxie2["forceEstN"] = 0.0
                self._flxie2["graspState"] = 0
                self._flxie2["graspLabel"] = "open"
                self._flxie2["graspDetected"] = False
                self._flxie2["busVolt"] = 0.0
            return
        if not force and now < self._retry_after["flxie2"]:
            return
        got_s, res_s = self._call_locked(self.flxie2_api.get_senser, force=force)
        if not got_s:
            return
        ret_s, sen = res_s if isinstance(res_s, tuple) and len(res_s) == 2 else (-1, None)
        if not (_ok_ret(ret_s) and isinstance(sen, list) and len(sen) >= 4):
            self._retry_after["flxie2"] = now + ABSENT_RETRY_S
            with self._state_lock:
                self._flxie2["connected"] = False
                self._flxie2["status"] = "standby"
            return
        grasp_state = int(round(float(sen[0])))
        pos_cur = float(sen[1])
        curr_act = float(sen[2])
        force_n = float(sen[3])
        was_connected = self._flxie2["connected"]
        enabled = self._flxie2["enabled"]
        mode = self._flxie2["motionMode"]
        pos_tgt = self._flxie2["posTargetMm"]
        curr_lim = self._flxie2["currLimitA"]
        vel_lim = self._flxie2["velLimitMmS"]
        err_code = self._flxie2["errorCode"]
        bus_volt = self._flxie2["busVolt"] or self._tgpio["busVolt"] or 24.0
        # Read secondary control registers only on initial discovery or explicit force=True.
        if force or not was_connected:
            for fn, attr in (
                (self.flxie2_api.get_motion_enable, "enabled"),
                (self.flxie2_api.get_motion_mode, "mode"),
                (self.flxie2_api.get_pos_target, "pos_tgt"),
                (self.flxie2_api.get_curr_limit, "curr_lim"),
                (self.flxie2_api.get_vel_limit_max, "vel_lim"),
                (self.flxie2_api.get_error_code, "err_code"),
                (self.flxie2_api.get_bus_volt, "bus_volt"),
            ):
                got, res = self._call_locked(fn, force=force)
                if not got or not (isinstance(res, tuple) and len(res) == 2 and _ok_ret(res[0])):
                    continue
                val = res[1]
                if attr == "enabled":
                    enabled = bool(val)
                elif attr == "mode":
                    mode = int(val)
                elif attr == "pos_tgt":
                    pos_tgt = float(val)
                elif attr == "curr_lim":
                    curr_lim = float(val)
                elif attr == "vel_lim":
                    vel_lim = float(val)
                elif attr == "err_code":
                    err_code = int(val) & 0xFF
                elif attr == "bus_volt":
                    bus_volt = float(val)
        self._retry_after["flxie2"] = 0.0
        with self._state_lock:
            self._flxie2.update({
                "connected": True,
                "status": "connected",
                "enabled": enabled,
                "motionMode": mode,
                "posTargetMm": round(pos_tgt, 2),
                "posCurrentMm": round(pos_cur, 2),
                "velLimitMmS": round(vel_lim, 1),
                "currLimitA": round(curr_lim, 2),
                "currActualA": round(curr_act, 3),
                "forceEstN": round(force_n, 2),
                "graspState": grasp_state,
                "graspLabel": GRASP_LABELS.get(grasp_state, "open"),
                "graspDetected": grasp_state == 2,
                "errorCode": err_code,
                "busVolt": round(bus_volt, 2),
            })

    def _poll_flxiv(self, now: float, *, force: bool, rail_on: bool):
        if not rail_on:
            with self._state_lock:
                self._flxiv["connected"] = False
                self._flxiv["status"] = "unpowered"
                self._flxiv["enabled"] = False
                self._flxiv["suctionOn"] = False
                self._flxiv["pressureKpa"] = 0.0
                self._flxiv["vacuumPct"] = 0.0
                self._flxiv["suctionState"] = 0
                self._flxiv["suctionLabel"] = "released"
                self._flxiv["vacuumHold"] = False
            return
        if not force and now < self._retry_after["flxiv"]:
            return
        got_s, res_s = self._call_locked(self.flxiv_api.get_senser, force=force)
        if not got_s:
            return
        ret_s, sen = res_s if isinstance(res_s, tuple) and len(res_s) == 2 else (-1, None)
        if not (_ok_ret(ret_s) and isinstance(sen, list) and len(sen) >= 4):
            self._retry_after["flxiv"] = now + ABSENT_RETRY_S
            with self._state_lock:
                self._flxiv["connected"] = False
                self._flxiv["status"] = "standby"
            return
        suc_state = int(round(float(sen[0])))
        kpa = float(sen[1])
        vac_pct = float(sen[2])
        was_connected = self._flxiv["connected"]
        enabled = self._flxiv["enabled"]
        mode = self._flxiv["motionMode"]
        err_code = self._flxiv["errorCode"]
        if force or not was_connected:
            for fn, attr in (
                (self.flxiv_api.get_motion_enable, "enabled"),
                (self.flxiv_api.get_motion_mode, "mode"),
                (self.flxiv_api.get_error_code, "err_code"),
            ):
                got, res = self._call_locked(fn, force=force)
                if not got or not (isinstance(res, tuple) and len(res) == 2 and _ok_ret(res[0])):
                    continue
                val = res[1]
                if attr == "enabled":
                    enabled = bool(val)
                elif attr == "mode":
                    mode = int(val)
                elif attr == "err_code":
                    err_code = int(val) & 0xFF
        self._retry_after["flxiv"] = 0.0
        with self._state_lock:
            self._flxiv.update({
                "connected": True,
                "status": "connected",
                "enabled": enabled,
                "motionMode": mode,
                "suctionOn": bool(enabled and mode == 1),
                "pressureKpa": round(kpa, 2),
                "vacuumPct": round(vac_pct, 1),
                "suctionState": suc_state,
                "suctionLabel": SUCTION_LABELS.get(suc_state, "released"),
                "vacuumHold": suc_state == 2,
                "errorCode": err_code,
            })

    # ---- Validation helpers (called before safety gating so bad inputs always return HTTP 400) ----------------

    @staticmethod
    def validate_flxie2(body):
        if not isinstance(body, dict):
            raise ToolIoValidationError("FlxiE2 command must be a JSON object.")
        action = str(body.get("action") or "move").lower()
        if action == "preset":
            ToolIoController.validate_preset(body)
            return
        valid_actions = ("open", "close", "grasp", "move", "unlock", "lock", "disable", "reset_error")
        if action not in valid_actions:
            raise ToolIoValidationError(f"Unsupported FlxiE2 action: {action!r} (use {', '.join(valid_actions)}).")
        if "timeout_s" in body and body["timeout_s"] is not None:
            _num(body["timeout_s"], "timeout_s", 0.2, 30.0)
        if action not in ("reset_error", "unlock", "lock", "disable"):
            mode = body.get("mode", 1)
            if isinstance(mode, bool) or not isinstance(mode, int) or mode not in (1, 3):
                raise ToolIoValidationError(f"Unsupported FlxiE2 motion mode: {mode!r} (use 1=position or 3=current).")
            if "width_mm" in body and body["width_mm"] is not None:
                _num(body["width_mm"], "width_mm", 0.0, 100.0)
            if "force_a" in body and body["force_a"] is not None:
                _num(body["force_a"], "force_a", 0.1, 2.5)
            if "speed_mm_s" in body and body["speed_mm_s"] is not None:
                _num(body["speed_mm_s"], "speed_mm_s", 10.0, 300.0)
            if "tau_target_a" in body and body["tau_target_a"] is not None:
                _num(body["tau_target_a"], "tau_target_a", -2.5, 2.5)

    @staticmethod
    def validate_preset(body):
        if not isinstance(body, dict):
            raise ToolIoValidationError("FlxiE2 preset command must be a JSON object.")
        preset_id = body.get("preset")
        if not isinstance(preset_id, str) or preset_id not in FLXIE2_PRESETS:
            raise ToolIoValidationError(
                f"Unsupported FlxiE2 preset: {preset_id!r} (use {', '.join(FLXIE2_PRESETS)})."
            )
        if "timeout_s" in body and body["timeout_s"] is not None:
            _num(body["timeout_s"], "timeout_s", 0.2, 30.0)

    @staticmethod
    def validate_flxiv(body):
        if not isinstance(body, dict):
            raise ToolIoValidationError("FlxiV command must be a JSON object.")
        action = str(body.get("action") or "release").lower()
        valid_actions = ("suction", "grasp", "on", "release", "open", "off", "disable", "reset_error")
        if action not in valid_actions:
            raise ToolIoValidationError(f"Unsupported FlxiV action: {action!r} (use suction, grasp, release, reset_error).")
        if "timeout_s" in body and body["timeout_s"] is not None:
            _num(body["timeout_s"], "timeout_s", 0.2, 30.0)

    @staticmethod
    def validate_tgpio(body):
        if not isinstance(body, dict):
            raise ToolIoValidationError("TGPIO command must be a JSON object.")
        if body.get("pin") is not None:
            _pin(body["pin"], "TGPIO pin")
        if not any(body.get(k) is not None for k in ("rail_24v", "pin", "digit_out", "reset_error")):
            raise ToolIoValidationError("Specify rail_24v, pin/value, digit_out, or reset_error for TGPIO.")

    # ---- Safety classification helpers (used by jog_server.py for fail-closed gating) -------------------------

    @staticmethod
    def is_flxie2_safe_action(body: dict) -> bool:
        action = str((body or {}).get("action") or "move").lower()
        if action in ("open", "unlock", "disable", "reset_error"):
            return True
        if action == "preset" and str((body or {}).get("preset") or "").lower() == "open":
            return True
        return False

    @staticmethod
    def is_flxiv_safe_action(body: dict) -> bool:
        action = str((body or {}).get("action") or "release").lower()
        return action in ("release", "open", "off", "disable", "reset_error")

    @staticmethod
    def is_tgpio_safe_action(body: dict) -> bool:
        b = body or {}
        if b.get("rail_24v") is True:
            return False
        if b.get("pin") is not None and int(bool(b.get("value", 0))) == 1:
            return False
        if b.get("digit_out") is not None:
            mask = int(b.get("mask", 0xFFFF)) & 0xFFFF
            if (int(b["digit_out"]) & mask) != 0:
                return False
        return True

    # ---- Commands: FlxiE2 -------------------------------------------------------------------------------------

    def command_flxie2(self, body: dict, *, sleep_fn=time.sleep, check_abort=None):
        """Execute a validated FlxiE2 command; returns `(message, snapshot)`."""
        if not isinstance(body, dict):
            raise ToolIoValidationError("FlxiE2 command must be a JSON object.")
        action = str(body.get("action") or "move").lower()
        if action == "preset":
            return self.apply_preset(body.get("preset"), expect_grasp=bool(body.get("expect_grasp", False)),
                                     timeout_s=body.get("timeout_s", 3.0),
                                     sleep_fn=sleep_fn, check_abort=check_abort)
        valid_actions = ("open", "close", "grasp", "move", "unlock", "lock", "disable", "reset_error")
        if action not in valid_actions:
            raise ToolIoValidationError(f"Unsupported FlxiE2 action: {action!r} (use {', '.join(valid_actions)}).")

        timeout_s = _num(body.get("timeout_s", 3.0), "timeout_s", 0.2, 30.0)
        expect_grasp = bool(body.get("expect_grasp", False))
        wait_settle = bool(body.get("wait", True))

        with self._state_lock:
            self.active_tool = "flxie2"

        if action == "reset_error":
            with self.sdk_lock:
                ret = self.flxie2_api.reset_err()
                if not _ok_ret(ret):
                    raise ToolIoError(f"FlxiE2 did not answer reset_err on /dev/ttyUT1 (code {ret}).")
            snap = self.poll(force=True)
            return "FlxiE2 error cleared.", snap

        if action in ("unlock", "lock"):
            val = 1 if action == "unlock" else 0
            with self.sdk_lock:
                ret = self.flxie2_api.set_unlock_function(val)
                if not _ok_ret(ret):
                    raise ToolIoError(f"FlxiE2 did not answer UNLOCK_FUN on /dev/ttyUT1 (code {ret}).")
            with self._state_lock:
                self._flxie2["unlocked"] = bool(val)
            snap = self.poll(force=True)
            return ("FlxiE2 jaws unlocked." if val else "FlxiE2 jaws locked."), snap

        if action == "disable":
            with self.sdk_lock:
                ret = self.flxie2_api.set_motion_enable(0)
                if not _ok_ret(ret):
                    raise ToolIoError(f"FlxiE2 did not answer disable on /dev/ttyUT1 (code {ret}).")
            snap = self.poll(force=True)
            return "FlxiE2 disabled.", snap

        mode = int(body.get("mode", 1))
        if mode not in (1, 3):
            raise ToolIoValidationError(f"Unsupported FlxiE2 motion mode: {mode!r} (use 1=position or 3=current).")

        default_width = 85.0 if action == "open" else 0.0
        width_mm = _num(body.get("width_mm", default_width), "width_mm", 0.0, 100.0)
        force_a = _num(body.get("force_a", 1.2 if action != "open" else 1.0), "force_a", 0.1, 2.5)
        speed_mm_s = _num(body.get("speed_mm_s", 120.0), "speed_mm_s", 10.0, 300.0)
        tau_target = _num(body.get("tau_target_a", -force_a if action == "open" else force_a),
                          "tau_target_a", -2.5, 2.5)

        with self.sdk_lock:
            r_un = self.flxie2_api.set_unlock_function(0)
            if not _ok_ret(r_un):
                raise ToolIoError("FlxiE2 is offline or unpowered on /dev/ttyUT1 (check 24 V rail and cable).")
            for fn, val, label in (
                (self.flxie2_api.set_motion_mode, mode, "motion_mode"),
                (self.flxie2_api.set_curr_limit, force_a, "curr_limit"),
                (self.flxie2_api.set_tau_limit_max, force_a, "tau_limit_max"),
                (self.flxie2_api.set_tau_limit_min, -force_a, "tau_limit_min"),
                (self.flxie2_api.set_vel_limit_max, speed_mm_s, "vel_limit_max"),
                (self.flxie2_api.set_vel_limit_min, -speed_mm_s, "vel_limit_min"),
                (self.flxie2_api.set_motion_enable, 1, "motion_enable"),
            ):
                ret = fn(val)
                if not _ok_ret(ret):
                    raise ToolIoError(f"FlxiE2 refused {label} (code {ret}).")
            if mode == 1:
                ret = self.flxie2_api.set_pos_target(width_mm)
            else:
                ret = self.flxie2_api.set_tau_target(tau_target)
            if not _ok_ret(ret):
                raise ToolIoError(f"FlxiE2 refused target command (code {ret}).")
        with self._state_lock:
            self._flxie2["unlocked"] = False

        if wait_settle:
            deadline = time.monotonic() + timeout_s
            sleep_fn(0.05)
            while True:
                if check_abort is not None:
                    why = check_abort()
                    if why:
                        raise ToolIoError(f"FlxiE2 command interrupted: {why}")
                snap = self.poll(force=True)
                e2 = snap["flxie2"]
                if not e2["connected"]:
                    raise ToolIoError("FlxiE2 disconnected during motion.")
                if e2["errorCode"]:
                    raise ToolIoError(f"FlxiE2 reported fault code {e2['errorCode']}.")
                if e2["graspState"] == 2:
                    break
                if mode == 1 and e2["graspState"] != 1 and abs(e2["posCurrentMm"] - width_mm) <= 0.8:
                    break
                if mode == 3 and e2["graspState"] in (0, 2, 3):
                    break
                if time.monotonic() >= deadline:
                    raise ToolIoError(
                        f"FlxiE2 timed out after {timeout_s:g} s (at {e2['posCurrentMm']:.1f} mm, "
                        f"target {width_mm:.1f} mm)."
                    )
                sleep_fn(0.05)
        else:
            snap = self.poll(force=True)

        e2 = snap["flxie2"]
        if expect_grasp and not e2["graspDetected"]:
            raise GraspFailed(
                f"FlxiE2 grasp check failed: no workpiece detected (aperture {e2['posCurrentMm']:.1f} mm, "
                f"current {e2['currActualA']:.2f} A, state {e2['graspLabel']})."
            )
        if e2["graspDetected"]:
            msg = (f"FlxiE2 grasp detected at {e2['posCurrentMm']:.1f} mm "
                   f"({e2['currActualA']:.2f} A / {e2['forceEstN']:.1f} N).")
        elif action == "open":
            msg = f"FlxiE2 opened to {e2['posCurrentMm']:.1f} mm."
        else:
            msg = f"FlxiE2 moved to {e2['posCurrentMm']:.1f} mm (limit {force_a:.2f} A)."
        return msg, snap

    def apply_preset(self, preset_id: str, *, expect_grasp: bool = False, timeout_s: float = 3.0,
                     sleep_fn=time.sleep, check_abort=None):
        if not isinstance(preset_id, str) or preset_id not in FLXIE2_PRESETS:
            raise ToolIoValidationError(
                f"Unsupported FlxiE2 preset: {preset_id!r} (use {', '.join(FLXIE2_PRESETS)})."
            )
        p = FLXIE2_PRESETS[preset_id]
        action = "open" if preset_id == "open" else "grasp"
        msg, snap = self.command_flxie2(
            {
                "action": action,
                "width_mm": p["width_mm"],
                "force_a": p["force_a"],
                "speed_mm_s": p["speed_mm_s"],
                "mode": p["mode"],
                "expect_grasp": expect_grasp,
                "timeout_s": timeout_s,
            },
            sleep_fn=sleep_fn,
            check_abort=check_abort,
        )
        return f"Preset {p['name']}: {msg}", snap

    # ---- Commands: FlxiV --------------------------------------------------------------------------------------

    def command_flxiv(self, body: dict, *, sleep_fn=time.sleep, check_abort=None):
        """Execute a validated FlxiV vacuum command; returns `(message, snapshot)`."""
        if not isinstance(body, dict):
            raise ToolIoValidationError("FlxiV command must be a JSON object.")
        action = str(body.get("action") or "release").lower()
        valid_actions = ("suction", "grasp", "on", "release", "open", "off", "disable", "reset_error")
        if action not in valid_actions:
            raise ToolIoValidationError(f"Unsupported FlxiV action: {action!r} (use suction, grasp, release, reset_error).")
        timeout_s = _num(body.get("timeout_s", 2.5), "timeout_s", 0.2, 30.0)
        expect_grasp = bool(body.get("expect_grasp", False))
        wait_settle = bool(body.get("wait", True))

        with self._state_lock:
            self.active_tool = "flxiv"

        if action == "reset_error":
            with self.sdk_lock:
                ret = self.flxiv_api.reset_err()
                if not _ok_ret(ret):
                    raise ToolIoError(f"FlxiV did not answer reset_err on /dev/ttyUT1 (code {ret}).")
            snap = self.poll(force=True)
            return "FlxiV error cleared.", snap

        energize = action in ("suction", "grasp", "on")
        with self.sdk_lock:
            if energize:
                r1 = self.flxiv_api.set_motion_mode(1)
                r2 = self.flxiv_api.set_motion_enable(1) if _ok_ret(r1) else r1
            else:
                r1 = self.flxiv_api.set_motion_enable(0)
                r2 = self.flxiv_api.set_motion_mode(0) if _ok_ret(r1) else r1
            if not (_ok_ret(r1) and _ok_ret(r2)):
                raise ToolIoError("FlxiV is offline or unpowered on /dev/ttyUT1 (check 24 V rail and cable).")

        if wait_settle:
            deadline = time.monotonic() + timeout_s
            sleep_fn(0.05)
            settle_start = time.monotonic()
            while True:
                if check_abort is not None:
                    why = check_abort()
                    if why:
                        raise ToolIoError(f"FlxiV command interrupted: {why}")
                snap = self.poll(force=True)
                fv = snap["flxiv"]
                if not fv["connected"]:
                    raise ToolIoError("FlxiV disconnected during operation.")
                if fv["errorCode"]:
                    raise ToolIoError(f"FlxiV reported fault code {fv['errorCode']}.")
                if energize:
                    if fv["vacuumHold"]:
                        break
                    if not expect_grasp and time.monotonic() - settle_start >= 0.35:
                        break
                else:
                    if fv["suctionState"] == 0 and abs(fv["pressureKpa"]) <= 3.0:
                        break
                if time.monotonic() >= deadline:
                    if energize and expect_grasp:
                        raise GraspFailed(
                            f"FlxiV vacuum seal not detected after {timeout_s:g} s "
                            f"(pressure {fv['pressureKpa']:.1f} kPa)."
                        )
                    break
                sleep_fn(0.05)
        else:
            snap = self.poll(force=True)

        fv = snap["flxiv"]
        if energize and expect_grasp and not fv["vacuumHold"]:
            raise GraspFailed(f"FlxiV vacuum seal not detected (pressure {fv['pressureKpa']:.1f} kPa).")
        if energize:
            msg = (f"FlxiV vacuum hold active ({fv['pressureKpa']:.1f} kPa, {fv['vacuumPct']:.0f}%)."
                   if fv["vacuumHold"]
                   else f"FlxiV suction on ({fv['pressureKpa']:.1f} kPa, searching for seal).")
        else:
            msg = f"FlxiV vacuum released ({fv['pressureKpa']:.1f} kPa)."
        return msg, snap

    # ---- Commands: TGPIO --------------------------------------------------------------------------------------

    def command_tgpio(self, body: dict):
        """Execute a validated TGPIO 24 V rail or digital output command; returns `(message, snapshot)`."""
        if not isinstance(body, dict):
            raise ToolIoValidationError("TGPIO command must be a JSON object.")
        notes = []

        if body.get("reset_error"):
            with self.sdk_lock:
                ret = self.arm.set_utrc_int8_now(TGPIO_LINE, TGPIO_ID, TGPIO_REG_RESET_ERR, TGPIO_REG_RESET_ERR)
                if not _ok_ret(ret):
                    raise ToolIoError(f"TGPIO did not answer reset_err on /dev/ttyUT1 (code {ret}).")
            notes.append("TGPIO error cleared")

        if "rail_24v" in body and body["rail_24v"] is not None:
            on = bool(body["rail_24v"])
            with self._state_lock:
                cur_fun = int(self._tgpio["funCtrl"])
            new_fun = (cur_fun | 0x0001) if on else (cur_fun & ~0x0001)
            with self.sdk_lock:
                ret = self.arm.set_utrc_int32_now(TGPIO_LINE, TGPIO_ID, TGPIO_REG_FUNCTRL, new_fun)
                if not _ok_ret(ret):
                    raise ToolIoError(f"TGPIO refused 24 V rail change on /dev/ttyUT1 (code {ret}).")
            with self._state_lock:
                self._tgpio["funCtrl"] = new_fun
                self._tgpio["rail24v"] = on
            notes.append(f"24 V tool rail {'ON' if on else 'OFF'}")

        if body.get("pin") is not None:
            pin = _pin(body["pin"], "TGPIO pin")
            val = 1 if body.get("value") else 0
            word = (1 << (16 + pin)) | (val << pin)
            with self.sdk_lock:
                ret = self.arm.set_tgpio_digit_out(word)
                if not _ok_ret(ret):
                    raise ToolIoError(f"TGPIO refused setting DO{pin} = {val} (code {ret}).")
            with self._state_lock:
                cur_d = int(self._tgpio["digitOut"])
                cur_d = (cur_d | (1 << pin)) if val else (cur_d & ~(1 << pin))
                self._tgpio["digitOut"] = cur_d
                self._tgpio["outputs"] = _bit_list(cur_d, 4)
            notes.append(f"TGPIO DO{pin} = {val}")
        elif body.get("digit_out") is not None:
            mask = int(body.get("mask", 0xFFFF)) & 0xFFFF
            bits = int(body["digit_out"]) & 0xFFFF
            word = (mask << 16) | (bits & mask)
            with self.sdk_lock:
                ret = self.arm.set_tgpio_digit_out(word)
                if not _ok_ret(ret):
                    raise ToolIoError(f"TGPIO refused digital output write (code {ret}).")
            with self._state_lock:
                cur_d = (int(self._tgpio["digitOut"]) & ~mask) | (bits & mask)
                self._tgpio["digitOut"] = cur_d
                self._tgpio["outputs"] = _bit_list(cur_d, 4)
            notes.append(f"TGPIO outputs updated (0x{bits:04X})")

        if not notes:
            raise ToolIoValidationError("Specify rail_24v, pin/value, digit_out, or reset_error for TGPIO.")

        # On C++ AuxIoManager, 20 Hz GPIO cache updates within ~50 ms; preserve immediate written bits if cache lags.
        want_rail = bool(body["rail_24v"]) if ("rail_24v" in body and body["rail_24v"] is not None) else None
        snap = self.poll(force=True)
        if want_rail is not None and snap["tgpio"]["rail24v"] != want_rail:
            time.sleep(0.06)
            snap = self.poll(force=True)
        return "; ".join(notes) + ".", snap

    def wait_tgpio_input(self, pin: int, value: int, *, timeout_s: float = 5.0,
                         sleep_fn=time.sleep, check_abort=None):
        """Wait until TGPIO digital input `pin` (0..15) equals `value` (0|1) or raise ToolIoError."""
        pin = _pin(pin, "TGPIO input pin")
        want = 1 if value else 0
        timeout_s = _num(timeout_s, "timeout_s", 0.1, 300.0)
        deadline = time.monotonic() + timeout_s
        while True:
            if check_abort is not None:
                why = check_abort()
                if why:
                    raise ToolIoError(f"TGPIO input wait interrupted: {why}")
            snap = self.poll(force=True)
            tg = snap["tgpio"]
            if not tg["connected"]:
                raise ToolIoError("TGPIO is offline on /dev/ttyUT1.")
            got = (int(tg["digitIn"]) >> pin) & 1
            if got == want:
                return f"TGPIO DI{pin} matched {want}.", snap
            if time.monotonic() >= deadline:
                raise ToolIoError(f"Timed out after {timeout_s:g} s waiting for TGPIO DI{pin} = {want} (reads {got}).")
            sleep_fn(0.05)
