"""Stage 7 Payload Identification, Sealed Profile Verification, and Cartesian Impedance support.

Single source of truth for the Stage 7 C++ controller wire & RPC contract (`umbratek-server` `stage7-r6`):
  - Native JSON RPC ops: `stage4a_status`, `_stage7_payload_id_start`, `_stage7_payload_load_sealed`,
    `_stage7_impedance_enter`, `_stage7_impedance_set_target`, `_stage7_impedance_exit`.
  - Commission status fields (`stage4a_status.commission.stage7_*`).
  - Verified compliance presets (`peg_in_hole`, `pen_leaf_spring`, `chess_placement`).
  - Known end-effector quick-reference profiles (including the v5 Quick-Change Cobot Tool System).
  - Strict fail-closed parameter validators (raising `Stage7ValidationError` -> HTTP 400).
  - Live/VM native JSON-RPC client with graceful pre-Stage-7 degradation.
  - Faithful offline interactive Stage 7 physics/state engine (`Stage7SimEngine`) for `--sim` and `utra_sim --stage7`.

Standard library only. Zero physical robot contact when running offline.
"""
from __future__ import annotations

import copy
import hashlib
import http.client
import json
import math
import os
import re
import socket
import tempfile
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

MAX_PAYLOAD_MASS_KG = 5.0
MAX_COM_M = 0.5
SHA256_RE = re.compile(r"^[0-9a-fA-F]{64}$")
REASON_RE = re.compile(r"^[A-Za-z0-9_.: -]{1,128}$")

# Verified Stage 7 compliance presets (STAGE7-PAYLOAD-AND-IMPEDANCE-PLAN.md §3.2).
STAGE7_PRESETS = {
    "peg_in_hole": {
        "id": "peg_in_hole",
        "name": "Peg-in-Hole",
        "title": "Peg-in-Hole Insertion",
        "summary": "Soft XY alignment with stiff Z insertion and downward search force",
        "k_cart": [120.0, 120.0, 400.0, 4.0, 4.0, 18.0],
        "d_cart": [45.0, 45.0, 115.0, 1.5, 1.5, 4.0],
        "f_ff_task": [0.0, 0.0, -6.0, 0.0, 0.0, 0.0],
        "f_lin_max_n": 15.0,
        "m_rot_max_nm": 1.5,
        "power_max_w": 10.0,
        "tank_init_j": 0.50,
        "tank_max_j": 2.00,
        "tank_soft_j": 0.20,
        "tank_min_j": 0.05,
        "max_dev_lin_mm": 20.0,
        "max_dev_rot_deg": 12.0,
        "v_slip_max_mm_s": 35.0,
    },
    "pen_leaf_spring": {
        "id": "pen_leaf_spring",
        "name": "Leaf-Spring Pen",
        "title": "Leaf-Spring Pen Contact",
        "summary": "Stiff XY drawing tracking with compliant Z tip pressure",
        "k_cart": [900.0, 900.0, 250.0, 25.0, 25.0, 15.0],
        "d_cart": [180.0, 180.0, 65.0, 4.5, 4.5, 3.5],
        "f_ff_task": [0.0, 0.0, -0.5, 0.0, 0.0, 0.0],
        "f_lin_max_n": 4.5,
        "m_rot_max_nm": 0.6,
        "power_max_w": 5.0,
        "tank_init_j": 0.50,
        "tank_max_j": 2.00,
        "tank_soft_j": 0.20,
        "tank_min_j": 0.05,
        "max_dev_lin_mm": 15.0,
        "max_dev_rot_deg": 8.0,
        "v_slip_max_mm_s": 35.0,
    },
    "chess_placement": {
        "id": "chess_placement",
        "name": "Chess Placement",
        "title": "Chess Gentle Placement",
        "summary": "Gentle vertical touchdown with firm lateral piece placement",
        "k_cart": [700.0, 700.0, 200.0, 18.0, 18.0, 12.0],
        "d_cart": [150.0, 150.0, 50.0, 3.8, 3.8, 3.0],
        "f_ff_task": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        "f_lin_max_n": 6.0,
        "m_rot_max_nm": 0.8,
        "power_max_w": 5.0,
        "tank_init_j": 0.50,
        "tank_max_j": 2.00,
        "tank_soft_j": 0.20,
        "tank_min_j": 0.05,
        "max_dev_lin_mm": 15.0,
        "max_dev_rot_deg": 8.0,
        "v_slip_max_mm_s": 35.0,
    },
}

# Known end-effector quick-reference profiles (including the v5 Quick-Change Cobot Tool System).
STAGE7_TOOL_PROFILES = [
    {
        "id": "bare_flange",
        "name": "Bare Flange",
        "mass_kg": 0.000,
        "com_mm": [0.0, 0.0, 0.0],
        "tcp_mm": [0.0, 0.0, 0.0],
        "source": "bare-flange",
        "note": "Unloaded ISO-9409 flange (TCP Z = 0 mm)",
    },
    {
        "id": "v5_utility_hook",
        "name": "v5 QC Base + Utility Hook",
        "mass_kg": 0.205,
        "com_mm": [-0.04, -1.11, 24.0],
        "tcp_mm": [0.0, -10.2, 90.0],
        "source": "cad-scale-verified",
        "note": "v5 Quick-Change Base + Utility Hook (TCP [0, -10.2, +90.0] mm)",
    },
    {
        "id": "v5_eye_ring",
        "name": "v5 QC Base + Closed Eye-Ring",
        "mass_kg": 0.204,
        "com_mm": [-0.04, -1.11, 23.0],
        "tcp_mm": [0.0, 0.0, 82.0],
        "source": "cad-scale-verified",
        "note": "v5 Quick-Change Base + Closed Eye-Ring",
    },
    {
        "id": "v5_pen_holder",
        "name": "v5 QC Base + Coaxial Pen Holder",
        "mass_kg": 0.210,
        "com_mm": [0.0, -0.9, 25.0],
        "tcp_mm": [0.0, 0.0, 130.0],
        "source": "cad-scale-verified",
        "note": "v5 Quick-Change Base + Coaxial Pen Holder (Sharpie TCP Z = +130.0 mm)",
    },
    {
        "id": "v5_contact_probe",
        "name": "v5 QC Base + Contact Probe Peg",
        "mass_kg": 0.208,
        "com_mm": [0.0, -0.9, 24.0],
        "tcp_mm": [0.0, 0.0, 108.0],
        "source": "cad-scale-verified",
        "note": "v5 Quick-Change Base + Contact Probe Peg (dome TCP Z = +108.0 mm)",
    },
    {
        "id": "flxie2_gripper",
        "name": "FlxiE2 Gripper",
        "mass_kg": 0.950,
        "com_mm": [0.0, 0.0, 75.0],
        "tcp_mm": [0.0, 0.0, 155.0],
        "source": "cad-scale-verified",
        "note": "Umbratek FlxiE2 electric parallel gripper",
    },
]

TOOL_PROFILE_MAP = {p["id"]: p for p in STAGE7_TOOL_PROFILES}

COMMISSION_DEFAULTS = {
    "stage7_payload_id_admitted": False,
    "stage7_impedance_admitted": False,
    "stage7_payload_profile_verified": False,
    "stage7_payload_mass_kg": 0.0,
    "stage7_payload_com_m": [0.0, 0.0, 0.0],
    "stage7_payload_source": "",
    "stage7_impedance_active": False,
    "stage7_tank_energy_j": 0.0,
    "stage7_alpha_tank": 0.0,
    "stage7_dev_lin_m": 0.0,
    "stage7_dev_rot_rad": 0.0,
    "stage7_last_impedance_exit_reason": "",
    "stage7_impedance_entries": 0,
    "stage7_impedance_exits": 0,
}


class Stage7ValidationError(ValueError):
    """Strict input validation failure for Stage 7 endpoints (mapped to HTTP 400)."""


class Stage7RefusalError(RuntimeError):
    """Fail-closed operational refusal for Stage 7 actions (disarmed, unverified, not admitted, etc.)."""


def _finite_number(value, name, lo=None, hi=None, exclusive_lo=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise Stage7ValidationError(f"{name} must be a finite number (got {value!r}).")
    val = float(value)
    if lo is not None:
        if (exclusive_lo and val <= lo) or (not exclusive_lo and val < lo):
            op = ">" if exclusive_lo else ">="
            raise Stage7ValidationError(f"{name} must be {op} {lo:g} (got {val:g}).")
    if hi is not None and val > hi:
        raise Stage7ValidationError(f"{name} must be <= {hi:g} (got {val:g}).")
    return val


def _finite_int(value, name, lo=None, hi=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or (
            isinstance(value, float) and (not math.isfinite(value) or not value.is_integer())):
        raise Stage7ValidationError(f"{name} must be an integer (got {value!r}).")
    val = int(value)
    if lo is not None and val < lo:
        raise Stage7ValidationError(f"{name} must be >= {lo} (got {val}).")
    if hi is not None and val > hi:
        raise Stage7ValidationError(f"{name} must be <= {hi} (got {val}).")
    return val


def _bool_field(value, name):
    if not isinstance(value, bool):
        raise Stage7ValidationError(f"{name} must be true or false (got {value!r}).")
    return value


def _vec6(value, name, lin_range, rot_range):
    if not isinstance(value, list) or len(value) != 6:
        raise Stage7ValidationError(f"{name} must be a 6-element list.")
    lo_l, hi_l = lin_range
    lo_r, hi_r = rot_range
    out = []
    for i, item in enumerate(value):
        lo, hi = (lo_l, hi_l) if i < 3 else (lo_r, hi_r)
        out.append(_finite_number(item, f"{name}[{i}]", lo, hi))
    return out


def _vec3(value, name, lo, hi):
    if not isinstance(value, list) or len(value) != 3:
        raise Stage7ValidationError(f"{name} must be a 3-element list.")
    return [_finite_number(item, f"{name}[{i}]", lo, hi) for i, item in enumerate(value)]


def _safe_path(value, name="path"):
    if not isinstance(value, str) or not value.strip() or "\x00" in value or len(value) > 512:
        raise Stage7ValidationError(f"{name} must be a non-empty file path without null bytes.")
    return value.strip()


def validate_sha256(value, name="sha256"):
    if not isinstance(value, str) or not SHA256_RE.fullmatch(value.strip()):
        raise Stage7ValidationError(f"{name} must be a 64-character hexadecimal SHA-256 digest.")
    return value.strip().lower()


def validate_mass_kg(value, name="mass_kg"):
    return _finite_number(value, name, 0.0, MAX_PAYLOAD_MASS_KG)


def validate_payload_id_args(body, *, allow_sim_extras=False):
    """Validate `_stage7_payload_id_start` arguments fail-closed."""
    if not isinstance(body, dict):
        raise Stage7ValidationError("Request body must be a JSON object.")
    allowed = {
        "fast_6pose", "diagonal_2hold", "output_path", "apply",
        "settle_ms", "avg_ms", "speed_rad_s", "approach_deg", "sync", "holds",
    }
    sim_keys = {"sim_profile_id", "sim_duration_s"} if allow_sim_extras else set()
    unknown = sorted(set(body) - allowed - sim_keys)
    if unknown:
        raise Stage7ValidationError(f"Unsupported payload ID parameter(s): {', '.join(unknown)}.")
    out = {}
    for key in ("fast_6pose", "diagonal_2hold", "apply", "sync"):
        if key in body and body[key] is not None:
            out[key] = _bool_field(body[key], key)
    if "output_path" in body and body["output_path"] is not None:
        out["output_path"] = _safe_path(body["output_path"], "output_path")
    if "settle_ms" in body and body["settle_ms"] is not None:
        out["settle_ms"] = _finite_int(body["settle_ms"], "settle_ms", 50, 10000)
    if "avg_ms" in body and body["avg_ms"] is not None:
        out["avg_ms"] = _finite_int(body["avg_ms"], "avg_ms", 50, 10000)
    if "speed_rad_s" in body and body["speed_rad_s"] is not None:
        out["speed_rad_s"] = _finite_number(body["speed_rad_s"], "speed_rad_s", 0.02, 0.6)
    if "approach_deg" in body and body["approach_deg"] is not None:
        out["approach_deg"] = _finite_number(body["approach_deg"], "approach_deg", 0.0, 45.0)
    if "holds" in body and body["holds"] is not None:
        out["holds"] = _finite_int(body["holds"], "holds", 1, 8)
    if allow_sim_extras:
        if "sim_profile_id" in body and body["sim_profile_id"] is not None:
            pid = body["sim_profile_id"]
            if not isinstance(pid, str) or pid not in TOOL_PROFILE_MAP:
                raise Stage7ValidationError(f"Unknown tool profile: {pid!r}.")
            out["sim_profile_id"] = pid
        if "sim_duration_s" in body and body["sim_duration_s"] is not None:
            out["sim_duration_s"] = _finite_number(body["sim_duration_s"], "sim_duration_s", 0.0, 10.0)
    return out


def validate_payload_load_args(body, *, allow_profile_id=False):
    """Validate `_stage7_payload_load_sealed` arguments fail-closed."""
    if not isinstance(body, dict):
        raise Stage7ValidationError("Request body must be a JSON object.")
    allowed = {"path", "sha256", "mass_kg"} | ({"profile_id", "profileId"} if allow_profile_id else set())
    unknown = sorted(set(body) - allowed)
    if unknown:
        raise Stage7ValidationError(f"Unsupported payload load parameter(s): {', '.join(unknown)}.")
    if "mass_kg" in body and body["mass_kg"] is not None:
        validate_mass_kg(body["mass_kg"], "mass_kg")
    profile_id = body.get("profile_id", body.get("profileId"))
    if allow_profile_id and profile_id is not None and not body.get("path") and not body.get("sha256"):
        if not isinstance(profile_id, str) or profile_id not in TOOL_PROFILE_MAP:
            raise Stage7ValidationError(
                f"Unknown tool profile: {profile_id!r}. Valid profiles: {', '.join(TOOL_PROFILE_MAP)}."
            )
        return {"profile_id": profile_id}
    if "path" not in body or "sha256" not in body:
        raise Stage7ValidationError("Both 'path' and 'sha256' are required to load a sealed payload profile.")
    return {
        "path": _safe_path(body["path"], "path"),
        "sha256": validate_sha256(body["sha256"], "sha256"),
    }


def validate_impedance_enter_args(body):
    """Validate `_stage7_impedance_enter` arguments matching `cpp/src/api.cpp:882-900`."""
    if not isinstance(body, dict):
        raise Stage7ValidationError("Request body must be a JSON object.")
    allowed = {
        "preset", "task_frame_mm_rad", "k_cart", "d_cart", "f_ff_task",
        "f_lin_max_n", "m_rot_max_nm", "power_max_w",
        "tank_init_j", "tank_max_j", "tank_soft_j", "tank_min_j",
        "max_dev_lin_m", "max_dev_rot_rad", "v_slip_max_m_s",
        "max_dev_lin_mm", "max_dev_rot_deg", "v_slip_max_mm_s",
        "max_target_lin_speed_mm_s", "soft_joint_speed_rad_s", "hard_joint_speed_rad_s",
        "soft_tcp_speed_mm_s", "hard_tcp_speed_mm_s",
        "b_null", "k_null", "trip_on_tank_depletion", "strict_linear_gravity_bound",
    }
    unknown = sorted(set(body) - allowed)
    if unknown:
        raise Stage7ValidationError(f"Unsupported impedance parameter(s): {', '.join(unknown)}.")
    out = {}
    preset_id = body.get("preset")
    if preset_id is not None:
        if not isinstance(preset_id, str) or preset_id not in STAGE7_PRESETS:
            raise Stage7ValidationError(
                f"Invalid impedance preset: {preset_id!r}. Must be one of: {', '.join(STAGE7_PRESETS)}."
            )
        out["preset"] = preset_id
    base = STAGE7_PRESETS[out.get("preset", "peg_in_hole")]

    if "task_frame_mm_rad" in body and body["task_frame_mm_rad"] is not None:
        out["task_frame_mm_rad"] = _vec6(body["task_frame_mm_rad"], "task_frame_mm_rad", (-2000.0, 2000.0), (-2 * math.pi, 2 * math.pi))
    if "k_cart" in body and body["k_cart"] is not None:
        out["k_cart"] = _vec6(body["k_cart"], "k_cart", (0.0, 2000.0), (0.0, 80.0))
    if "d_cart" in body and body["d_cart"] is not None:
        out["d_cart"] = _vec6(body["d_cart"], "d_cart", (0.0, 400.0), (0.0, 20.0))
    if "f_lin_max_n" in body and body["f_lin_max_n"] is not None:
        out["f_lin_max_n"] = _finite_number(body["f_lin_max_n"], "f_lin_max_n", 0.0, 25.0, exclusive_lo=True)
    if "m_rot_max_nm" in body and body["m_rot_max_nm"] is not None:
        out["m_rot_max_nm"] = _finite_number(body["m_rot_max_nm"], "m_rot_max_nm", 0.0, 3.0, exclusive_lo=True)
    if "power_max_w" in body and body["power_max_w"] is not None:
        out["power_max_w"] = _finite_number(body["power_max_w"], "power_max_w", 0.0, 25.0, exclusive_lo=True)
    if "f_ff_task" in body and body["f_ff_task"] is not None:
        f_lim = out.get("f_lin_max_n", base["f_lin_max_n"])
        m_lim = out.get("m_rot_max_nm", base["m_rot_max_nm"])
        out["f_ff_task"] = _vec6(body["f_ff_task"], "f_ff_task", (-f_lim, f_lim), (-m_lim, m_lim))

    # Tank bounds validation (strict monotonicity: 0.01 <= T_min < T_soft <= T_max <= 5.0 and T_min <= T_init <= T_max).
    for key in ("tank_min_j", "tank_soft_j", "tank_max_j", "tank_init_j"):
        if key in body and body[key] is not None:
            out[key] = _finite_number(body[key], key, 0.01, 5.0)
    t_min = out.get("tank_min_j", base["tank_min_j"])
    t_soft = out.get("tank_soft_j", base["tank_soft_j"])
    t_max = out.get("tank_max_j", base["tank_max_j"])
    t_init = out.get("tank_init_j", base["tank_init_j"])
    if not (0.01 <= t_min < t_soft <= t_max <= 5.0):
        raise Stage7ValidationError(
            f"Invalid virtual energy tank thresholds: require 0.01 <= tank_min_j ({t_min:g}) "
            f"< tank_soft_j ({t_soft:g}) <= tank_max_j ({t_max:g}) <= 5.0."
        )
    if not (t_min <= t_init <= t_max):
        raise Stage7ValidationError(
            f"tank_init_j ({t_init:g}) must lie between tank_min_j ({t_min:g}) and tank_max_j ({t_max:g})."
        )

    if "max_dev_lin_m" in body and body["max_dev_lin_m"] is not None:
        out["max_dev_lin_m"] = _finite_number(body["max_dev_lin_m"], "max_dev_lin_m", 0.001, 0.1)
    if "max_dev_lin_mm" in body and body["max_dev_lin_mm"] is not None:
        out["max_dev_lin_mm"] = _finite_number(body["max_dev_lin_mm"], "max_dev_lin_mm", 1.0, 100.0)
    if "max_dev_rot_rad" in body and body["max_dev_rot_rad"] is not None:
        out["max_dev_rot_rad"] = _finite_number(body["max_dev_rot_rad"], "max_dev_rot_rad", 0.017, 0.786)
    if "max_dev_rot_deg" in body and body["max_dev_rot_deg"] is not None:
        out["max_dev_rot_deg"] = _finite_number(body["max_dev_rot_deg"], "max_dev_rot_deg", 1.0, 45.0)
    if "v_slip_max_m_s" in body and body["v_slip_max_m_s"] is not None:
        out["v_slip_max_m_s"] = _finite_number(body["v_slip_max_m_s"], "v_slip_max_m_s", 0.001, 0.15)
    if "v_slip_max_mm_s" in body and body["v_slip_max_mm_s"] is not None:
        out["v_slip_max_mm_s"] = _finite_number(body["v_slip_max_mm_s"], "v_slip_max_mm_s", 1.0, 150.0)
    if "max_target_lin_speed_mm_s" in body and body["max_target_lin_speed_mm_s"] is not None:
        out["max_target_lin_speed_mm_s"] = _finite_number(body["max_target_lin_speed_mm_s"], "max_target_lin_speed_mm_s", 1.0, 250.0)
    if "soft_joint_speed_rad_s" in body and body["soft_joint_speed_rad_s"] is not None:
        out["soft_joint_speed_rad_s"] = _finite_number(body["soft_joint_speed_rad_s"], "soft_joint_speed_rad_s", 0.05, 1.5)
    if "hard_joint_speed_rad_s" in body and body["hard_joint_speed_rad_s"] is not None:
        out["hard_joint_speed_rad_s"] = _finite_number(body["hard_joint_speed_rad_s"], "hard_joint_speed_rad_s", 0.05, 2.0)
    if "soft_joint_speed_rad_s" in out and "hard_joint_speed_rad_s" in out:
        if out["hard_joint_speed_rad_s"] < out["soft_joint_speed_rad_s"]:
            raise Stage7ValidationError("hard_joint_speed_rad_s must be >= soft_joint_speed_rad_s.")
    if "soft_tcp_speed_mm_s" in body and body["soft_tcp_speed_mm_s"] is not None:
        out["soft_tcp_speed_mm_s"] = _finite_number(body["soft_tcp_speed_mm_s"], "soft_tcp_speed_mm_s", 5.0, 250.0)
    if "hard_tcp_speed_mm_s" in body and body["hard_tcp_speed_mm_s"] is not None:
        out["hard_tcp_speed_mm_s"] = _finite_number(body["hard_tcp_speed_mm_s"], "hard_tcp_speed_mm_s", 5.0, 500.0)
    if "soft_tcp_speed_mm_s" in out and "hard_tcp_speed_mm_s" in out:
        if out["hard_tcp_speed_mm_s"] < out["soft_tcp_speed_mm_s"]:
            raise Stage7ValidationError("hard_tcp_speed_mm_s must be >= soft_tcp_speed_mm_s.")
    if "b_null" in body and body["b_null"] is not None:
        out["b_null"] = _finite_number(body["b_null"], "b_null", 0.0, 50.0)
    if "k_null" in body and body["k_null"] is not None:
        out["k_null"] = _finite_number(body["k_null"], "k_null", 0.0, 50.0)
    for key in ("trip_on_tank_depletion", "strict_linear_gravity_bound"):
        if key in body and body[key] is not None:
            out[key] = _bool_field(body[key], key)
    return out


def validate_impedance_target_args(body, *, f_lin_max_n=20.0, m_rot_max_nm=3.0):
    """Validate `_stage7_impedance_set_target` arguments fail-closed."""
    if not isinstance(body, dict):
        raise Stage7ValidationError("Request body must be a JSON object.")
    allowed = {"target_pose_mm_rad", "delta_task_mm_rad", "f_ff_task", "k_cart", "d_cart", "renew_deadman"}
    unknown = sorted(set(body) - allowed)
    if unknown:
        raise Stage7ValidationError(f"Unsupported impedance target parameter(s): {', '.join(unknown)}.")
    out = {}
    if "target_pose_mm_rad" in body and body["target_pose_mm_rad"] is not None:
        out["target_pose_mm_rad"] = _vec6(body["target_pose_mm_rad"], "target_pose_mm_rad", (-2000.0, 2000.0), (-2 * math.pi, 2 * math.pi))
    if "delta_task_mm_rad" in body and body["delta_task_mm_rad"] is not None:
        out["delta_task_mm_rad"] = _vec6(body["delta_task_mm_rad"], "delta_task_mm_rad", (-100.0, 100.0), (-0.5, 0.5))
    if "f_ff_task" in body and body["f_ff_task"] is not None:
        out["f_ff_task"] = _vec6(body["f_ff_task"], "f_ff_task", (-f_lin_max_n, f_lin_max_n), (-m_rot_max_nm, m_rot_max_nm))
    if "k_cart" in body and body["k_cart"] is not None:
        out["k_cart"] = _vec6(body["k_cart"], "k_cart", (0.0, 2000.0), (0.0, 80.0))
    if "d_cart" in body and body["d_cart"] is not None:
        out["d_cart"] = _vec6(body["d_cart"], "d_cart", (0.0, 400.0), (0.0, 20.0))
    if "renew_deadman" in body and body["renew_deadman"] is not None:
        out["renew_deadman"] = _bool_field(body["renew_deadman"], "renew_deadman")
    if not out:
        raise Stage7ValidationError("Specify at least one impedance target or tuning field to update.")
    return out


def validate_impedance_exit_args(body):
    """Validate `_stage7_impedance_exit` arguments fail-closed."""
    if not isinstance(body, dict):
        raise Stage7ValidationError("Request body must be a JSON object.")
    unknown = sorted(set(body) - {"reason"})
    if unknown:
        raise Stage7ValidationError(f"Unsupported impedance exit parameter(s): {', '.join(unknown)}.")
    reason = body.get("reason")
    if reason is None:
        return {"reason": "impedance_operator_exit"}
    if not isinstance(reason, str) or not REASON_RE.fullmatch(reason.strip()):
        raise Stage7ValidationError("reason must be a 1-128 character ASCII label.")
    return {"reason": reason.strip()}


def validate_sim_event_args(body):
    """Validate offline simulator event injection arguments fail-closed."""
    if not isinstance(body, dict):
        raise Stage7ValidationError("Request body must be a JSON object.")
    ev = body.get("event")
    valid = ("raw_payload", "contact", "drain_tank", "trip_slip", "trip_deviation", "trip_tank")
    if ev not in valid:
        raise Stage7ValidationError(f"Unsupported simulator event: {ev!r}. Must be one of: {', '.join(valid)}.")
    out = {"event": ev}
    if ev == "raw_payload":
        out["mass_kg"] = validate_mass_kg(body.get("mass_kg", 0.35), "mass_kg")
        com_mm = body.get("com_mm", [0.0, 0.0, 40.0])
        out["com_mm"] = _vec3(com_mm, "com_mm", -500.0, 500.0)
    elif ev == "contact":
        if "force_n" in body and body["force_n"] is not None:
            out["force_n"] = _vec3(body["force_n"], "force_n", -30.0, 30.0)
        if "dev_lin_mm" in body and body["dev_lin_mm"] is not None:
            out["dev_lin_mm"] = _finite_number(body["dev_lin_mm"], "dev_lin_mm", 0.0, 100.0)
        if "dev_rot_deg" in body and body["dev_rot_deg"] is not None:
            out["dev_rot_deg"] = _finite_number(body["dev_rot_deg"], "dev_rot_deg", 0.0, 45.0)
    elif ev == "drain_tank":
        out["energy_j"] = _finite_number(body.get("energy_j", 0.14), "energy_j", 0.0, 5.0)
    return out


def compute_alpha_tank(tank_energy_j, tank_min_j, tank_soft_j):
    """Ferraguti-Secchi smooth energy-tank passivity scaling factor in [0, 1]."""
    if tank_energy_j <= tank_min_j:
        return 0.0
    if tank_energy_j >= tank_soft_j:
        return 1.0
    span = max(1e-9, tank_soft_j - tank_min_j)
    u = (tank_energy_j - tank_min_j) / span
    return round(u * u * (3.0 - 2.0 * u), 4)


def write_sealed_profile(path, *, mass_kg, com_m, source, profile_id=None, name=None, tcp_mm=None, diagnostics=None):
    """Write a canonical `utra6-1000-payload-v1` sealed profile JSON and return `(path, sha256, doc)`."""
    validate_mass_kg(mass_kg, "mass_kg")
    com = _vec3(list(com_m), "com_m", -MAX_COM_M, MAX_COM_M)
    doc = {
        "schema": 1,
        "kind": "utra6-1000-payload-v1",
        "mass_kg": round(float(mass_kg), 6),
        "com_m": [round(float(v), 6) for v in com],
        "source": str(source),
    }
    if profile_id:
        doc["profile_id"] = str(profile_id)
    if name:
        doc["name"] = str(name)
    if tcp_mm is not None:
        doc["tcp_mm"] = [round(float(v), 3) for v in tcp_mm]
    if diagnostics is not None:
        doc["diagnostics"] = diagnostics
    raw = (json.dumps(doc, indent=2, sort_keys=True) + "\n").encode("utf-8")
    digest = hashlib.sha256(raw).hexdigest()
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tmp = path + ".part"
    with open(tmp, "wb") as f:
        f.write(raw)
    os.replace(tmp, path)
    return path, digest, doc


def load_and_verify_sealed_profile(path, expected_sha256):
    """Read a sealed `utra6-1000-payload-v1` JSON file and verify its SHA-256 and physical bounds."""
    sha = validate_sha256(expected_sha256)
    safe = _safe_path(path)
    try:
        with open(safe, "rb") as f:
            raw = f.read(65536)
    except OSError as e:
        raise Stage7RefusalError(f"Could not read sealed payload profile {safe!r}: {e.strerror or e}.") from e
    actual = hashlib.sha256(raw).hexdigest()
    if actual != sha:
        raise Stage7RefusalError(
            f"SHA-256 mismatch for {safe!r}: expected {sha[:12]}..., got {actual[:12]}... "
            "(profile rejected fail-closed)."
        )
    try:
        doc = json.loads(raw.decode("utf-8"))
    except (UnicodeDecodeError, ValueError) as e:
        raise Stage7RefusalError(f"Sealed payload profile {safe!r} is not valid JSON.") from e
    if not isinstance(doc, dict) or doc.get("kind") != "utra6-1000-payload-v1":
        raise Stage7RefusalError("Sealed payload profile must have kind 'utra6-1000-payload-v1'.")
    mass_kg = validate_mass_kg(doc.get("mass_kg"), "mass_kg")
    com_m = _vec3(doc.get("com_m"), "com_m", -MAX_COM_M, MAX_COM_M)
    source = str(doc.get("source") or "sealed-json")
    return {
        "mass_kg": mass_kg,
        "com_m": com_m,
        "source": source,
        "sha256": actual,
        "path": safe,
        "profile_id": doc.get("profile_id"),
        "name": doc.get("name") or os.path.basename(safe),
        "diagnostics": doc.get("diagnostics"),
    }


def extract_commission(payload):
    """Normalize authoritative `stage4a_status.commission` Stage 7 fields (graceful pre-Stage-7 defaults)."""
    out = copy.deepcopy(COMMISSION_DEFAULTS)
    if not isinstance(payload, dict):
        return out, False
    comm = payload.get("commission") if isinstance(payload.get("commission"), dict) else payload
    if not isinstance(comm, dict):
        return out, False
    saw_stage7 = any(k.startswith("stage7_") for k in comm)
    for k in ("stage7_payload_id_admitted", "stage7_impedance_admitted",
              "stage7_payload_profile_verified", "stage7_impedance_active"):
        if isinstance(comm.get(k), bool):
            out[k] = comm[k]
    for k in ("stage7_payload_mass_kg", "stage7_tank_energy_j", "stage7_alpha_tank",
              "stage7_dev_lin_m", "stage7_dev_rot_rad"):
        v = comm.get(k)
        if not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(v):
            out[k] = float(v)
    com = comm.get("stage7_payload_com_m")
    if isinstance(com, list) and len(com) == 3 and all(
            not isinstance(x, bool) and isinstance(x, (int, float)) and math.isfinite(x) for x in com):
        out["stage7_payload_com_m"] = [float(x) for x in com]
    for k in ("stage7_payload_source", "stage7_last_impedance_exit_reason"):
        if isinstance(comm.get(k), str):
            out[k] = comm[k]
    for k in ("stage7_impedance_entries", "stage7_impedance_exits"):
        v = comm.get(k)
        if not isinstance(v, bool) and isinstance(v, int):
            out[k] = v
    return out, saw_stage7


def validate_native_rpc_url(url, controller_ip=None, local_check=None):
    """Validate an optional Stage 7 native JSON-RPC URL (`http://` or `tcp://`).

    Allows loopback addresses (`127.0.0.0/8`, `::1`, `localhost`) or the explicit `controller_ip`.
    Rejects arbitrary third-party hosts fail-closed.
    """
    if not url:
        return None
    parts = urllib.parse.urlsplit(url)
    if parts.scheme not in ("http", "tcp") or not parts.hostname:
        raise ValueError("--native-rpc must be an http:// or tcp:// URL (e.g. http://127.0.0.1:30098/rpc).")
    if parts.scheme == "tcp" and not parts.port:
        raise ValueError("--native-rpc tcp:// URL must include a port.")
    host = parts.hostname
    is_local = local_check(host) if local_check else host in ("127.0.0.1", "::1", "localhost") or host.startswith("127.")
    if not is_local and (not controller_ip or host != controller_ip):
        raise ValueError("--native-rpc host must be loopback or match the controller IP.")
    return url


class NativeStage7Client:
    """Forwards Stage 7 JSON RPCs (`stage4a_status`, `_stage7_*`) to a live/VM C++ controller or mock."""

    def __init__(self, url, timeout=2.5):
        self.url = url
        self.parts = urllib.parse.urlsplit(url)
        self.timeout = timeout
        self.lock = threading.Lock()
        self.available = False
        self.last_error = ""
        self.last_status_at = 0.0
        self.last_commission = copy.deepcopy(COMMISSION_DEFAULTS)
        self.last_extra = {}

    def call(self, op, params=None, timeout=None):
        req_obj = {"op": op}
        if params:
            req_obj.update(params)
        raw = json.dumps(req_obj).encode("utf-8")
        t = self.timeout if timeout is None else timeout
        with self.lock:
            if self.parts.scheme == "http":
                return self._call_http(raw, t)
            return self._call_tcp(raw, t)

    def _call_http(self, raw, timeout):
        req = urllib.request.Request(
            self.url,
            data=raw,
            method="POST",
            headers={"Content-Type": "application/json", "Accept": "application/json"},
        )
        try:
            with urllib.request.urlopen(req, timeout=timeout) as resp:
                data = resp.read(262144)
        except urllib.error.HTTPError as e:
            body = e.read(65536).decode("utf-8", errors="replace")
            try:
                parsed = json.loads(body)
                if isinstance(parsed, dict):
                    return parsed
            except ValueError:
                pass
            raise Stage7RefusalError(f"Stage 7 RPC HTTP {e.code}: {body[:200]}") from e
        except (OSError, http.client.HTTPException) as e:
            raise Stage7RefusalError(f"Stage 7 RPC unreachable ({e}).") from e
        try:
            parsed = json.loads(data.decode("utf-8"))
        except (UnicodeDecodeError, ValueError) as e:
            raise Stage7RefusalError("Stage 7 RPC returned invalid JSON.") from e
        if not isinstance(parsed, dict):
            raise Stage7RefusalError("Stage 7 RPC returned a non-object payload.")
        return parsed

    def _call_tcp(self, raw, timeout):
        host, port = self.parts.hostname, self.parts.port
        try:
            with socket.create_connection((host, port), timeout=timeout) as sock:
                sock.settimeout(timeout)
                sock.sendall(raw + b"\n")
                chunks = []
                while True:
                    chunk = sock.recv(65536)
                    if not chunk:
                        break
                    chunks.append(chunk)
                    if b"\n" in chunk:
                        break
        except OSError as e:
            raise Stage7RefusalError(f"Stage 7 TCP RPC unreachable ({e}).") from e
        line = b"".join(chunks).split(b"\n", 1)[0]
        try:
            parsed = json.loads(line.decode("utf-8"))
        except (UnicodeDecodeError, ValueError) as e:
            raise Stage7RefusalError("Stage 7 TCP RPC returned invalid JSON.") from e
        if not isinstance(parsed, dict):
            raise Stage7RefusalError("Stage 7 TCP RPC returned a non-object payload.")
        return parsed

    def poll_status(self):
        """Poll `stage4a_status` gracefully; returns `(commission, extra, ok)` without raising."""
        try:
            reply = self.call("stage4a_status", timeout=0.4)
        except Stage7RefusalError as e:
            self.available = False
            self.last_error = str(e)
            return copy.deepcopy(COMMISSION_DEFAULTS), {}, False
        if reply.get("ok") is False:
            self.available = False
            self.last_error = str(reply.get("message") or reply.get("error") or "stage4a_status rejected")
            return copy.deepcopy(COMMISSION_DEFAULTS), {}, False
        comm, saw_s7 = extract_commission(reply)
        self.last_commission = comm
        self.last_extra = reply
        self.last_status_at = time.monotonic()
        self.available = saw_s7 and (comm["stage7_payload_id_admitted"] or comm["stage7_impedance_admitted"])
        self.last_error = ""
        return comm, reply, True


class Stage7SimEngine:
    """Faithful offline Stage 7 physics & state machine for `--sim` and `utra_sim --stage7`."""

    def __init__(self, payload_dir=None, *, initial_profile="bare_flange", on_payload_applied=None):
        self._owns_tmp = payload_dir is None
        self.payload_dir = payload_dir or tempfile.mkdtemp(prefix="stage7-payloads-")
        os.makedirs(self.payload_dir, exist_ok=True)
        self._on_payload_applied = on_payload_applied
        self.lock = threading.RLock()
        self.last_tick = time.monotonic()

        # Admission & payload state
        self.payload_id_admitted = True
        self.impedance_admitted = True
        self.payload_verified = False
        self.payload_mass_kg = 0.0
        self.payload_com_m = [0.0, 0.0, 0.0]
        self.payload_source = ""
        self.payload_sha256 = ""
        self.payload_path = ""
        self.payload_profile_id = None
        self.payload_profile_name = "Bare Flange"
        self.mounted_sim_profile_id = initial_profile if initial_profile in TOOL_PROFILE_MAP else "bare_flange"

        # Auto-ID sweep state
        self.sweep_running = False
        self.sweep_cancel = False
        self.sweep_mode = None
        self.sweep_pose_index = 0
        self.sweep_pose_total = 0
        self.sweep_progress_pct = 0.0
        self.sweep_eta_s = 0.0
        self.sweep_last_result = None

        # Cartesian impedance + Ferraguti-Secchi virtual energy tank state
        p0 = STAGE7_PRESETS["peg_in_hole"]
        self.impedance_active = False
        self.preset = "peg_in_hole"
        self.k_cart = list(p0["k_cart"])
        self.d_cart = list(p0["d_cart"])
        self.f_ff_task = list(p0["f_ff_task"])
        self.f_lin_max_n = p0["f_lin_max_n"]
        self.m_rot_max_nm = p0["m_rot_max_nm"]
        self.power_max_w = p0["power_max_w"]
        self.tank_init_j = p0["tank_init_j"]
        self.tank_max_j = p0["tank_max_j"]
        self.tank_soft_j = p0["tank_soft_j"]
        self.tank_min_j = p0["tank_min_j"]
        self.tank_energy_j = p0["tank_init_j"]
        self.alpha_tank = compute_alpha_tank(self.tank_energy_j, self.tank_min_j, self.tank_soft_j)
        self.max_dev_lin_m = p0["max_dev_lin_mm"] / 1000.0
        self.max_dev_rot_rad = math.radians(p0["max_dev_rot_deg"])
        self.v_slip_max_m_s = p0["v_slip_max_mm_s"] / 1000.0
        self.trip_on_tank_depletion = True
        self.dev_lin_m = 0.0
        self.dev_rot_rad = 0.0
        self.contact_force_n = [0.0, 0.0, 0.0]
        self.target_pose_mm_rad = None
        self.deadman_renewals = 0
        self._sim_ext_force_n = [0.0, 0.0, 0.0]
        self._sim_dev_lin_override_m = None
        self._sim_dev_rot_override_rad = None
        self._active_since = 0.0
        self.entries = 0
        self.exits = 0
        self.last_exit_reason = ""

        # Materialize canonical sealed JSON files for all known reference profiles and load the initial one.
        self.sealed_catalog = {}
        for prof in STAGE7_TOOL_PROFILES:
            fpath = os.path.join(self.payload_dir, f"{prof['id']}.json")
            _, digest, _ = write_sealed_profile(
                fpath,
                mass_kg=prof["mass_kg"],
                com_m=[v / 1000.0 for v in prof["com_mm"]],
                source=prof["source"],
                profile_id=prof["id"],
                name=prof["name"],
                tcp_mm=prof["tcp_mm"],
            )
            self.sealed_catalog[prof["id"]] = {"path": fpath, "sha256": digest}
        self._apply_verified_profile(self.mounted_sim_profile_id)

    def _apply_verified_profile(self, profile_id):
        info = self.sealed_catalog[profile_id]
        loaded = load_and_verify_sealed_profile(info["path"], info["sha256"])
        self._commit_verified(loaded)

    def _commit_verified(self, loaded):
        self.payload_verified = True
        self.payload_mass_kg = loaded["mass_kg"]
        self.payload_com_m = list(loaded["com_m"])
        self.payload_source = loaded["source"]
        self.payload_sha256 = loaded["sha256"]
        self.payload_path = loaded["path"]
        self.payload_profile_id = loaded.get("profile_id")
        self.payload_profile_name = loaded.get("name") or loaded["source"]
        if loaded.get("profile_id") in TOOL_PROFILE_MAP:
            self.mounted_sim_profile_id = loaded["profile_id"]

    def on_raw_load_param(self, mass_kg, com_mm):
        """Raw `LOAD_PARAM (0x45)` invalidates the sealed profile and locks out torque/impedance fail-closed."""
        with self.lock:
            self.payload_verified = False
            self.payload_mass_kg = round(max(0.0, float(mass_kg)), 6)
            self.payload_com_m = [round(float(v) / 1000.0, 6) for v in com_mm[:3]]
            self.payload_source = "unverified-0x45"
            self.payload_sha256 = ""
            self.payload_path = ""
            self.payload_profile_id = None
            self.payload_profile_name = "Unverified raw 0x45 payload"
            if self.impedance_active:
                self._exit_locked("impedance_payload_unverified")

    def on_stop(self, reason="impedance_operator_stop"):
        """Instant Stop (`0x25 = 4`) cancels sweeps and cleanly exits impedance to armed-hold."""
        with self.lock:
            if self.sweep_running:
                self.sweep_cancel = True
                self.sweep_running = False
                self.sweep_eta_s = 0.0
            if self.impedance_active:
                self._exit_locked(reason)
                return True
            return False

    def _exit_locked(self, reason):
        self.impedance_active = False
        self.exits += 1
        self.last_exit_reason = reason
        self.dev_lin_m = 0.0
        self.dev_rot_rad = 0.0
        self.contact_force_n = [0.0, 0.0, 0.0]
        self._sim_ext_force_n = [0.0, 0.0, 0.0]
        self._sim_dev_lin_override_m = None
        self._sim_dev_rot_override_rad = None

    def tick(self, now=None):
        """Advance simulated Ferraguti-Secchi virtual energy tank and deviation meters."""
        with self.lock:
            t_now = time.monotonic() if now is None else now
            dt = max(0.0, min(0.5, t_now - self.last_tick))
            self.last_tick = t_now
            if not self.impedance_active:
                self.alpha_tank = compute_alpha_tank(self.tank_energy_j, self.tank_min_j, self.tank_soft_j)
                return
            elapsed = max(0.0, t_now - self._active_since)
            # Gentle realistic contact-equilibrium ripple when active without external override.
            ripple = math.sin(elapsed * 2.4)
            fz_ff = self.f_ff_task[2]
            if self._sim_dev_lin_override_m is not None:
                dev_lin = self._sim_dev_lin_override_m
            else:
                fx = self._sim_ext_force_n[0] + self.f_ff_task[0] * self.alpha_tank
                fy = self._sim_ext_force_n[1] + self.f_ff_task[1] * self.alpha_tank
                fz = self._sim_ext_force_n[2] + fz_ff * self.alpha_tank
                kx, ky, kz = (max(10.0, self.k_cart[i]) for i in range(3))
                base_dev = math.sqrt((fx / kx) ** 2 + (fy / ky) ** 2 + (fz / kz) ** 2)
                # Keep quiescent preset hold cleanly within nominal compliance envelope.
                dev_lin = max(0.0, min(self.max_dev_lin_m * 0.85, base_dev * 0.25 + 0.0004 * abs(ripple)))
            if self._sim_dev_rot_override_rad is not None:
                dev_rot = self._sim_dev_rot_override_rad
            else:
                dev_rot = max(0.0, min(self.max_dev_rot_rad * 0.85, 0.008 + 0.003 * abs(math.cos(elapsed * 1.9))))

            self.dev_lin_m = round(dev_lin, 6)
            self.dev_rot_rad = round(dev_rot, 6)
            self.contact_force_n = [
                round(self._sim_ext_force_n[0] + self.f_ff_task[0] * self.alpha_tank, 2),
                round(self._sim_ext_force_n[1] + self.f_ff_task[1] * self.alpha_tank, 2),
                round(self._sim_ext_force_n[2] + fz_ff * self.alpha_tank * (0.96 + 0.04 * ripple), 2),
            ]
            # Mild energy drain when active feedforward force performs work against simulated contact.
            active_w = min(self.power_max_w, abs(fz_ff) * 0.0015 * self.alpha_tank)
            dissipated_w = 0.002 * (self.dev_lin_m / max(1e-4, self.max_dev_lin_m))
            self.tank_energy_j = max(0.0, min(self.tank_max_j, self.tank_energy_j + (dissipated_w - active_w) * dt))
            self.alpha_tank = compute_alpha_tank(self.tank_energy_j, self.tank_min_j, self.tank_soft_j)

            if self.trip_on_tank_depletion and self.tank_energy_j <= self.tank_min_j:
                self._exit_locked("impedance_tank_depleted")
            elif self.dev_lin_m > self.max_dev_lin_m or self.dev_rot_rad > self.max_dev_rot_rad:
                self._exit_locked("impedance_path_deviation")

    def commission(self):
        self.tick()
        with self.lock:
            return {
                "stage7_payload_id_admitted": self.payload_id_admitted,
                "stage7_impedance_admitted": self.impedance_admitted,
                "stage7_payload_profile_verified": self.payload_verified,
                "stage7_payload_mass_kg": round(self.payload_mass_kg, 4),
                "stage7_payload_com_m": [round(v, 5) for v in self.payload_com_m],
                "stage7_payload_source": self.payload_source,
                "stage7_impedance_active": self.impedance_active,
                "stage7_tank_energy_j": round(self.tank_energy_j, 4),
                "stage7_alpha_tank": round(self.alpha_tank, 4),
                "stage7_dev_lin_m": round(self.dev_lin_m, 6),
                "stage7_dev_rot_rad": round(self.dev_rot_rad, 6),
                "stage7_last_impedance_exit_reason": self.last_exit_reason,
                "stage7_impedance_entries": self.entries,
                "stage7_impedance_exits": self.exits,
            }

    def snapshot(self, *, include_catalog=False):
        comm = self.commission()
        with self.lock:
            locked = (self.payload_id_admitted or self.impedance_admitted) and not self.payload_verified
            lock_reason = (
                "Payload profile is unverified (raw 0x45 write). Run Auto Payload ID or load a sealed SHA-256 profile "
                "to unlock Torque Mode (0x20=3) and Cartesian Impedance."
                if locked else ""
            )
            out = {
                "backend": "sim",
                "commission": comm,
                "payload": {
                    "verified": self.payload_verified,
                    "massKg": round(self.payload_mass_kg, 4),
                    "comMm": [round(v * 1000.0, 2) for v in self.payload_com_m],
                    "source": self.payload_source,
                    "sha256": self.payload_sha256,
                    "path": self.payload_path,
                    "profileId": self.payload_profile_id,
                    "profileName": self.payload_profile_name,
                    "torqueModeLocked": locked,
                    "lockReason": lock_reason,
                    "idSweep": {
                        "running": self.sweep_running,
                        "mode": self.sweep_mode,
                        "poseIndex": self.sweep_pose_index,
                        "poseTotal": self.sweep_pose_total,
                        "progressPct": round(self.sweep_progress_pct, 1),
                        "etaS": round(self.sweep_eta_s, 1),
                        "lastResult": copy.deepcopy(self.sweep_last_result),
                    },
                },
                "impedance": {
                    "admitted": self.impedance_admitted,
                    "active": self.impedance_active,
                    "preset": self.preset,
                    "kCart": [round(v, 2) for v in self.k_cart],
                    "dCart": [round(v, 2) for v in self.d_cart],
                    "fFfTask": [round(v, 2) for v in self.f_ff_task],
                    "fLinMaxN": round(self.f_lin_max_n, 2),
                    "mRotMaxNm": round(self.m_rot_max_nm, 2),
                    "powerMaxW": round(self.power_max_w, 2),
                    "tankEnergyJ": round(self.tank_energy_j, 4),
                    "tankInitJ": round(self.tank_init_j, 3),
                    "tankMaxJ": round(self.tank_max_j, 3),
                    "tankSoftJ": round(self.tank_soft_j, 3),
                    "tankMinJ": round(self.tank_min_j, 3),
                    "alphaTank": round(self.alpha_tank, 4),
                    "devLinMm": round(self.dev_lin_m * 1000.0, 2),
                    "devRotDeg": round(math.degrees(self.dev_rot_rad), 2),
                    "maxDevLinMm": round(self.max_dev_lin_m * 1000.0, 2),
                    "maxDevRotDeg": round(math.degrees(self.max_dev_rot_rad), 2),
                    "vSlipMaxMmS": round(self.v_slip_max_m_s * 1000.0, 1),
                    "contactForceN": list(self.contact_force_n),
                    "entries": self.entries,
                    "exits": self.exits,
                    "lastExitReason": self.last_exit_reason,
                },
                "capabilityNote": "Offline Stage 7 physics simulator active (zero physical robot contact).",
            }
            if include_catalog:
                out["presets"] = copy.deepcopy(STAGE7_PRESETS)
                out["toolProfiles"] = [
                    dict(p, path=self.sealed_catalog[p["id"]]["path"], sha256=self.sealed_catalog[p["id"]]["sha256"])
                    for p in STAGE7_TOOL_PROFILES
                ]
            return out

    def _finish_sweep(self, *, fast_6pose, holds, apply_profile, output_path, target_profile_id):
        with self.lock:
            if self.sweep_cancel:
                self.sweep_running = False
                return None
            if target_profile_id and target_profile_id in TOOL_PROFILE_MAP:
                prof = TOOL_PROFILE_MAP[target_profile_id]
                m_hat = prof["mass_kg"]
                com_mm = list(prof["com_mm"])
                name = prof["name"]
                tcp_mm = list(prof["tcp_mm"])
                pid = prof["id"]
            elif self.payload_mass_kg > 0.0:
                m_hat = round(self.payload_mass_kg, 4)
                com_mm = [round(v * 1000.0, 2) for v in self.payload_com_m]
                name = self.payload_profile_name if self.payload_verified else f"Auto-ID ({m_hat:.3f} kg)"
                tcp_mm = [0.0, 0.0, 90.0]
                pid = self.payload_profile_id
            else:
                prof = TOOL_PROFILE_MAP[self.mounted_sim_profile_id]
                m_hat = prof["mass_kg"]
                com_mm = list(prof["com_mm"])
                name = prof["name"]
                tcp_mm = list(prof["tcp_mm"])
                pid = prof["id"]

            poses = 6 if fast_6pose else 8
            sigma_m = 0.0062 if fast_6pose else 0.0038
            cond_scaled = 5.42 if fast_6pose else 3.84
            weighted_rms = 0.131 if fast_6pose else 0.108
            source = "auto-id-6pose" if fast_6pose else "auto-id-8pose"
            com_m = [round(v / 1000.0, 6) for v in com_mm]
            diag = {
                "m_hat_kg": round(m_hat, 4),
                "sigma_m_kg": sigma_m,
                "cond_scaled": cond_scaled,
                "weighted_rms_nm": weighted_rms,
                "poses": poses,
                "holds": holds,
            }
            out_path = output_path or os.path.join(self.payload_dir, f"sealed-{source}.json")
            saved_path, digest, _ = write_sealed_profile(
                out_path,
                mass_kg=m_hat,
                com_m=com_m,
                source=source,
                profile_id=pid,
                name=name,
                tcp_mm=tcp_mm,
                diagnostics=diag,
            )
            result = {
                "mHatKg": round(m_hat, 4),
                "sigmaMKg": sigma_m,
                "comMm": [round(v, 2) for v in com_mm],
                "condScaled": cond_scaled,
                "weightedRmsNm": weighted_rms,
                "poses": poses,
                "holds": holds,
                "sha256": digest,
                "path": saved_path,
                "source": source,
            }
            self.sweep_last_result = result
            self.sweep_pose_index = poses
            self.sweep_pose_total = poses
            self.sweep_progress_pct = 100.0
            self.sweep_eta_s = 0.0
            self.sweep_running = False
            if apply_profile:
                loaded = load_and_verify_sealed_profile(saved_path, digest)
                self._commit_verified(loaded)
                if self._on_payload_applied:
                    try:
                        self._on_payload_applied(self.payload_mass_kg, [v * 1000.0 for v in self.payload_com_m])
                    except Exception:
                        pass
            return result

    def handle_rpc(self, op, params=None, *, arm_enabled=True, arm_err=0, arm_moving=False, arm_freedrive=False):
        """Execute one authoritative Stage 7 native JSON RPC op in simulation."""
        params = dict(params or {})
        if op == "stage4a_status":
            snap = self.snapshot(include_catalog=False)
            return {"ok": True, "commission": snap["commission"], "stage7": snap}

        if op == "_stage7_payload_id_start":
            args = validate_payload_id_args(params, allow_sim_extras=True)
            with self.lock:
                if not self.payload_id_admitted:
                    raise Stage7RefusalError("Stage 7 Payload ID is not admitted on this controller.")
                if arm_err:
                    raise Stage7RefusalError("Clear the controller fault (hold Enable) before starting Payload ID.")
                if not arm_enabled:
                    raise Stage7RefusalError("The motors are off. Hold Enable before starting Payload ID.")
                if arm_freedrive:
                    raise Stage7RefusalError("Leave freedrive before starting Payload ID.")
                if self.impedance_active:
                    raise Stage7RefusalError("Exit Cartesian impedance before starting Payload ID.")
                if arm_moving:
                    raise Stage7RefusalError("Wait for the arm to stop before starting Payload ID.")
                if self.sweep_running:
                    raise Stage7RefusalError("A Payload ID sweep is already running.")

                fast_6pose = bool(args.get("fast_6pose", False))
                diag_2hold = bool(args.get("diagonal_2hold", fast_6pose))
                holds = args.get("holds", 2 if (fast_6pose or diag_2hold) else 4)
                poses = 6 if fast_6pose else 8
                apply_profile = args.get("apply", True)
                sync = args.get("sync", False)
                output_path = args.get("output_path")
                target_pid = args.get("sim_profile_id")
                duration_s = args.get("sim_duration_s", 0.9 if fast_6pose else 1.4)

                self.sweep_running = True
                self.sweep_cancel = False
                self.sweep_mode = "6pose_2hold" if fast_6pose else "8pose_4hold"
                self.sweep_pose_index = 0
                self.sweep_pose_total = poses
                self.sweep_progress_pct = 0.0
                self.sweep_eta_s = duration_s

            if sync or duration_s <= 0.0:
                res = self._finish_sweep(
                    fast_6pose=fast_6pose,
                    holds=holds,
                    apply_profile=apply_profile,
                    output_path=output_path,
                    target_profile_id=target_pid,
                )
                return {
                    "ok": True,
                    "completed": True,
                    "result": res,
                    "commission": self.commission(),
                    "message": (
                        f"Payload ID ({poses}-pose, {holds}-hold) verified: "
                        f"m={res['mHatKg']:.3f} ± {res['sigmaMKg']:.4f} kg, "
                        f"CoM=[{res['comMm'][0]:+.1f}, {res['comMm'][1]:+.1f}, {res['comMm'][2]:+.1f}] mm "
                        f"(cond {res['condScaled']:.2f}, wRMS {res['weightedRmsNm']:.3f} Nm)."
                    ),
                }

            def _run_async():
                step_s = duration_s / poses
                for idx in range(1, poses + 1):
                    time.sleep(step_s)
                    with self.lock:
                        if self.sweep_cancel:
                            self.sweep_running = False
                            return
                        self.sweep_pose_index = idx
                        self.sweep_progress_pct = (idx / poses) * 100.0
                        self.sweep_eta_s = max(0.0, (poses - idx) * step_s)
                self._finish_sweep(
                    fast_6pose=fast_6pose,
                    holds=holds,
                    apply_profile=apply_profile,
                    output_path=output_path,
                    target_profile_id=target_pid,
                )

            threading.Thread(target=_run_async, daemon=True).start()
            return {
                "ok": True,
                "completed": False,
                "commission": self.commission(),
                "message": f"Payload ID sweep started ({poses}-pose, {holds}-hold). Keep workspace clear.",
            }

        if op == "_stage7_payload_load_sealed":
            args = validate_payload_load_args(params, allow_profile_id=True)
            with self.lock:
                if self.sweep_running:
                    raise Stage7RefusalError("Wait for the Payload ID sweep to finish before loading a profile.")
                if self.impedance_active:
                    raise Stage7RefusalError("Exit Cartesian impedance before changing the sealed payload profile.")
                if "profile_id" in args:
                    pid = args["profile_id"]
                    info = self.sealed_catalog[pid]
                    loaded = load_and_verify_sealed_profile(info["path"], info["sha256"])
                else:
                    loaded = load_and_verify_sealed_profile(args["path"], args["sha256"])
                self._commit_verified(loaded)
                if self._on_payload_applied:
                    try:
                        self._on_payload_applied(self.payload_mass_kg, [v * 1000.0 for v in self.payload_com_m])
                    except Exception:
                        pass
            com_mm = [round(v * 1000.0, 2) for v in loaded["com_m"]]
            return {
                "ok": True,
                "commission": self.commission(),
                "sha256": loaded["sha256"],
                "path": loaded["path"],
                "message": (
                    f"Sealed payload verified ({loaded['name']}): {loaded['mass_kg']:.3f} kg, "
                    f"CoM [{com_mm[0]:+.2f}, {com_mm[1]:+.2f}, {com_mm[2]:+.1f}] mm "
                    f"(sha256:{loaded['sha256'][:8]})."
                ),
            }

        if op == "_stage7_impedance_enter":
            args = validate_impedance_enter_args(params)
            with self.lock:
                if not self.impedance_admitted:
                    raise Stage7RefusalError("Stage 7 Cartesian impedance is not admitted on this controller.")
                if arm_err:
                    raise Stage7RefusalError("Clear the controller fault (hold Enable) before entering impedance.")
                if not arm_enabled:
                    raise Stage7RefusalError("The motors are off. Hold Enable before entering Cartesian impedance.")
                if arm_freedrive:
                    raise Stage7RefusalError("Leave freedrive before entering Cartesian impedance.")
                if arm_moving:
                    raise Stage7RefusalError("Wait for the arm to stop before entering Cartesian impedance.")
                if self.sweep_running:
                    raise Stage7RefusalError("Wait for the Payload ID sweep to finish before entering impedance.")
                if not self.payload_verified:
                    raise Stage7RefusalError(
                        "Cartesian impedance is locked: payload profile is unverified. "
                        "Run Auto Payload ID or load a sealed SHA-256 profile first."
                    )
                if self.impedance_active:
                    raise Stage7RefusalError("Cartesian impedance is already active. Use target update or Exit first.")

                preset_id = args.get("preset", self.preset)
                p = STAGE7_PRESETS[preset_id]
                self.preset = preset_id
                self.k_cart = list(args.get("k_cart", p["k_cart"]))
                self.d_cart = list(args.get("d_cart", p["d_cart"]))
                self.f_ff_task = list(args.get("f_ff_task", p["f_ff_task"]))
                self.f_lin_max_n = args.get("f_lin_max_n", p["f_lin_max_n"])
                self.m_rot_max_nm = args.get("m_rot_max_nm", p["m_rot_max_nm"])
                self.power_max_w = args.get("power_max_w", p["power_max_w"])
                self.tank_min_j = args.get("tank_min_j", p["tank_min_j"])
                self.tank_soft_j = args.get("tank_soft_j", p["tank_soft_j"])
                self.tank_max_j = args.get("tank_max_j", p["tank_max_j"])
                self.tank_init_j = args.get("tank_init_j", p["tank_init_j"])
                self.tank_energy_j = self.tank_init_j
                self.alpha_tank = compute_alpha_tank(self.tank_energy_j, self.tank_min_j, self.tank_soft_j)
                if "max_dev_lin_m" in args:
                    self.max_dev_lin_m = args["max_dev_lin_m"]
                elif "max_dev_lin_mm" in args:
                    self.max_dev_lin_m = args["max_dev_lin_mm"] / 1000.0
                else:
                    self.max_dev_lin_m = p["max_dev_lin_mm"] / 1000.0
                if "max_dev_rot_rad" in args:
                    self.max_dev_rot_rad = args["max_dev_rot_rad"]
                elif "max_dev_rot_deg" in args:
                    self.max_dev_rot_rad = math.radians(args["max_dev_rot_deg"])
                else:
                    self.max_dev_rot_rad = math.radians(p["max_dev_rot_deg"])
                if "v_slip_max_m_s" in args:
                    self.v_slip_max_m_s = args["v_slip_max_m_s"]
                elif "v_slip_max_mm_s" in args:
                    self.v_slip_max_m_s = args["v_slip_max_mm_s"] / 1000.0
                else:
                    self.v_slip_max_m_s = p["v_slip_max_mm_s"] / 1000.0
                self.trip_on_tank_depletion = args.get("trip_on_tank_depletion", True)
                self.dev_lin_m = 0.0
                self.dev_rot_rad = 0.0
                self.target_pose_mm_rad = None
                self.deadman_renewals = 0
                self._sim_ext_force_n = [0.0, 0.0, 0.0]
                self._sim_dev_lin_override_m = None
                self._sim_dev_rot_override_rad = None
                self.impedance_active = True
                self._active_since = time.monotonic()
                self.last_tick = self._active_since
                self.entries += 1
            return {
                "ok": True,
                "commission": self.commission(),
                "message": (
                    f"Cartesian impedance active ({STAGE7_PRESETS[self.preset]['title']}): "
                    f"Kz={self.k_cart[2]:g} N/m, F_ff Z={self.f_ff_task[2]:+.1f} N, "
                    f"Tank={self.tank_energy_j:.2f} J."
                ),
            }

        if op == "_stage7_impedance_set_target":
            with self.lock:
                f_lim = self.f_lin_max_n
                m_lim = self.m_rot_max_nm
            args = validate_impedance_target_args(params, f_lin_max_n=f_lim, m_rot_max_nm=m_lim)
            with self.lock:
                if not self.impedance_active:
                    raise Stage7RefusalError("Cartesian impedance is not active. Enter impedance first.")
                if "f_ff_task" in args:
                    self.f_ff_task = list(args["f_ff_task"])
                if "k_cart" in args:
                    self.k_cart = list(args["k_cart"])
                if "d_cart" in args:
                    self.d_cart = list(args["d_cart"])
                if "target_pose_mm_rad" in args:
                    self.target_pose_mm_rad = list(args["target_pose_mm_rad"])
                if args.get("renew_deadman"):
                    self.deadman_renewals += 1
                if "delta_task_mm_rad" in args:
                    dx, dy, dz, drx, dry, drz = args["delta_task_mm_rad"]
                    d_lin = math.sqrt(dx * dx + dy * dy + dz * dz) / 1000.0
                    d_rot = math.sqrt(drx * drx + dry * dry + drz * drz)
                    self._sim_dev_lin_override_m = d_lin
                    self._sim_dev_rot_override_rad = d_rot
            return {
                "ok": True,
                "commission": self.commission(),
                "message": (
                    f"Impedance target updated: Kz={self.k_cart[2]:g} N/m, "
                    f"F_ff Z={self.f_ff_task[2]:+.1f} N."
                ),
            }

        if op == "_stage7_impedance_exit":
            args = validate_impedance_exit_args(params)
            with self.lock:
                if not self.impedance_active:
                    return {
                        "ok": True,
                        "commission": self.commission(),
                        "message": "Cartesian impedance is already inactive (Position Hold).",
                    }
                self._exit_locked(args["reason"])
            return {
                "ok": True,
                "commission": self.commission(),
                "message": f"Cartesian impedance exited cleanly to Position Hold ({args['reason']}).",
            }

        raise Stage7RefusalError(f"Unknown Stage 7 RPC operation: {op!r}.")

    def inject_event(self, body):
        """Simulator-only disturbance/guard injector for offline demos and E2E tests."""
        args = validate_sim_event_args(body)
        ev = args["event"]
        with self.lock:
            if ev == "raw_payload":
                self.on_raw_load_param(args["mass_kg"], args["com_mm"])
                return {
                    "ok": True,
                    "commission": self.commission(),
                    "message": (
                        f"Simulated raw LOAD_PARAM (0x45) write ({args['mass_kg']:.3f} kg): "
                        "payload profile marked UNVERIFIED (0x20=3 and impedance locked)."
                    ),
                }
            if not self.impedance_active:
                raise Stage7RefusalError("Cartesian impedance is not active; enter impedance before injecting a contact/guard event.")
            if ev == "contact":
                if "force_n" in args:
                    self._sim_ext_force_n = list(args["force_n"])
                if "dev_lin_mm" in args:
                    self._sim_dev_lin_override_m = args["dev_lin_mm"] / 1000.0
                if "dev_rot_deg" in args:
                    self._sim_dev_rot_override_rad = math.radians(args["dev_rot_deg"])
                self.tick()
                return {"ok": True, "commission": self.commission(), "message": "Simulated contact load updated."}
            if ev == "drain_tank":
                self.tank_energy_j = min(self.tank_max_j, max(0.0, args["energy_j"]))
                self.alpha_tank = compute_alpha_tank(self.tank_energy_j, self.tank_min_j, self.tank_soft_j)
                if self.trip_on_tank_depletion and self.tank_energy_j <= self.tank_min_j:
                    self._exit_locked("impedance_tank_depleted")
                    return {
                        "ok": True,
                        "commission": self.commission(),
                        "message": "Virtual energy tank hit T_min: exited cleanly to Position Hold (impedance_tank_depleted).",
                    }
                return {
                    "ok": True,
                    "commission": self.commission(),
                    "message": f"Virtual energy tank at {self.tank_energy_j:.2f} J (alpha_tank={self.alpha_tank * 100:.0f}%).",
                }
            if ev == "trip_slip":
                self._exit_locked("impedance_contact_loss_slip")
                return {
                    "ok": True,
                    "commission": self.commission(),
                    "message": "Slip guard caught contact loss: exited cleanly to Position Hold (impedance_contact_loss_slip).",
                }
            if ev == "trip_deviation":
                self.dev_lin_m = self.max_dev_lin_m * 1.15
                self._exit_locked("impedance_path_deviation")
                return {
                    "ok": True,
                    "commission": self.commission(),
                    "message": "Path-deviation guard tripped: exited cleanly to Position Hold (impedance_path_deviation).",
                }
            if ev == "trip_tank":
                self.tank_energy_j = self.tank_min_j
                self.alpha_tank = 0.0
                self._exit_locked("impedance_tank_depleted")
                return {
                    "ok": True,
                    "commission": self.commission(),
                    "message": "Virtual energy tank depleted: exited cleanly to Position Hold (impedance_tank_depleted).",
                }
        raise Stage7ValidationError(f"Unhandled event: {ev!r}.")

    def close(self):
        with self.lock:
            self.sweep_cancel = True
            self.sweep_running = False
        if self._owns_tmp:
            import shutil
            shutil.rmtree(self.payload_dir, ignore_errors=True)
