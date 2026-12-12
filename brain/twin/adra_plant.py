"""Closed-loop 400 Hz MuJoCo ADRA Motor Plant & C++ Stage 7 Controller Bridge.

Couples the unmodified compiled Stage 7 C++ controller (`utra-controller-physical-stage7-test` from
`Inventor22/umbratek-server`) over a real Linux PTY pair to `umbratek-code`'s calibrated `s8c-real-arm-v1`
MuJoCo rigid-body twin (`brain/twin/twin.py`).

Protocol parity (matching `umbratek-server/cpp/src/adra.cpp`, `protocol.cpp`, and `physical_stage7.py`):
  - UTRC/ADRA wire framing with CRC-16/Modbus (`poly 0xA001`, init `0xFFFF`, LE).
  - `0x20` MOTION_MODE (`1`=POS, `3`=TAU) preserving exact asymmetric `S10B-HW-ADRA1` firmware behavior:
      * `1 -> 3` stays HOT (`enable=1, brake=1`),
      * `3 -> 1` auto-clears `enable=0, brake=0` until `0x21 <- 1` re-enables.
  - `0x21` MOTION_ENABLE (`0`/`1`), `0x22` BRAKE_ENABLE (audited: must stay `0` writes during Stage 7!).
  - `0x30` unicast POS_TARGET, `0x50` unicast TAU_TARGET preload.
  - `0x60` broadcast CPOS_TARGET (full `[1..6]` or contiguous sub-range `[s..e]`).
  - `0x61` broadcast CTAU_TARGET (full `[1..6]` or contiguous sub-range `[s..e]`).
  - `0x62` broadcast CVEL_TARGET / unicast velocity readback.
  - `0x69` broadcast resync/scan (`[1, 6]`) with batched 6-axis replies (`pending`, `q_drive`, `raw_effort`).
  - `0x2F` / `0x7F` error state, `0x0C` error reset, `0x28..0x2B` drive health telemetry, `0x31` pos readback.

Hardware safety invariants monitored live on every tick:
  - `brake_writes_0x22 == 0` across all Stage 7 operations.
  - Exact `S10B-HW-ADRA1` gravity-first `{2, 3, 1, 4, 5, 6}` atomic `3 -> 1` exit ordering:
    `(ax, 0x20, 1), (ax, 0x30, 0), (ax, 0x21, 1)` for each active torque-mode axis.
  - 400 Hz telemetry capture (`t`, `q`, `dq`, `tau_cmd`, `tau_meas`, `tcp_pos`, `contact_force_vec_n`,
    `contact_force_n`, `slide_mm`, `mode`, `tank_j`, `alpha_tank`, `dev_lin_mm`, `stage7_state`).

Out-of-tree C++ compilation:
  - Treats `umbratek-server` strictly as READ-ONLY (`ensure_stage7_binary()` copies `cpp/` into
    `/tmp/stage7-contact-lab-build/src-cpp` and builds into `/tmp/stage7-contact-lab-build/out`).
"""
from __future__ import annotations

import errno
import hashlib
import json
import math
import os
from pathlib import Path
import select
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler

import numpy as np

from . import model as twin_model
from . import physics as twin_physics
from . import repo
from .twin import Twin

AXES = 6
RATIOS = (120.0, 120.0, 100.0, 100.0, 100.0, 100.0)
GRAVITY_FIRST_EXIT_ORDER = (2, 3, 1, 4, 5, 6)
DEFAULT_BUILD_DIR = "/tmp/stage7-contact-lab-build"
DEFAULT_SERVER_DIR_LINUX = (
    "/mnt/c/Users/Dustin/Documents/Github/copilot-worktrees/umbratek-server/inventor22-automatic-fiesta"
)
DEFAULT_SERVER_DIR_WIN = (
    r"C:\Users\Dustin\Documents\Github\copilot-worktrees\umbratek-server\inventor22-automatic-fiesta"
)

# Verified Stage 7 default Coulomb compensation ratios (within warm-grease passivity ceiling under payload).
STAGE7_DEFAULT_K_COUL = (0.55, 0.15, 0.35, 0.30, 0.40, 0.45)

# Nominal reflected + link diagonal inertia (kg*m^2) used to size the overdamped internal ADRA position servo.
_SERVO_J_EFF = (4.2, 6.2, 2.6, 0.35, 0.28, 0.21)

# Default commissioning home pose (matches Stage 4a..7 real-arm capture).
Q_HOME_DEFAULT_RAD = tuple(
    math.radians(v) for v in (-33.974, 37.849, 92.317, 53.945, 85.477, -1.421)
)


# ---- Pure-Python UTRC / ADRA framing & CRC-16/Modbus --------------------------------------------------------------

def _build_crc16_table():
    tbl = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = (c >> 1) ^ (0xA001 if (c & 1) else 0)
        tbl.append(c)
    return tuple(tbl)


_CRC16_TABLE = _build_crc16_table()


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    tbl = _CRC16_TABLE
    for b in data:
        crc = (crc >> 8) ^ tbl[(crc ^ b) & 0xFF]
    return crc


def encode_adra_frame(src: int, dst: int, cmd: int, data: bytes = b"", *, write: bool = False,
                      state: bool = False) -> bytes:
    ln = (len(data) + 1) | (0x80 if state else 0)
    cb = (cmd & 0x7F) | (0x80 if write else 0)
    body = bytes([src & 0xFF, dst & 0xFF, ln, cb]) + bytes(data)
    c = crc16_modbus(body)
    return body + bytes([c & 0xFF, (c >> 8) & 0xFF])


def decode_adra_frame(raw: bytes):
    if len(raw) < 6:
        return None
    ln = raw[2] & 0x7F
    if len(raw) != ln + 5:
        return None
    c = crc16_modbus(raw[:-2])
    if raw[-2] != (c & 0xFF) or raw[-1] != ((c >> 8) & 0xFF):
        return None
    return {
        "src": raw[0],
        "dst": raw[1],
        "state": bool(raw[2] & 0x80),
        "write": bool(raw[3] & 0x80),
        "cmd": raw[3] & 0x7F,
        "data": raw[4:-2],
    }


def expected_gravity_first_exit_seq(mask: int = 0x3F):
    """Exact S10B-HW-ADRA1 gravity-first atomic 3 -> 1 exit write sequence for active torque-mode mask."""
    seq = []
    for ax in GRAVITY_FIRST_EXIT_ORDER:
        if (mask >> (ax - 1)) & 1:
            seq.append((ax, 0x20, 1))
            seq.append((ax, 0x30, 0))
            seq.append((ax, 0x21, 1))
    return seq


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def sha256_file(path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for blk in iter(lambda: f.read(1 << 20), b""):
            h.update(blk)
    return h.hexdigest()


# ---- Read-only umbratek-server discovery & out-of-tree WSL2 Stage 7 C++ compilation -------------------------------

def find_umbratek_server_dir(override=None) -> Path:
    """Locate the read-only `umbratek-server` checkout containing `cpp/Makefile`."""
    candidates = []
    if override:
        candidates.append(str(override))
    env_dir = os.environ.get("UMBRATEK_SERVER_DIR")
    if env_dir:
        candidates.append(env_dir)
    candidates.append(DEFAULT_SERVER_DIR_WIN if os.name == "nt" else DEFAULT_SERVER_DIR_LINUX)
    for c in candidates:
        p = Path(c)
        if (p / "cpp" / "Makefile").is_file():
            return p
    raise FileNotFoundError(
        "Read-only umbratek-server Stage 7 source not found. Checked: "
        + ", ".join(candidates)
        + ". Set UMBRATEK_SERVER_DIR to the umbratek-server checkout."
    )


def _source_digest_readonly(cpp_dir: Path) -> str:
    pin = cpp_dir / "tools" / "source_pin.py"
    if pin.is_file():
        out = subprocess.check_output(
            [sys.executable, "-B", str(pin), "--digest"],
            cwd=str(cpp_dir),
            text=True,
        ).strip()
        if out:
            return out
    h = hashlib.sha256()
    for sub in sorted(cpp_dir.rglob("*")):
        if sub.is_file() and "__pycache__" not in sub.parts:
            h.update(str(sub.relative_to(cpp_dir)).encode("utf-8"))
            h.update(sub.read_bytes())
    return h.hexdigest()


def ensure_stage7_binary(server_dir=None, build_dir: str = DEFAULT_BUILD_DIR, *, force_rebuild: bool = False) -> Path:
    """Compile and cache the unmodified Stage 7 C++ binary out-of-tree in Linux/WSL2 `/tmp`.

    Never writes, creates, or deletes any file inside `server_dir`.
    """
    if os.name == "nt":
        raise RuntimeError("ensure_stage7_binary() must run inside Linux/WSL2 where g++ and PTYs are available.")
    src_root = find_umbratek_server_dir(server_dir)
    src_cpp = src_root / "cpp"
    broot = Path(build_dir)
    out_dir = broot / "out"
    bin_path = out_dir / "utra-controller-physical-stage7-test"
    stamp_path = broot / "source.sha256"

    digest = _source_digest_readonly(src_cpp)
    if not force_rebuild and bin_path.is_file() and stamp_path.is_file():
        if stamp_path.read_text(encoding="utf-8").strip() == digest:
            return bin_path

    src_copy = broot / "src-cpp"
    broot.mkdir(parents=True, exist_ok=True)
    out_dir.mkdir(parents=True, exist_ok=True)
    if shutil.which("rsync"):
        subprocess.run(
            ["rsync", "-a", "--delete", "--exclude=__pycache__", f"{src_cpp}/", f"{src_copy}/"],
            check=True,
        )
    else:
        if src_copy.exists():
            shutil.rmtree(src_copy)
        shutil.copytree(src_cpp, src_copy, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))

    jobs = str(max(1, os.cpu_count() or 4))
    subprocess.run(
        ["make", "-C", str(src_copy), f"-j{jobs}", f"BUILD={out_dir}", "physical-stage7-test-target"],
        check=True,
    )
    if not bin_path.is_file():
        raise RuntimeError(f"Expected compiled Stage 7 binary at {bin_path}, but it was not created.")
    stamp_path.write_text(digest + "\n", encoding="utf-8")
    return bin_path


# ---- Stage 7 calibration, sealed payload, and physical config builders --------------------------------------------

def write_s8c_calibration_json(path, profile=None):
    """Write a canonical `utra6-1000-calibrated-v1` JSON matching `s8c-real-arm-v1` (`utra6-1000-calibrated-v1-b2`)."""
    p = twin_physics.S8C_REAL_ARM_V1 if profile is None else twin_physics.get_profile(profile)
    cal = {
        "schema": 1,
        "kind": "utra6-1000-calibrated-v1",
        "source_dataset": "utra6-1000-calibrated-v1-b2-contact-lab",
        "alpha": list(p.alpha),
        "tau_bias_nm": list(p.tau_bias_nm),
        "cogging_10x_cos_nm": list(p.cogging_10x_cos_nm),
        "cogging_10x_sin_nm": list(p.cogging_10x_sin_nm),
        "c_coul_nm": list(p.c_coul_nm),
        "c_stat_nm": list(p.c_stat_nm),
        "b_visc_nm_s_rad": list(p.b_visc_nm_s_rad),
        "stribeck_v_rad_s": list(p.stribeck_v_rad_s),
        "tanh_eps_rad_s": list(p.tanh_eps_rad_s),
        "rms_validation_nm": [1.41381, 2.120218, 0.818044, 0.416557, 0.220217, 0.401325],
        "level3_thresholds_nm": list(p.level3_thresholds_nm),
        "axis_calibrated": [True] * AXES,
    }
    raw = (json.dumps(cal, indent=2, sort_keys=True) + "\n").encode("utf-8")
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_bytes(raw)
    return out, sha256_bytes(raw)


def write_stage7_sealed_payload_json(path, cal_sha256: str, mass_kg: float, com_m,
                                     *, source: str = "cad-scale-verified", sigma_tau_max_nm=None):
    """Write a canonical C++ Stage 7 `utra6-1000-payload-v1` sealed profile JSON and return `(Path, sha256)`."""
    if sigma_tau_max_nm is None:
        sigma_tau_max_nm = (
            [0.0, 0.55, 0.35, 0.16, 0.16, 0.15] if float(mass_kg) > 0.35 else [0.0, 0.12, 0.08, 0.04, 0.04, 0.04]
        )
    prof = {
        "schema": 1,
        "kind": "utra6-1000-payload-v1",
        "source": str(source),
        "calibration_model_sha256": str(cal_sha256),
        "mass_kg": float(mass_kg),
        "com_flange_m": [float(com_m[0]), float(com_m[1]), float(com_m[2])],
        "cov_theta": [
            [0.0025, 0.0, 0.0, 0.0],
            [0.0, 0.0002, 0.0, 0.0],
            [0.0, 0.0, 0.00018, 0.0],
            [0.0, 0.0, 0.0, 0.0003],
        ],
        "sigma_m_kg": 0.05,
        "sigma_com_m": [0.005, 0.005, 0.006],
        "sigma_tau_max_nm": list(sigma_tau_max_nm),
        "cond_scaled": 3.8,
        "weighted_rms": 0.65,
    }
    raw = (json.dumps(prof, indent=2, sort_keys=True) + "\n").encode("utf-8")
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_bytes(raw)
    return out, sha256_bytes(raw)


def make_stage7_config(plant, *, server_dir, lock_path, cal_path, cal_sha256,
                       health_file=None, payload_path=None, payload_sha256=None,
                       aux_tgpio=None, aux_cgpio=None,
                       period_ns: int = 2_500_000,
                       bind_address: str = "127.0.0.1",
                       allowed_peers=None,
                       command_port: int = 0,
                       status_10hz_port: int = 0,
                       status_100hz_port: int = 0,
                       config_10hz_port: int = 0,
                       k_coul=STAGE7_DEFAULT_K_COUL,
                       cogging_ff_scale: float = 0.85,
                       table_z_min_mm: float = 0.0,
                       collision_sens: int = 0,
                       collision_action: str = "log-only",
                       max_overruns: int = 3):
    """Build a valid `schema=3` `commission-stage7` JSON configuration for `utra-controller-physical-stage7-test`."""
    models_dir = Path(server_dir) / "cpp" / "models"
    nom = models_dir / "assumed-v1-payload-0.json"
    drv = models_dir / "utra-drive-assumed-v1.json"

    peers = list(allowed_peers) if allowed_peers is not None else [f"{bind_address}/32", "127.0.0.1/32"]
    # Deduplicate while preserving order
    peers = list(dict.fromkeys(peers))

    s4a = {
        "collision_sensitivity": int(collision_sens),
        "collision_action": str(collision_action),
        "table_z_min_mm": float(table_z_min_mm),
    }
    if aux_tgpio is not None:
        s4a["aux_tgpio"] = {
            "enabled": True,
            "device": aux_tgpio.slave_path,
            "device_rdev": list(aux_tgpio.rdev),
            "poll_period_ms": int(getattr(aux_tgpio, "poll_period_ms", 50)),
            "transaction_timeout_ms": int(getattr(aux_tgpio, "transaction_timeout_ms", 150)),
            "gpio_id": int(getattr(aux_tgpio, "gpio_id", 1)),
        }
    if aux_cgpio is not None:
        s4a["aux_cgpio"] = {
            "enabled": True,
            "device": aux_cgpio.slave_path,
            "device_rdev": list(aux_cgpio.rdev),
            "poll_period_ms": int(getattr(aux_cgpio, "poll_period_ms", 50)),
            "transaction_timeout_ms": int(getattr(aux_cgpio, "transaction_timeout_ms", 150)),
            "gpio_id": int(getattr(aux_cgpio, "gpio_id", 1)),
        }
    s5 = {
        "allow_freedrive": True,
        "calibration_model": str(cal_path),
        "calibration_model_sha256": str(cal_sha256),
        "default_teach_sens": 100,
    }
    s6 = {
        "allow_torque_mode_freedrive": True,
        "torque_mode_axis_mask": 0x3F,
        "k_coul": [float(v) for v in k_coul],
        "cogging_ff_scale": float(cogging_ff_scale),
    }
    s7 = {
        "allow_payload_id": True,
        "allow_impedance": True,
    }
    if payload_path is not None and payload_sha256 is not None:
        s7["payload_profile"] = str(payload_path)
        s7["payload_profile_sha256"] = str(payload_sha256)

    s4b = {"health_latch_scans": 10, "persistent_daemon": True}
    if health_file is not None:
        s4b["health_file"] = str(health_file)

    freshness_ms = max(2000, int(math.ceil(40 * period_ns / 1e6)))
    cfg = {
        "schema": 3,
        "backend": "physical-adra",
        "model": "MR1110001-elf-fk-v2",
        "period_ns": int(period_ns),
        "feedback_timeout_ms": 300,
        "command_timeout_ms": 1000,
        "physical": {
            "mode": "commission-stage7",
            "device": plant.slave_path,
            "device_rdev": list(plant.rdev),
            "kernel_release": os.uname().release,
            "module": None,
            "lock_file": str(lock_path),
            "transaction_timeout_ms": 150,
            "state_freshness_ms": freshness_ms,
            "quiet_window_ms": 50,
            "log_bytes": 8 << 20,
            "nominal_model": str(nom),
            "nominal_model_sha256": sha256_file(nom),
            "drive_interface": "position-effort-v1",
            "drive_model": str(drv),
            "drive_model_sha256": sha256_file(drv),
            "commission": {
                "allow_error_reset": True,
                "settle_window_ms": 25,
                "settle_consecutive_samples": 5,
                "max_overruns": min(3, max(0, int(max_overruns))),
                "max_armed_duration_ms": 300000,
                "max_move_duration_ms": 60000,
            },
            "tcp_bridge": {
                "enabled": True,
                "mode": "supervised-control",
                "bind_address": bind_address,
                "allowed_peers": peers,
                "command_port": int(command_port),
                "status_10hz_port": int(status_10hz_port),
                "status_100hz_port": int(status_100hz_port),
                "config_10hz_port": int(config_10hz_port),
                "require_operator_lease": True,
                "disconnect_action": "stop-to-hold",
            },
            "stage4a": s4a,
            "stage4b": s4b,
            "stage5": s5,
            "stage6": s6,
            "stage7": s7,
        },
    }
    raw = (json.dumps(cfg, indent=1) + "\n").encode("utf-8")
    return raw, sha256_bytes(raw)


# ---- 400 Hz MuJoCo ADRA Motor Plant -------------------------------------------------------------------------------

class MujocoAdraPlant:
    """Closed-loop 400 Hz MuJoCo rigid-body ADRA motor plant attached to a Linux PTY pair.

    Backs all 6 ADRA axes with a compiled `Twin(scene)` configured with `s8c-real-arm-v1`:
      - Calibrated link & optional Link-6 flange payload gravity (`alpha * (g_arm + g_payload)`),
      - Native MuJoCo Coulomb `frictionloss` & viscous `damping` (scaled by `scene.friction_scale`),
      - Option B2 reflected rotor `armature`,
      - Full `10x` (`0.36 deg`) PMSM cogging ripple on J3..J6,
      - Exact 3D MuJoCo rigid-body contact reaction torques (`qfrc_constraint` / `J^T F_contact`) on every `step_dt`.

    In position mode (`0x20 = 1`), runs an overdamped cascaded Position-P / Velocity-PI servo inside `mj_step`
    with zero overshoot (< 0.002 deg steady-state hold error on Payload ID sweeps, and realistic force spikes when
    driven into rigid contact fixtures). In torque mode (`0x20 = 3`), feeds the C++ controller's `0x61 CTAU_TARGET`
    directly into MuJoCo's motor actuators `data.ctrl[:6]`.
    """

    def __init__(self, scene=None, *, init_q=Q_HOME_DEFAULT_RAD, step_dt: float = 0.0025,
                 substeps: int = 2, include_cogging: bool = True, record_telemetry: bool = True,
                 max_telemetry: int = 40000, pos_servo_kp: float = 85.0, pos_servo_kv_mult: float = 360.0,
                 pos_servo_kvi_mult: float = 11000.0):
        if os.name == "nt":
            raise RuntimeError("MujocoAdraPlant requires Linux/WSL2 PTYs (`pty.openpty`).")
        import pty
        import tty

        self.step_dt = float(step_dt)
        self.substeps = max(1, int(substeps))
        self.dt_sub = self.step_dt / self.substeps
        self.include_cogging = bool(include_cogging)
        self.record_telemetry = bool(record_telemetry)
        self.max_telemetry = int(max_telemetry)

        # Ensure the MuJoCo scene uses calibrated s8c physics and exact substep timestep.
        if scene is None:
            scene = twin_model.Scene(physics="s8c-real-arm-v1", cogging=self.include_cogging, timestep=self.dt_sub)
        else:
            scene = twin_model.Scene(
                cell=scene.cell,
                obstacles=list(scene.obstacles),
                cameras=list(scene.cameras),
                physics=scene.physics if scene.physics != "default" else "s8c-real-arm-v1",
                cogging=self.include_cogging if scene.cogging is None else scene.cogging,
                payload=scene.payload,
                flange_geoms=list(scene.flange_geoms),
                flange_slide=scene.flange_slide,
                tcp_mm=scene.tcp_mm,
                timestep=self.dt_sub,
                friction_scale=scene.friction_scale,
            )

        self.twin = Twin(scene)
        self.init_q = np.asarray(init_q, dtype=float).copy()
        self.twin.set_joints(self.init_q, np.zeros(AXES, dtype=float))
        self.torque_limits = np.asarray(self.twin.physics.torque_limits_nm, dtype=float)
        # Pre-cache vectorized cogging arrays so 400 Hz substeps stay < 0.2 ms.
        p = self.twin.physics
        self._cog_active = bool(self.include_cogging and p.cogging_enabled and float(p.cogging_scale) > 0.0)
        self._cog_n = float(p.cogging_harmonic_n)
        self._cog_cos = np.asarray(p.cogging_10x_cos_nm, dtype=float) * float(p.cogging_scale)
        self._cog_sin = np.asarray(p.cogging_10x_sin_nm, dtype=float) * float(p.cogging_scale)

        # Cascaded Position-P / Velocity-PI internal ADRA position servo parameters.
        # Keep dimensionless inner-loop gain (kv_mult * dt_sub <= 0.48) so every substep size
        # (1.25 ms or 2.5 ms) stays strictly overdamped with three real negative poles and zero ringing.
        j_eff = np.asarray(_SERVO_J_EFF, dtype=float)
        if self.dt_sub > 0.0018 and pos_servo_kv_mult == 360.0 and pos_servo_kvi_mult == 11000.0:
            pos_servo_kp = 55.0
            pos_servo_kv_mult = 190.0
            pos_servo_kvi_mult = 4200.0
        self.servo_k_pos = float(pos_servo_kp)
        self.servo_k_vel = float(pos_servo_kv_mult) * j_eff
        self.servo_k_vi = float(pos_servo_kvi_mult) * j_eff
        self._max_vel_int = self.torque_limits / self.servo_k_vi
        self._vel_int = np.zeros(AXES, dtype=float)
        self._prev_pos_target_rad = self.init_q.copy()
        self._last_grav_q = None
        self._last_grav_applied = np.zeros(AXES, dtype=float)
        # Warm up MuJoCo scratch dynamics before PTY traffic starts so tick 0 has zero startup jitter.
        self.twin.gravity_torque(self.init_q)

        # Open raw Linux PTY pair.
        self.master, slave_fd = pty.openpty()
        self.slave_path = os.ttyname(slave_fd)
        tty.setraw(slave_fd)
        os.close(slave_fd)
        st = os.stat(self.slave_path)
        self.rdev = [os.major(st.st_rdev), os.minor(st.st_rdev)]
        tty.setraw(self.master)

        # ADRA register state.
        self.lock = threading.RLock()
        self.stop_evt = threading.Event()
        self.mode = [1] * AXES
        self.enable = [0] * AXES
        self.brake = [0] * AXES
        self.error = [0] * AXES
        self.pending = [0] * AXES
        self.bus_volt = [48.1] * AXES
        self.bus_curr = [0.25] * AXES

        self.q_rad = self.init_q.copy()
        self.dq_rad = np.zeros(AXES, dtype=float)
        self.pos_target_rad = self.init_q.copy()
        self.vel_target_rad_s = np.zeros(AXES, dtype=float)
        self.tau_target_nm = np.zeros(AXES, dtype=float)
        self.tau_cmd_nm = np.zeros(AXES, dtype=float)
        self.tau_meas_nm = np.zeros(AXES, dtype=float)
        self.external_tau_nm = np.zeros(AXES, dtype=float)

        # Safety invariant & bus statistics counters.
        self.brake_writes_0x22 = 0
        self.enable_writes = 0
        self.disable_writes = 0
        self.reset_writes = 0
        self.mode_3_writes = 0
        self.mode_1_writes = 0
        self.pos_0x30_writes = 0
        self.tau_0x50_writes = 0
        self.cpos_writes = 0
        self.ctau_writes = 0
        self.cvel_writes = 0
        self.scan_count = 0
        self.step_count = 0
        self.sim_time_s = 0.0
        self.exit_write_log = []
        self.exit_sequences = []
        self.inject_estop_0x8a = False

        # Live contact & Stage 7 telemetry state.
        self.last_wrench = {
            "force_n": [0.0, 0.0, 0.0],
            "torque_nm": [0.0, 0.0, 0.0],
            "force_mag_n": 0.0,
            "max_normal_n": 0.0,
            "count": 0,
            "pairs": [],
        }
        self.peak_contact_force_n = 0.0
        self.peak_normal_force_n = 0.0
        self.max_slide_mm = 0.0
        self.hard_stop_hit = False
        self.contact_bounces = 0
        self._in_contact_prev = False
        self._contact_ever = False
        self._stage7_meta = {
            "tank_j": 0.0,
            "alpha_tank": 0.0,
            "dev_lin_mm": 0.0,
            "dev_rot_deg": 0.0,
            "stage7_state": "idle",
        }
        self.telemetry = []
        self._step_times_ms = []

        self._thread = threading.Thread(target=self._loop, name="mujoco-adra-plant", daemon=True)
        self._thread.start()

    # ---- lifecycle & inspection helpers ---------------------------------------------------------------------------

    def close(self):
        self.stop_evt.set()
        self._thread.join(timeout=2.0)
        try:
            os.close(self.master)
        except OSError:
            pass
        with self.lock:
            self.twin.close()

    def clear_telemetry(self):
        with self.lock:
            self.telemetry.clear()
            self.peak_contact_force_n = 0.0
            self.peak_normal_force_n = 0.0
            self.max_slide_mm = 0.0
            self.hard_stop_hit = False
            self.contact_bounces = 0
            self._in_contact_prev = False
            self._contact_ever = False

    def clear_exit_log(self):
        with self.lock:
            self.exit_write_log.clear()

    def verify_gravity_first_exit(self, mask: int = 0x3F):
        """Return `(ok, actual, expected)` checking exact S10B-HW-ADRA1 gravity-first `{2,3,1,4,5,6}` 3->1 exit."""
        expected = expected_gravity_first_exit_seq(mask)
        with self.lock:
            actual = list(self.exit_write_log)
        # Match either exact log or trailing suffix if prior enables occurred before clear_exit_log().
        if actual == expected or (len(actual) >= len(expected) and actual[-len(expected):] == expected):
            return True, actual[-len(expected):], expected
        return False, actual, expected

    def update_stage7_meta(self, comm: dict):
        """Stamp latest C++ `stage4a_status.commission` fields onto live 400 Hz telemetry."""
        if not isinstance(comm, dict):
            return
        with self.lock:
            self._stage7_meta["tank_j"] = float(comm.get("stage7_tank_energy_j", self._stage7_meta["tank_j"]) or 0.0)
            self._stage7_meta["alpha_tank"] = float(comm.get("stage7_alpha_tank", self._stage7_meta["alpha_tank"]) or 0.0)
            self._stage7_meta["dev_lin_mm"] = float(comm.get("stage7_dev_lin_m", 0.0) or 0.0) * 1000.0
            self._stage7_meta["dev_rot_deg"] = math.degrees(float(comm.get("stage7_dev_rot_rad", 0.0) or 0.0))
            self._stage7_meta["stage7_state"] = str(comm.get("phase") or self._stage7_meta["stage7_state"])

    def snapshot_render(self, camera_name: str, *, segmentation: bool = False):
        """Thread-safe RGB(-D) render of the current MuJoCo contact state."""
        with self.lock:
            return self.twin.render(camera_name, segmentation=segmentation)

    def move_obstacle(self, name: str, pose: dict, frame=None):
        """Thread-safe obstacle relocation while the plant is running."""
        with self.lock:
            self.twin.move_obstacle(name, pose, frame=frame)

    def obstacle_pose(self, name: str):
        with self.lock:
            return self.twin.obstacle_pose(name).copy()

    def current_tcp_m(self):
        with self.lock:
            return self.twin.tcp()[:3, 3].copy()

    def safety_summary(self):
        with self.lock:
            avg_ms = (sum(self._step_times_ms) / len(self._step_times_ms)) if self._step_times_ms else 0.0
            max_ms = max(self._step_times_ms) if self._step_times_ms else 0.0
            return {
                "brake_writes_0x22": self.brake_writes_0x22,
                "mode_3_writes": self.mode_3_writes,
                "mode_1_writes": self.mode_1_writes,
                "cpos_writes": self.cpos_writes,
                "ctau_writes": self.ctau_writes,
                "scans": self.scan_count,
                "steps": self.step_count,
                "sim_time_s": round(self.sim_time_s, 4),
                "step_avg_ms": round(avg_ms, 4),
                "step_max_ms": round(max_ms, 4),
                "peak_contact_force_n": round(self.peak_contact_force_n, 3),
                "peak_normal_force_n": round(self.peak_normal_force_n, 3),
                "max_slide_mm": round(self.max_slide_mm, 3),
                "hard_stop_hit": self.hard_stop_hit,
                "contact_bounces": self.contact_bounces,
                "exit_write_log": list(self.exit_write_log),
            }

    # ---- MuJoCo 400 Hz physics stepping ---------------------------------------------------------------------------

    def _bumpless_seed_integrator_locked(self, axis_idx: int):
        """Seed velocity PI integrator with static gravity + cogging equilibrium so enable/exit is bumpless."""
        g = self.twin.gravity_torque(self.q_rad)
        cog = self.twin.cogging_torque(self.q_rad, include_cogging=self.include_cogging)
        eq = float(g[axis_idx] + cog[axis_idx])
        lim = float(self.torque_limits[axis_idx])
        kvi = float(self.servo_k_vi[axis_idx])
        self._vel_int[axis_idx] = max(-lim / kvi, min(lim / kvi, eq / kvi))
        self.tau_meas_nm[axis_idx] = eq

    def _step_mujoco_locked(self):
        """Advance MuJoCo by `step_dt` (2.5 ms at 400 Hz) across `substeps` sub-steps."""
        import mujoco

        t0 = time.perf_counter()
        twin = self.twin
        m, d = twin.model, twin.data
        any_enabled = any(self.enable[i] and self.brake[i] == 1 for i in range(AXES)) and not self.inject_estop_0x8a

        if not any_enabled:
            d.qvel[twin.vadr] = 0.0
            self.dq_rad[:] = 0.0
            self.tau_cmd_nm[:] = 0.0
            self.tau_meas_nm[:] = 0.0
            mujoco.mj_forward(m, d)
            self.step_count += 1
            self.sim_time_s += self.step_dt
            return

        # Precompute per-tick gravity residual (cached while |dq| < 2e-4 rad so 400 Hz ticks stay < 0.2 ms).
        q_now = d.qpos[twin.qadr].copy()
        if twin.physics.use_explicit_inertials:
            if self._last_grav_q is None or float(np.max(np.abs(q_now - self._last_grav_q))) >= 2e-4:
                g_bias_s, g_comp_s = twin._static_mujoco_gravity(q_now)
                self._last_grav_applied = -twin._gravity_residual(q_now, g_bias_s - g_comp_s)
                self._last_grav_q = q_now
            grav_applied = self._last_grav_applied
        else:
            grav_applied = np.zeros(AXES, dtype=float)

        dq_target = np.clip((self.pos_target_rad - self._prev_pos_target_rad) / self.step_dt, -3.5, 3.5)
        self._prev_pos_target_rad[:] = self.pos_target_rad

        en_mask = np.array([bool(self.enable[i] and self.brake[i] == 1) for i in range(AXES)], dtype=bool)
        tau_mode_mask = np.array([self.mode[i] == 3 for i in range(AXES)], dtype=bool)
        pos_mode_mask = en_mask & (~tau_mode_mask)
        all_en = bool(en_mask.all())
        all_tau = bool(all_en and tau_mode_mask.all())
        all_pos = bool(all_en and pos_mode_mask.all())

        qadr, vadr = twin.qadr, twin.vadr
        lim = self.torque_limits
        tau_cmd = np.zeros(AXES, dtype=float)
        for _ in range(self.substeps):
            q_s = d.qpos[qadr]
            dq_s = d.qvel[vadr]
            if all_tau:
                tau_cmd = np.clip(self.tau_target_nm, -lim, lim)
            elif all_pos:
                dq_cmd = self.servo_k_pos * (self.pos_target_rad - q_s) + dq_target
                e_vel = dq_cmd - dq_s
                self._vel_int = np.clip(self._vel_int + e_vel * self.dt_sub, -self._max_vel_int, self._max_vel_int)
                tau_cmd = np.clip(self.servo_k_vel * e_vel + self.servo_k_vi * self._vel_int, -lim, lim)
            else:
                tau_cmd.fill(0.0)
                if np.any(~en_mask):
                    d.qvel[vadr[~en_mask]] = 0.0
                if np.any(en_mask & tau_mode_mask):
                    m3 = en_mask & tau_mode_mask
                    tau_cmd[m3] = np.clip(self.tau_target_nm[m3], -lim[m3], lim[m3])
                if np.any(pos_mode_mask):
                    mp = pos_mode_mask
                    dq_cmd = self.servo_k_pos * (self.pos_target_rad[mp] - q_s[mp]) + dq_target[mp]
                    e_vel = dq_cmd - dq_s[mp]
                    self._vel_int[mp] = np.clip(
                        self._vel_int[mp] + e_vel * self.dt_sub, -self._max_vel_int[mp], self._max_vel_int[mp]
                    )
                    tau_cmd[mp] = np.clip(
                        self.servo_k_vel[mp] * e_vel + self.servo_k_vi[mp] * self._vel_int[mp], -lim[mp], lim[mp]
                    )

            d.ctrl[:AXES] = tau_cmd
            if self._cog_active:
                ang = self._cog_n * q_s
                cog_s = self._cog_cos * np.cos(ang) + self._cog_sin * np.sin(ang)
                d.qfrc_applied[vadr] = grav_applied - cog_s + self.external_tau_nm
            else:
                d.qfrc_applied[vadr] = grav_applied + self.external_tau_nm
            mujoco.mj_step(m, d)

        # Update measured state after stepping.
        self.q_rad[:] = d.qpos[qadr]
        self.dq_rad[:] = d.qvel[vadr]
        self.tau_cmd_nm[:] = tau_cmd
        self.tau_meas_nm[:] = d.actuator_force[:AXES]
        self.step_count += 1
        self.sim_time_s += self.step_dt
        twin.t = self.sim_time_s
        twin.q = self.q_rad.copy()

        # Contact wrench & leaf-spring telemetry (fast-path when d.ncon == 0).
        if d.ncon > 0:
            wrench = twin.contact_wrench()
        else:
            wrench = {
                "force_n": [0.0, 0.0, 0.0],
                "torque_nm": [0.0, 0.0, 0.0],
                "force_mag_n": 0.0,
                "max_normal_n": 0.0,
                "count": 0,
                "pairs": [],
            }
        self.last_wrench = wrench
        fmag = wrench["force_mag_n"]
        fmax = wrench["max_normal_n"]
        if fmag > self.peak_contact_force_n:
            self.peak_contact_force_n = fmag
        if fmax > self.peak_normal_force_n:
            self.peak_normal_force_n = fmax

        in_contact = wrench["count"] > 0 and fmag > 0.25
        if in_contact:
            if not self._in_contact_prev:
                if self._contact_ever:
                    self.contact_bounces += 1
                self._contact_ever = True
                self._in_contact_prev = True
        else:
            self._in_contact_prev = False

        slide_mm = twin.slide_compression_mm()
        if slide_mm > self.max_slide_mm:
            self.max_slide_mm = slide_mm
        if twin.scene.flange_slide is not None:
            hi_mm = float(twin.scene.flange_slide.range_mm[1])
            if slide_mm >= hi_mm - 0.15:
                self.hard_stop_hit = True

        dt_ms = (time.perf_counter() - t0) * 1000.0
        if len(self._step_times_ms) < 2000:
            self._step_times_ms.append(dt_ms)

        if self.record_telemetry and len(self.telemetry) < self.max_telemetry:
            tcp = twin.tcp()[:3, 3]
            self.telemetry.append({
                "t": round(self.sim_time_s, 5),
                "q": [round(float(v), 6) for v in self.q_rad],
                "dq": [round(float(v), 5) for v in self.dq_rad],
                "tau_cmd": [round(float(v), 4) for v in self.tau_cmd_nm],
                "tau_meas": [round(float(v), 4) for v in self.tau_meas_nm],
                "tcp_pos": [round(float(v), 6) for v in tcp],
                "contact_force_vec_n": [round(float(v), 4) for v in wrench["force_n"]],
                "contact_force_n": round(float(fmag), 4),
                "contact_normal_n": round(float(fmax), 4),
                "slide_mm": round(float(slide_mm), 4),
                "mode": list(self.mode),
                "tank_j": round(self._stage7_meta["tank_j"], 5),
                "alpha_tank": round(self._stage7_meta["alpha_tank"], 4),
                "dev_lin_mm": round(self._stage7_meta["dev_lin_mm"], 3),
                "stage7_state": self._stage7_meta["stage7_state"],
            })

    # ---- PTY serial loop & UTRC/ADRA frame handler ----------------------------------------------------------------

    def _send_all(self, data: bytes):
        view = memoryview(data)
        while view and not self.stop_evt.is_set():
            try:
                n = os.write(self.master, view)
                if n <= 0:
                    time.sleep(0.0005)
                    continue
                view = view[n:]
            except OSError as exc:
                if exc.errno in (errno.EINTR, errno.EAGAIN):
                    time.sleep(0.0005)
                    continue
                raise

    def _reply(self, f: dict):
        with self.lock:
            cmd, dst, wr, data = f["cmd"], f["dst"], f["write"], f["data"]

            # 0x69 broadcast scan: batched 6-axis reply in one write for sub-ms RT turnaround.
            if dst == 0x55 and cmd == 0x69 and not wr and len(data) == 2:
                self.scan_count += 1
                out = bytearray()
                for ax in range(1, AXES + 1):
                    i = ax - 1
                    st_bit = self.inject_estop_0x8a and ax == 1
                    if st_bit:
                        self.error[0] = 0x14
                    q_drv = float(self.q_rad[i]) * RATIOS[i]
                    eff = (float(self.tau_meas_nm[i]) / RATIOS[i]) if self.enable[i] else 0.0
                    payload = bytes([self.pending[i]]) + struct.pack(">ff", q_drv, eff)
                    self.pending[i] = 0
                    out.extend(encode_adra_frame(ax, 0xAA, 0x69, payload, write=False, state=st_bit))
                self._send_all(bytes(out))
                return

            # 0x60 broadcast CPOS_TARGET (full [1..6] or contiguous sub-range [s..e])
            if dst == 0x55 and cmd == 0x60 and wr and len(data) >= 6 and ((len(data) - 2) % 4) == 0:
                s_id, e_id = data[0], data[1]
                n = e_id - s_id + 1
                if 1 <= s_id <= e_id <= AXES and len(data) == 2 + 4 * n:
                    self.cpos_writes += 1
                    for k in range(n):
                        i = (s_id - 1) + k
                        pos_drv = struct.unpack(">f", data[2 + 4 * k:6 + 4 * k])[0]
                        self.pos_target_rad[i] = pos_drv / RATIOS[i]
                        self.pending[i] = min(255, self.pending[i] + 1)
                    # Advance MuJoCo on full-arm broadcast or trailing subrange end.
                    if e_id == AXES or all(self.mode[j] == 1 for j in range(AXES)):
                        self._step_mujoco_locked()
                    return

            # 0x61 broadcast CTAU_TARGET (full [1..6] or contiguous sub-range [s..e])
            if dst == 0x55 and cmd == 0x61 and wr and len(data) >= 6 and ((len(data) - 2) % 4) == 0:
                s_id, e_id = data[0], data[1]
                n = e_id - s_id + 1
                if 1 <= s_id <= e_id <= AXES and len(data) == 2 + 4 * n:
                    self.ctau_writes += 1
                    for k in range(n):
                        i = (s_id - 1) + k
                        dtau = struct.unpack(">f", data[2 + 4 * k:6 + 4 * k])[0]
                        self.tau_target_nm[i] = dtau * RATIOS[i]
                        self.pending[i] = min(255, self.pending[i] + 1)
                    if e_id == AXES or all(self.mode[j] == 3 for j in range(AXES)):
                        self._step_mujoco_locked()
                    return

            # 0x62 broadcast CVEL_TARGET
            if dst == 0x55 and cmd == 0x62 and wr and len(data) >= 6 and ((len(data) - 2) % 4) == 0:
                s_id, e_id = data[0], data[1]
                n = e_id - s_id + 1
                if 1 <= s_id <= e_id <= AXES and len(data) == 2 + 4 * n:
                    self.cvel_writes += 1
                    for k in range(n):
                        i = (s_id - 1) + k
                        dvel = struct.unpack(">f", data[2 + 4 * k:6 + 4 * k])[0]
                        self.vel_target_rad_s[i] = dvel / RATIOS[i]
                        self.pos_target_rad[i] = self.q_rad[i] + self.vel_target_rad_s[i] * self.step_dt
                        self.pending[i] = min(255, self.pending[i] + 1)
                    self._step_mujoco_locked()
                    return

            # Unicast 1-byte register writes (0x20, 0x21, 0x22, 0x0C)
            if wr and 1 <= dst <= AXES and len(data) == 1:
                i = dst - 1
                st_bit = False
                if cmd == 0x20 and data[0] in (1, 3):
                    was_torque = (self.mode[i] == 3)
                    self.mode[i] = data[0]
                    if data[0] == 3:
                        self.mode_3_writes += 1  # HOT 1 -> 3 keeps enable=1 & brake=1
                    else:
                        self.mode_1_writes += 1
                        self.dq_rad[i] = 0.0
                        self.twin.data.qvel[self.twin.vadr[i]] = 0.0
                        if was_torque:
                            # S10B-HW-ADRA1: real ADRA firmware clears 0x21=0 & 0x22=0 on 0x20: 3 -> 1!
                            self.enable[i] = 0
                            self.brake[i] = 0
                        self.exit_write_log.append((dst, 0x20, 1))
                elif cmd == 0x21 and data[0] in (0, 1):
                    self.exit_write_log.append((dst, 0x21, data[0]))
                    if data[0] == 1:
                        self.enable_writes += 1
                        if self.inject_estop_0x8a:
                            st_bit = True
                        else:
                            self.enable[i] = 1
                            self.brake[i] = 1
                            self.pos_target_rad[i] = self.q_rad[i]
                            self._prev_pos_target_rad[i] = self.q_rad[i]
                            self._bumpless_seed_integrator_locked(i)
                    else:
                        self.disable_writes += 1
                        self.enable[i] = 0
                        self.brake[i] = 0
                        self.dq_rad[i] = 0.0
                        self.tau_meas_nm[i] = 0.0
                        self.twin.data.qvel[self.twin.vadr[i]] = 0.0
                elif cmd == 0x22:
                    self.brake_writes_0x22 += 1
                    if self.enable[i]:
                        st_bit = True
                    else:
                        self.brake[i] = 1 if data[0] else 0
                elif cmd == 0x0C and data[0] == 0x0C:
                    self.reset_writes += 1
                    self.error[i] = 0
                else:
                    st_bit = True
                self._send_all(encode_adra_frame(dst, 0xAA, cmd, b"", write=True, state=st_bit))
                return

            # Unicast 4-byte float writes (0x30 POS_TARGET, 0x50 TAU_TARGET)
            if wr and 1 <= dst <= AXES and len(data) == 4 and cmd in (0x30, 0x50):
                i = dst - 1
                val = struct.unpack(">f", data)[0]
                if cmd == 0x30:
                    self.pos_target_rad[i] = val / RATIOS[i]
                    self._prev_pos_target_rad[i] = self.pos_target_rad[i]
                    self.pos_0x30_writes += 1
                    self.exit_write_log.append((dst, 0x30, 0))
                else:
                    self.tau_target_nm[i] = val * RATIOS[i]
                    self.tau_meas_nm[i] = self.tau_target_nm[i]
                    self.tau_0x50_writes += 1
                self._send_all(encode_adra_frame(dst, 0xAA, cmd, b"", write=True, state=False))
                return

            # Unicast register reads
            if not wr and 1 <= dst <= AXES and len(data) == 0:
                i = dst - 1
                if cmd == 0x20:
                    payload = bytes([self.mode[i]])
                elif cmd == 0x21:
                    payload = bytes([self.enable[i]])
                elif cmd == 0x22:
                    payload = bytes([self.brake[i]])
                elif cmd in (0x2F, 0x7F):
                    payload = bytes([self.error[i]])
                elif cmd == 0x11:
                    payload = bytes([1])
                elif cmd == 0x02:
                    payload = b"98bb7af2f850"
                elif cmd in (0x01, 0x03, 0x04):
                    payload = b"000000000000"
                elif cmd in (0x18, 0x19):
                    payload = b"\x00\x00"
                elif cmd in (0x1F, 0x36, 0x47, 0x57):
                    payload = b"\x00"
                elif cmd == 0x28:
                    payload = struct.pack(">f", 31.0)
                elif cmd == 0x29:
                    payload = struct.pack(">f", 30.0)
                elif cmd == 0x2A:
                    payload = struct.pack(">f", self.bus_volt[i])
                elif cmd == 0x2B:
                    payload = struct.pack(">f", self.bus_curr[i])
                elif cmd == 0x31:
                    payload = struct.pack(">f", float(self.q_rad[i]) * RATIOS[i])
                elif cmd in (0x41, 0x62):
                    payload = struct.pack(">f", float(self.dq_rad[i]) * RATIOS[i])
                elif cmd == 0x51:
                    payload = struct.pack(">f", float(self.tau_meas_nm[i]) / RATIOS[i])
                else:
                    payload = struct.pack(">f", 1.5)
                self._send_all(encode_adra_frame(dst, 0xAA, cmd, payload, write=False, state=False))

    def _loop(self):
        buf = bytearray()
        while not self.stop_evt.is_set():
            try:
                r, _, _ = select.select([self.master], [], [], 0.005)
            except OSError as exc:
                if exc.errno == errno.EINTR:
                    continue
                break
            if not r:
                continue
            try:
                chunk = os.read(self.master, 1024)
            except OSError as exc:
                if exc.errno in (errno.EIO, errno.EAGAIN, errno.EINTR):
                    time.sleep(0.001)
                    continue
                break
            if not chunk:
                time.sleep(0.001)
                continue
            buf.extend(chunk)
            while len(buf) >= 4:
                total = (buf[2] & 0x7F) + 5
                if len(buf) < total:
                    break
                frame = decode_adra_frame(bytes(buf[:total]))
                del buf[:total]
                if frame is not None:
                    self._reply(frame)


# ---- Second Linux PTY Pair: RS-485 Line 2 (/dev/ttyUT1) TGPIO / FlxiE2 / FlxiV Emulator --------------------------

class AuxTgpioPlant:
    """Stateful Linux PTY emulator for RS-485 line 2 (`/dev/ttyUT1`: TGPIO id=1, FlxiE2 id=101, FlxiV id=102).

    Connects directly to the unmodified C++ Stage 7 `AuxIoManager` (`stage4a.aux_tgpio`) over a real PTY pair,
    reusing `tools/utra_sim.py`'s `AuxLine2Bus` so wire behavior is 100% identical between offline simulator tests
    and real C++ `AuxIoManager` parity tests. Supports `silent = True` to test stalled-tool-bus RT isolation.
    """

    def __init__(self, *, digit_in: int = 0x0000, workpiece_mm=None, seal_present: bool = False,
                 tgpio_present: bool = True, flxie2_present: bool = True, flxiv_present: bool = True,
                 rail_24v: bool = True, poll_period_ms: int = 50, transaction_timeout_ms: int = 150,
                 gpio_id: int = 1):
        if os.name == "nt":
            raise RuntimeError("AuxTgpioPlant requires Linux/WSL2 PTYs (`pty.openpty`).")
        import pty
        import tty

        sim_mod = repo.spine("utra_sim")
        self.poll_period_ms = int(poll_period_ms)
        self.transaction_timeout_ms = int(transaction_timeout_ms)
        self.gpio_id = int(gpio_id)
        self.bus = sim_mod.AuxLine2Bus(
            tgpio_present=tgpio_present,
            flxie2_present=flxie2_present,
            flxiv_present=flxiv_present,
            workpiece_mm=workpiece_mm,
            seal_present=seal_present,
            rail_24v=rail_24v,
        )
        self.bus.digit_in = int(digit_in) & 0xFFFF

        self.master, slave_fd = pty.openpty()
        self.slave_path = os.ttyname(slave_fd)
        tty.setraw(slave_fd)
        os.close(slave_fd)
        st = os.stat(self.slave_path)
        self.rdev = [os.major(st.st_rdev), os.minor(st.st_rdev)]
        tty.setraw(self.master)

        self.lock = threading.Lock()
        self.stop_evt = threading.Event()
        self.silent = False
        self.frames_rx = 0
        self.frames_tx = 0
        self._last_tick = time.monotonic()
        self._thread = threading.Thread(target=self._loop, name="aux-tgpio-pty", daemon=True)
        self._thread.start()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()

    def close(self):
        self.stop_evt.set()
        self._thread.join(timeout=2.0)
        try:
            os.close(self.master)
        except OSError:
            pass

    def _advance_locked(self):
        now = time.monotonic()
        dt = now - self._last_tick
        if dt > 0.0:
            rem = dt
            while rem > 0.0:
                step = min(0.05, rem)
                self.bus.tick(step)
                rem -= step
            self._last_tick = now

    def set_workpiece(self, width_mm=None, *, seal_present=None):
        with self.lock:
            self._advance_locked()
            self.bus.flxie2["workpiece_mm"] = None if width_mm is None else float(width_mm)
            if seal_present is not None:
                self.bus.flxiv["seal_present"] = bool(seal_present)

    def set_digit_in(self, mask: int):
        with self.lock:
            self._advance_locked()
            self.bus.digit_in = int(mask) & 0xFFFF

    def snapshot(self) -> dict:
        with self.lock:
            self._advance_locked()
            snap = self.bus.snapshot()
            snap["frames_rx"] = self.frames_rx
            snap["frames_tx"] = self.frames_tx
            snap["silent"] = self.silent
            return snap

    def _send_all(self, data: bytes):
        view = memoryview(data)
        while view and not self.stop_evt.is_set():
            try:
                n = os.write(self.master, view)
                if n <= 0:
                    time.sleep(0.0005)
                    continue
                view = view[n:]
            except OSError as exc:
                if exc.errno in (errno.EINTR, errno.EAGAIN):
                    time.sleep(0.0005)
                    continue
                raise

    def _reply(self, f: dict):
        with self.lock:
            self._advance_locked()
            self.frames_rx += 1
            if self.silent:
                return
            dst, cmd, wr, data = f["dst"], f["cmd"], f["write"], f["data"]
            ok, payload = self.bus.handle_inner(dst, cmd, wr, data)
            if not ok:
                return
            self.frames_tx += 1
            self._send_all(encode_adra_frame(dst, 0xAA, cmd, payload, write=wr, state=False))

    def _loop(self):
        buf = bytearray()
        while not self.stop_evt.is_set():
            try:
                r, _, _ = select.select([self.master], [], [], 0.05)
            except OSError as exc:
                if exc.errno == errno.EINTR:
                    continue
                break
            if not r:
                continue
            try:
                chunk = os.read(self.master, 512)
            except OSError as exc:
                if exc.errno in (errno.EIO, errno.EAGAIN, errno.EINTR):
                    time.sleep(0.001)
                    continue
                break
            if not chunk:
                time.sleep(0.001)
                continue
            buf.extend(chunk)
            while len(buf) >= 4:
                total = (buf[2] & 0x7F) + 5
                if len(buf) < total:
                    break
                frame = decode_adra_frame(bytes(buf[:total]))
                del buf[:total]
                if frame is not None:
                    self._reply(frame)


# ---- Native RPC HTTP bridge (uses scripts/loopback_http.Server so zero DNS lookups) -------------------------------

class NativeRpcHttpBridge:
    """Exposes the C++ Stage 7 controller's abstract Unix domain socket over HTTP for `scripts/jog_server.py`.

    Automatically injects `"schema": 1` (required by `cpp/src/api.cpp`) and augments `stage4a_status` with
    live MuJoCo contact force / slide telemetry while leaving `commission` 100% verbatim from the C++ controller.
    """

    def __init__(self, harness, host: str = "127.0.0.1", port: int = 0):
        loopback_http = repo.spine("loopback_http")
        self.harness = harness
        self.host = host

        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, fmt, *args):
                pass

            def _send(self, code: int, obj: dict):
                raw = json.dumps(obj).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(raw)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(raw)

            def do_POST(self):
                try:
                    n = int(self.headers.get("Content-Length") or 0)
                    req = json.loads(self.rfile.read(n) or b"{}")
                except ValueError as exc:
                    return self._send(400, {"ok": False, "error": f"invalid JSON: {exc}"})
                if not isinstance(req, dict) or not isinstance(req.get("op"), str):
                    return self._send(400, {"ok": False, "error": "expected JSON object with 'op'"})
                op = req["op"]
                fields = {k: v for k, v in req.items() if k not in ("op", "schema")}
                try:
                    reply = outer.harness.native_rpc(op, **fields)
                except Exception as exc:
                    return self._send(502, {"ok": False, "op": op, "error": str(exc)})
                if op == "stage4a_status" and isinstance(reply, dict) and reply.get("ok") is not False:
                    comm = reply.get("commission") or {}
                    outer.harness.plant.update_stage7_meta(comm)
                    with outer.harness.plant.lock:
                        wrench = dict(outer.harness.plant.last_wrench)
                        slide_mm = outer.harness.plant.twin.slide_compression_mm()
                    reply = dict(reply)
                    reply["stage7"] = {
                        "impedance": {
                            "contactForceN": [round(float(v), 3) for v in wrench["force_n"]],
                            "contactForceMagN": round(float(wrench["force_mag_n"]), 3),
                            "slideCompressionMm": round(float(slide_mm), 3),
                        },
                        "plant": outer.harness.plant.safety_summary(),
                    }
                return self._send(200, reply)

        self.server = loopback_http.Server((host, port), Handler)
        self.server.daemon_threads = True
        self.port = int(self.server.server_address[1])
        self.url = f"http://{host}:{self.port}/rpc"
        self._thread = threading.Thread(
            target=self.server.serve_forever, kwargs={"poll_interval": 0.05}, name="stage7-rpc-http", daemon=True
        )
        self._thread.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()


# ---- End-to-end C++ Stage 7 Controller + MuJoCo Plant Harness -----------------------------------------------------

class Stage7ControllerHarness:
    """Manages the unmodified compiled Stage 7 C++ controller attached to a `MujocoAdraPlant`.

    Handles out-of-tree compilation, config/calibration sealing, PTY launch, operator TCP lease renewal,
    native Unix-socket RPCs, raw UTRC TCP commands (`0x21` enable, `0x44` TCP offset, `0x45` payload,
    `0x30` movej, `0x25` status/stop), optional HTTP native-RPC bridge for `jog_server.py`, and clean shutdown.
    """

    def __init__(self, plant: MujocoAdraPlant, *, server_dir=None, build_dir: str = DEFAULT_BUILD_DIR,
                 aux_tgpio=None, aux_cgpio=None,
                 period_ns: int = 2_500_000, bind_address: str = "127.0.0.1", allowed_peers=None,
                 command_port: int = 0, status_10hz_port: int = 0, status_100hz_port: int = 0,
                 config_10hz_port: int = 0, k_coul=STAGE7_DEFAULT_K_COUL, cogging_ff_scale: float = 0.85,
                 table_z_min_mm: float = 0.0, collision_sens: int = 0, collision_action: str = "log-only",
                 preload_sealed_payload: bool = False, payload_source: str = "cad-scale-verified",
                 http_rpc_port=None):
        self.plant = plant
        self.aux_tgpio = aux_tgpio
        self.aux_cgpio = aux_cgpio
        self.server_dir = find_umbratek_server_dir(server_dir)
        self.build_dir = build_dir
        self.period_ns = int(period_ns)
        self.bind_address = bind_address
        self.allowed_peers = allowed_peers
        self.command_port = int(command_port)
        self.status_10hz_port = int(status_10hz_port)
        self.status_100hz_port = int(status_100hz_port)
        self.config_10hz_port = int(config_10hz_port)
        self.k_coul = tuple(float(v) for v in k_coul)
        self.cogging_ff_scale = float(cogging_ff_scale)
        self.table_z_min_mm = float(table_z_min_mm)
        self.collision_sens = int(collision_sens)
        self.collision_action = str(collision_action)
        self.preload_sealed_payload = bool(preload_sealed_payload)
        self.payload_source = str(payload_source)
        self.http_rpc_port = http_rpc_port

        self._tmp = None
        self.binary = None
        self.runtime_dir = None
        self.endpoints = None
        self.cal_path = None
        self.cal_sha256 = None
        self.payload_path = None
        self.payload_sha256 = None
        self.proc = None
        self._lease_sock = None
        self._lease_stop = threading.Event()
        self._lease_thread = None
        self._rpc_lock = threading.Lock()
        self._cmd_sock = None
        self.http_bridge = None

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.stop()

    def start(self, timeout: float = 30.0):
        self.binary = ensure_stage7_binary(self.server_dir, self.build_dir)
        self._tmp = Path(tempfile.mkdtemp(prefix="stage7-contact-lab-"))
        self.cal_path, self.cal_sha256 = write_s8c_calibration_json(
            self._tmp / "utra6-1000-calibrated-v1-b2.json", self.plant.twin.physics
        )

        pay = self.plant.twin.scene.payload
        if self.preload_sealed_payload and pay is not None and float(pay.mass_kg) > 0.0:
            self.payload_path, self.payload_sha256 = write_stage7_sealed_payload_json(
                self._tmp / "preloaded-payload-sealed.json",
                self.cal_sha256,
                pay.mass_kg,
                pay.com_m,
                source=self.payload_source,
            )

        cfg_bytes, cfg_sha = make_stage7_config(
            self.plant,
            server_dir=self.server_dir,
            lock_path=self._tmp / "motor.lock",
            cal_path=self.cal_path,
            cal_sha256=self.cal_sha256,
            health_file=self._tmp / "health.json",
            payload_path=self.payload_path,
            payload_sha256=self.payload_sha256,
            aux_tgpio=self.aux_tgpio,
            aux_cgpio=self.aux_cgpio,
            period_ns=self.period_ns,
            bind_address=self.bind_address,
            allowed_peers=self.allowed_peers,
            command_port=self.command_port,
            status_10hz_port=self.status_10hz_port,
            status_100hz_port=self.status_100hz_port,
            config_10hz_port=self.config_10hz_port,
            k_coul=self.k_coul,
            cogging_ff_scale=self.cogging_ff_scale,
            table_z_min_mm=self.table_z_min_mm,
            collision_sens=self.collision_sens,
            collision_action=self.collision_action,
        )
        cfg_path = self._tmp / "stage7-config.json"
        cfg_path.write_bytes(cfg_bytes)
        self.runtime_dir = self._tmp / "rt"

        self.proc = subprocess.Popen(
            [
                str(self.binary), "serve", "--physical-stage7",
                "--config", str(cfg_path),
                "--config-sha256", cfg_sha,
                "--runtime-dir", str(self.runtime_dir),
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        ep_path = self.runtime_dir / "endpoints.json"
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if ep_path.is_file():
                try:
                    self.endpoints = json.loads(ep_path.read_text(encoding="utf-8"))
                    break
                except (OSError, ValueError):
                    pass
            if self.proc.poll() is not None:
                out, err = self.proc.communicate(timeout=5)
                raise RuntimeError(
                    f"Stage 7 C++ controller exited early rc={self.proc.returncode}: "
                    f"{err.decode('utf-8', 'replace')[-1500:]}"
                )
            time.sleep(0.02)
        if self.endpoints is None:
            self.stop()
            raise RuntimeError(f"Timed out waiting for Stage 7 endpoints.json in {self.runtime_dir}")

        self._wait_settled(timeout=12.0)
        self._start_tcp_lease()
        if self.http_rpc_port is not None:
            self.http_bridge = NativeRpcHttpBridge(self, host=self.bind_address, port=int(self.http_rpc_port))
        return self.endpoints

    @property
    def tcp_ports(self) -> dict:
        return dict(self.endpoints.get("tcp_bridge") or {})

    @property
    def native_socket_addr(self) -> str:
        native = self.endpoints["sockets"]["native"]
        return "\0" + native[1:] if native.startswith("@") else native

    def native_rpc(self, op: str, timeout: float = 8.0, **fields) -> dict:
        with self._rpc_lock:
            s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            s.settimeout(timeout)
            s.connect(self.native_socket_addr)
            try:
                req = {"schema": 1, "op": op}
                req.update(fields)
                s.sendall((json.dumps(req, separators=(",", ":")) + "\n").encode("utf-8"))
                buf = b""
                while b"\n" not in buf:
                    chunk = s.recv(32768)
                    if not chunk:
                        raise RuntimeError("Stage 7 native socket closed before reply")
                    buf += chunk
                return json.loads(buf.split(b"\n", 1)[0].decode("utf-8"))
            finally:
                s.close()

    def _wait_settled(self, timeout: float = 12.0):
        t0 = time.monotonic()
        last = None
        while time.monotonic() - t0 < timeout:
            last = self.native_rpc("commission_status").get("commission") or {}
            if last.get("settled") and last.get("phase") == "idle-inhibited":
                return last
            time.sleep(0.03)
        raise RuntimeError(f"Stage 7 controller did not settle in idle-inhibited: {last!r}")

    def _start_tcp_lease(self):
        """Acquire and renew the supervised-control TCP lease on a dedicated native Unix socket."""
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(5.0)
        s.connect(self.native_socket_addr)
        self._lease_sock = s

        def _sock_rpc(sock, payload):
            sock.sendall((json.dumps(payload, separators=(",", ":")) + "\n").encode("utf-8"))
            buf = b""
            while b"\n" not in buf:
                chunk = sock.recv(16384)
                if not chunk:
                    raise RuntimeError("lease socket closed")
                buf += chunk
            return json.loads(buf.split(b"\n", 1)[0].decode("utf-8"))

        rep = _sock_rpc(s, {
            "schema": 1, "op": "stage3b_tcp_grant",
            "enabled": True, "confirm_token": "CONFIRM TCP CONTROL ENABLE", "lease_ms": 500,
        })
        if not rep.get("ok"):
            raise RuntimeError(f"stage3b_tcp_grant refused: {rep!r}")

        self._lease_stop.clear()

        def _renew():
            while not self._lease_stop.wait(0.18):
                try:
                    _sock_rpc(s, {"schema": 1, "op": "commission_lease", "lease_ms": 500})
                except OSError:
                    break
                except Exception:
                    break

        self._lease_thread = threading.Thread(target=_renew, name="stage7-lease", daemon=True)
        self._lease_thread.start()

    # ---- Raw UTRC TCP client helpers (talking to the C++ controller's TCP bridge command_port) --------------------

    def _ensure_cmd_sock(self):
        if self._cmd_sock is None:
            port = int(self.endpoints["tcp_bridge"]["command_port"])
            s = socket.create_connection((self.bind_address, port), timeout=5.0)
            s.settimeout(5.0)
            self._cmd_sock = s
        return self._cmd_sock

    def close_cmd_sock(self):
        if self._cmd_sock is not None:
            try:
                self._cmd_sock.close()
            except OSError:
                pass
            self._cmd_sock = None

    def utrc_request(self, rw: int, cmd: int, payload: bytes = b"", timeout: float = 3.0):
        """Send one UTRC binary frame to the C++ Stage 7 TCP bridge command port; return `(state_bit, data)`."""
        s = self._ensure_cmd_sock()
        s.settimeout(timeout)
        frame = encode_adra_frame(0xAA, 0x55, cmd, payload, write=bool(rw), state=False)
        s.sendall(frame)
        buf = b""
        deadline = time.monotonic() + timeout
        while len(buf) < 3 or len(buf) < (buf[2] & 0x7F) + 5:
            left = deadline - time.monotonic()
            if left <= 0:
                raise TimeoutError(f"UTRC cmd 0x{cmd:02X} timed out")
            s.settimeout(left)
            chunk = s.recv(512)
            if not chunk:
                raise ConnectionError("UTRC command socket closed")
            buf += chunk
        total = (buf[2] & 0x7F) + 5
        dec = decode_adra_frame(buf[:total])
        if dec is None or dec["cmd"] != (cmd & 0x7F):
            raise RuntimeError(f"Malformed UTRC reply for cmd 0x{cmd:02X}: {buf[:total].hex()}")
        return int(dec["state"]), dec["data"]

    def open_sdk_client(self):
        """Open a real `ut_sdk_python` `_ArmApiBase` TCP client against this controller's `command_port`."""
        self.close_cmd_sock()
        sdk_root = str(Path(repo.SDK))
        if sdk_root not in sys.path:
            sys.path.insert(0, sdk_root)
        from base.arm_api_base import _ArmApiBase
        from common.socket_tcp import SocketTcp

        port = int(self.endpoints["tcp_bridge"]["command_port"])
        sock = SocketTcp(self.bind_address, port)
        if sock.is_error() != 0:
            raise RuntimeError(f"SocketTcp failed for {self.bind_address}:{port}")

        class _PortUtraApiTcp(_ArmApiBase):
            def __init__(self, fp):
                self.socket_fp = fp
                _ArmApiBase.__init__(self, fp)

            def close(self):
                try:
                    self.socket_fp.close()
                except Exception:
                    pass

        return _PortUtraApiTcp(sock)

    def set_motion_enable(self, enable: bool) -> int:
        st, _ = self.utrc_request(1, 0x21, bytes([8, 1 if enable else 0]))
        return st

    def set_motion_mode(self, mode: int) -> int:
        st, data = self.utrc_request(1, 0x20, bytes([int(mode)]))
        if st != 0:
            return -4
        if len(data) != 0:
            return -5
        return 0

    def set_motion_status(self, status: int) -> int:
        st, _ = self.utrc_request(1, 0x25, bytes([int(status)]))
        return st

    def set_tcp_offset_mm_rad(self, pose6) -> int:
        """UTRC 0x44 TCP_OFFSET: 6 big-endian floats `[x_mm, y_mm, z_mm, rx_rad, ry_rad, rz_rad]`."""
        st, _ = self.utrc_request(1, 0x44, struct.pack(">6f", *[float(v) for v in pose6]))
        return st

    def set_tcp_load_raw_0x45(self, mass_kg: float, com_mm) -> int:
        """UTRC 0x45 LOAD_PARAM: raw unverified payload `[mass_kg, cx_mm, cy_mm, cz_mm]` (4 BE floats)."""
        st, _ = self.utrc_request(
            1, 0x45, struct.pack(">4f", float(mass_kg), float(com_mm[0]), float(com_mm[1]), float(com_mm[2]))
        )
        return st

    def move_line_mm_rad(self, pose6, speed_mm_s: float = 40.0, acc_mm_s2: float = 120.0) -> int:
        """UTRC 0x30 MOVET_LINE: 6 pose floats (mm, rad) + speed + acc + t=0."""
        payload = struct.pack(">9f", *[float(v) for v in pose6], float(speed_mm_s), float(acc_mm_s2), 0.0)
        st, _ = self.utrc_request(1, 0x30, payload)
        return st

    def move_joint_rad(self, q_rad, speed_rad_s: float = 0.4, acc_rad_s2: float = 1.2) -> int:
        """UTRC 0x38 MOVEJ_P2P: 6 joint floats (rad) + speed + acc + t=0."""
        payload = struct.pack(">9f", *[float(v) for v in q_rad], float(speed_rad_s), float(acc_rad_s2), 0.0)
        st, _ = self.utrc_request(1, 0x38, payload)
        return st

    def status(self) -> dict:
        rep = self.native_rpc("stage4a_status")
        if isinstance(rep, dict) and isinstance(rep.get("commission"), dict):
            self.plant.update_stage7_meta(rep["commission"])
        return rep

    def wait_armed_idle(self, timeout: float = 20.0) -> dict:
        t0 = time.monotonic()
        last = None
        while time.monotonic() - t0 < timeout:
            last = self.status()
            comm = last.get("commission") or {}
            s4 = last.get("stage4a") or {}
            if comm.get("phase") == "armed-hold" and comm.get("settled") and s4.get("queue_depth", 0) == 0:
                return last
            if comm.get("phase") == "latched-fault":
                raise RuntimeError(f"Stage 7 controller entered latched-fault: {comm!r}")
            time.sleep(0.03)
        raise RuntimeError(f"Timed out waiting for armed-hold with empty queue; last={last!r}")

    def wait_phase(self, want_phase: str, timeout: float = 12.0) -> dict:
        t0 = time.monotonic()
        last = None
        while time.monotonic() - t0 < timeout:
            last = self.status().get("commission") or {}
            if last.get("phase") == want_phase:
                return last
            time.sleep(0.03)
        raise RuntimeError(f"Timed out waiting for phase {want_phase!r}; last={last!r}")

    def stop(self):
        if self.http_bridge is not None:
            try:
                self.http_bridge.close()
            except Exception:
                pass
            self.http_bridge = None
        self.close_cmd_sock()
        self._lease_stop.set()
        if self._lease_thread is not None:
            self._lease_thread.join(timeout=2.0)
            self._lease_thread = None
        if self._lease_sock is not None:
            try:
                self._lease_sock.sendall(
                    (json.dumps({"schema": 1, "op": "stage3b_tcp_grant", "enabled": False}) + "\n").encode("utf-8")
                )
            except OSError:
                pass
            try:
                self._lease_sock.close()
            except OSError:
                pass
            self._lease_sock = None
        if self.proc is not None:
            if self.proc.poll() is None:
                self.proc.send_signal(signal.SIGTERM)
                try:
                    self.proc.communicate(timeout=12)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    self.proc.communicate(timeout=5)
            else:
                try:
                    self.proc.communicate(timeout=3)
                except Exception:
                    pass
            self.proc = None
        if self._tmp is not None and self._tmp.exists():
            shutil.rmtree(self._tmp, ignore_errors=True)
            self._tmp = None
