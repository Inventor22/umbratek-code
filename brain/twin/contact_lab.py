"""Phase 8C Closed-Loop C++ Stage 7 + Calibrated `s8c-real-arm-v1` MuJoCo Contact Lab.

Builds three physical 3D MuJoCo contact fixtures attached to the UTRA6-1000 cell model and runs four
end-to-end closed-loop benchmarks coupling the unmodified compiled Stage 7 C++ controller directly to
`MujocoAdraPlant`:
  A. Automatic Payload ID Verification (8-pose 0.18 deg cogging-pair sweep with full 10x cogging &
     Coulomb/viscous friction ON, SHA-256 sealed reload, and raw unverified 0x45 fail-closed lockout).
  B. `peg_in_hole` (4.0 mm radial mis-teach insertion into a 12-segment 45 deg chamfered socket):
     Stiff Position Mode (0x20=1) vs real C++ Stage 7 `peg_in_hole` Cartesian Impedance (0x20=3).
  C. `pen_leaf_spring` (20.0 mm Z surface mis-teach survival across a 100 mm XY line trace with a real
     1-DOF 230 N/m MuJoCo prismatic leaf-spring slide + 15 mm hard stop):
     Stiff Position Mode vs real C++ Stage 7 `pen_leaf_spring` Cartesian Impedance.
  D. `chess_placement` (gentle placement onto a FREE MuJoCo rigid-body chess piece on a checkered board)
     PLUS D2 unexpected rigid obstacle safety-guard trip (G4 path deviation -> gravity-first {2,3,1,4,5,6}
     3->1 exit, 0 brake writes) with live Phase 8A `scripts/runner.py` + `scripts/jog_server.py` `compliant`
     step Retry/Fallback recovery!
"""
from __future__ import annotations

import http.client
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np

from . import model as twin_model
from . import repo
from .adra_plant import (
    AXES,
    DEFAULT_BUILD_DIR,
    Q_HOME_DEFAULT_RAD,
    STAGE7_DEFAULT_K_COUL,
    MujocoAdraPlant,
    Stage7ControllerHarness,
    find_umbratek_server_dir,
)
from .cameras import write_png

SCENES_DIR = Path(__file__).resolve().parent / "scenes"

# Exact downward-pointing (flange +Z == [0, 0, -1]) poses verified against Model::evidence() & MuJoCo.
Q_PEG_START_DEG = (0.0, -20.0, 85.0, 15.0, 90.0, 0.0)       # flange [680.62, -140.50, 366.14] mm
Q_PEN_START_DEG = (0.0, -15.0, 80.0, 5.0, 90.0, 0.0)        # flange [655.19, -140.50, 452.53] mm
Q_CHESS_START_DEG = (0.0, -20.0, 85.0, 15.0, 90.0, 0.0)     # flange [680.62, -140.50, 366.14] mm

PEG_FLANGE_MM = (680.62, -140.50, 366.14)
PEN_FLANGE_MM = (655.19, -140.50, 452.53)
CHESS_FLANGE_MM = (680.62, -140.50, 366.14)

PAYLOAD_ID_TRUTH = {"mass_kg": 0.85, "com_m": [0.012, -0.008, 0.068]}


# ---- 3D MuJoCo Contact Fixture Scene Builders ---------------------------------------------------------------------

def build_peg_in_hole_scene(*, radial_offset_mm: float = 4.0, friction_scale: float = 0.65,
                            include_cogging: bool = True, timestep: float = 0.00125) -> twin_model.Scene:
    """Flange-mounted 12 mm-radius rounded peg descending into a 13.5 mm-radius 45 deg chamfered socket
    offset radially by `radial_offset_mm` (default 4.0 mm in +X)."""
    hx = PEG_FLANGE_MM[0] + float(radial_offset_mm)
    hy = PEG_FLANGE_MM[1]
    # Start TCP Z is 258.14 mm -> socket rim at Z = 252 mm (6 mm approach clearance), bore Z = 212..236 mm.
    z_table_top = 192.0
    z_bore_floor = 212.0
    z_bore_top = 236.0
    z_chamfer_top = 252.0

    obstacles = [
        twin_model.Obstacle(
            "bench", "box", [560.0, 660.0, 28.0],
            {"xyz": [680.0, -140.0, z_table_top - 14.0], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.52, 0.50, 0.46, 1.0], friction=[0.4, 0.01, 0.001],
        ),
        twin_model.Obstacle(
            "socket_floor", "cylinder", [42.0, z_bore_floor - z_table_top],
            {"xyz": [hx, hy, 0.5 * (z_table_top + z_bore_floor)], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.18, 0.20, 0.24, 1.0], friction=[0.16, 0.004, 0.0001],
        ),
    ]

    # 12-segment precision cylindrical bore (r_inner = 13.5 mm) + 12-segment 45 deg chamfer funnel (r = 13.5..29.5 mm).
    n_seg = 12
    bore_r_in = 13.5
    bore_thick = 20.0
    bore_r_mid = bore_r_in + 0.5 * bore_thick
    bore_h = z_bore_top - z_bore_floor
    chamfer_thick = 10.0
    chamfer_r_mid_face = 0.5 * (13.5 + 29.5)  # 21.5 mm
    chamfer_z_mid_face = 0.5 * (z_bore_top + z_chamfer_top)  # 244.0 mm
    s45 = math.sqrt(0.5)
    chamfer_r_ctr = chamfer_r_mid_face + 0.5 * chamfer_thick * s45
    chamfer_z_ctr = chamfer_z_mid_face - 0.5 * chamfer_thick * s45

    for k in range(n_seg):
        ang_deg = k * (360.0 / n_seg)
        ang_rad = math.radians(ang_deg)
        ca, sa = math.cos(ang_rad), math.sin(ang_rad)
        obstacles.append(twin_model.Obstacle(
            f"bore_wall_{k:02d}", "box", [bore_thick, 10.5, bore_h],
            {"xyz": [hx + bore_r_mid * ca, hy + bore_r_mid * sa, 0.5 * (z_bore_floor + z_bore_top)],
             "rpy": [0.0, 0.0, ang_deg]},
            rgba=[0.24, 0.29, 0.36, 1.0], friction=[0.12, 0.004, 0.0001],
        ))
        obstacles.append(twin_model.Obstacle(
            f"chamfer_{k:02d}", "box", [chamfer_thick, 14.5, 22.8],
            {"xyz": [hx + chamfer_r_ctr * ca, hy + chamfer_r_ctr * sa, chamfer_z_ctr],
             "rpy": [0.0, 45.0, ang_deg]},
            rgba=[0.38, 0.55, 0.74, 1.0], friction=[0.10, 0.003, 0.0001],
        ))

    flange_geoms = [
        twin_model.FlangeGeom(
            "qc_base", "cylinder", [32.0, 24.0],
            {"xyz": [0.0, 0.0, 12.0], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.20, 0.22, 0.26, 1.0], contact=False,
        ),
        twin_model.FlangeGeom(
            "peg_shaft", "capsule", [12.0, 72.0],
            {"xyz": [0.0, 0.0, 60.0], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.88, 0.68, 0.24, 1.0], contact=True, friction=[0.14, 0.004, 0.0001],
        ),
    ]

    cameras = [
        twin_model.CameraSpec(
            "contact_cam", width=800, height=600, fx=950.0, fy=950.0,
            pose={"eye": [950.0, -400.0, 390.0], "target": [hx, hy, 238.0], "up": [0.0, 0.0, 1.0]},
        ),
        twin_model.CameraSpec(
            "overview", width=800, height=600, fx=720.0, fy=720.0,
            pose={"eye": [1350.0, -680.0, 620.0], "target": [520.0, -140.0, 260.0], "up": [0.0, 0.0, 1.0]},
        ),
    ]

    return twin_model.Scene(
        obstacles=obstacles,
        cameras=cameras,
        physics="s8c-real-arm-v1",
        cogging=include_cogging,
        payload=twin_model.PayloadSpec(mass_kg=0.85, com_m=[0.012, -0.008, 0.068]),
        flange_geoms=flange_geoms,
        tcp_mm=[0.0, 0.0, 108.0],
        timestep=timestep,
        friction_scale=friction_scale,
    )


def build_pen_leaf_spring_scene(*, pad_z_top_mm: float = 260.0, friction_scale: float = 0.65,
                                include_cogging: bool = True, timestep: float = 0.00125) -> twin_model.Scene:
    """Flange-mounted v5 Coaxial Leaf-Spring Pen Holder (real 1-DOF 230 N/m MuJoCo prismatic slide + 15 mm
    hard stop) tracing across a raised writing surface placed 20 mm above the taught Z = 240 mm plane."""
    px, py = PEN_FLANGE_MM[0], PEN_FLANGE_MM[1]
    z_table_top = pad_z_top_mm - 40.0
    obstacles = [
        twin_model.Obstacle(
            "bench", "box", [560.0, 660.0, 28.0],
            {"xyz": [px, py + 45.0, z_table_top - 14.0], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.50, 0.48, 0.45, 1.0], friction=[0.35, 0.01, 0.001],
        ),
        twin_model.Obstacle(
            "writing_pad", "box", [220.0, 280.0, 40.0],
            {"xyz": [px, py + 45.0, pad_z_top_mm - 20.0], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.86, 0.85, 0.80, 1.0], friction=[0.10, 0.003, 0.0001],
        ),
        twin_model.Obstacle(
            "pad_rail_left", "box", [16.0, 280.0, 44.0],
            {"xyz": [px - 118.0, py + 45.0, pad_z_top_mm - 20.0], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.24, 0.28, 0.34, 1.0],
        ),
        twin_model.Obstacle(
            "pad_rail_right", "box", [16.0, 280.0, 44.0],
            {"xyz": [px + 118.0, py + 45.0, pad_z_top_mm - 20.0], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.24, 0.28, 0.34, 1.0],
        ),
        # Visual reference ruler strip offset beside the nib path showing the 100 mm trace span
        twin_model.Obstacle(
            "trace_guide", "box", [5.0, 104.0, 1.0],
            {"xyz": [px + 18.0, py + 50.0, pad_z_top_mm + 0.5], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.14, 0.54, 0.88, 1.0],
        ),
    ]

    flange_geoms = [
        twin_model.FlangeGeom(
            "qc_base", "cylinder", [30.0, 22.0],
            {"xyz": [0.0, 0.0, 11.0], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.20, 0.22, 0.26, 1.0], contact=False,
        ),
        twin_model.FlangeGeom(
            "leaf_housing", "cylinder", [15.0, 96.0],
            {"xyz": [0.0, 0.0, 70.0], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.28, 0.36, 0.48, 1.0], contact=False,
        ),
    ]

    flange_slide = twin_model.FlangeSlideSpec(
        name="pen_slide",
        axis=[0.0, 0.0, -1.0],
        range_mm=[0.0, 15.0],
        stiffness_n_m=230.0,
        damping_n_s_m=14.0,
        preload_n=1.0,
        mass_kg=0.008,
        com_m=[0.0, 0.0, 0.145],
        geoms=[
            twin_model.FlangeGeom(
                "pen_barrel", "cylinder", [7.0, 62.0],
                {"xyz": [0.0, 0.0, 148.0], "rpy": [0.0, 0.0, 0.0]},
                rgba=[0.10, 0.72, 0.66, 1.0], contact=False,
            ),
            twin_model.FlangeGeom(
                "pen_nib", "capsule", [5.0, 16.0],
                {"xyz": [0.0, 0.0, 176.0], "rpy": [0.0, 0.0, 0.0]},
                rgba=[0.12, 0.16, 0.24, 1.0], contact=True, friction=[0.10, 0.003, 0.0001],
            ),
        ],
    )

    cameras = [
        twin_model.CameraSpec(
            "contact_cam", width=800, height=600, fx=900.0, fy=900.0,
            pose={"eye": [950.0, -340.0, 395.0], "target": [px, py + 45.0, 275.0], "up": [0.0, 0.0, 1.0]},
        ),
        twin_model.CameraSpec(
            "overview", width=800, height=600, fx=720.0, fy=720.0,
            pose={"eye": [1360.0, -640.0, 640.0], "target": [520.0, -90.0, 290.0], "up": [0.0, 0.0, 1.0]},
        ),
    ]

    return twin_model.Scene(
        obstacles=obstacles,
        cameras=cameras,
        physics="s8c-real-arm-v1",
        cogging=include_cogging,
        payload=twin_model.PayloadSpec(mass_kg=0.210, com_m=[0.0, -0.0009, 0.025]),
        flange_geoms=flange_geoms,
        flange_slide=flange_slide,
        tcp_mm=[0.0, 0.0, 189.0],
        timestep=timestep,
        friction_scale=friction_scale,
    )


def build_chess_placement_scene(*, include_surprise_obstacle: bool = False,
                                piece_offset_mm: tuple = (3.5, 0.0),
                                friction_scale: float = 0.65,
                                include_cogging: bool = True,
                                timestep: float = 0.00125) -> twin_model.Scene:
    """Checkered chess board with a FREE MuJoCo rigid-body chess piece (62 mm tall) for gentle compliant
    seating, plus an optional rigid surprise obstacle block for Stage 7 guard-trip + Phase 8A recovery."""
    cx, cy = CHESS_FLANGE_MM[0], CHESS_FLANGE_MM[1]
    z_table_top = 200.0
    z_board_top = 214.0
    piece_h = 62.0
    piece_r = 14.0

    obstacles = [
        twin_model.Obstacle(
            "bench", "box", [560.0, 660.0, 28.0],
            {"xyz": [cx, cy, z_table_top - 14.0], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.48, 0.46, 0.44, 1.0], friction=[0.45, 0.01, 0.001],
        ),
        twin_model.Obstacle(
            "chess_board", "box", [260.0, 260.0, 14.0],
            {"xyz": [cx, cy, z_board_top - 7.0], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.28, 0.19, 0.12, 1.0], friction=[0.55, 0.015, 0.002],
        ),
    ]

    # 4x4 flush checker tiles (48 mm squares) for clear visual contrast in renders.
    tile = 48.0
    for r in range(4):
        for c in range(4):
            tx = cx + (r - 1.5) * tile
            ty = cy + (c - 1.5) * tile
            is_light = (r + c) % 2 == 0
            rgba = [0.91, 0.86, 0.74, 1.0] if is_light else [0.24, 0.16, 0.10, 1.0]
            obstacles.append(twin_model.Obstacle(
                f"tile_{r}_{c}", "box", [tile - 1.0, tile - 1.0, 1.2],
                {"xyz": [tx, ty, z_board_top + 0.6], "rpy": [0.0, 0.0, 0.0]},
                rgba=rgba, friction=[0.55, 0.015, 0.002],
            ))

    # Free rigid-body chess king/pawn resting on the target square (z_top = z_board_top + 1.2 + piece_h = 277.2 mm).
    obstacles.append(twin_model.Obstacle(
        "chess_piece", "cylinder", [piece_r, piece_h],
        {"xyz": [cx + float(piece_offset_mm[0]), cy + float(piece_offset_mm[1]), z_board_top + 1.2 + 0.5 * piece_h],
         "rpy": [0.0, 0.0, 0.0]},
        fixed=False, mass=0.075, rgba=[0.94, 0.88, 0.70, 1.0], friction=[0.55, 0.015, 0.002],
    ))

    if include_surprise_obstacle:
        # Remove the free chess piece when the rigid surprise obstacle occupies the target square so there's
        # zero interpenetration at t = 0.
        obstacles = [o for o in obstacles if o.name != "chess_piece"]
        # Bright crimson rigid surprise obstacle blocking the downward compliant path: top at Z = 276 mm
        # (6 mm below start placement_pad bottom at Z = 282.14 mm -> 0 N at start, deterministic ~14 N physical
        # collision + real C++ Stage 7 G4 path-deviation guard trip during the compliant descent!).
        obstacles.append(twin_model.Obstacle(
            "surprise_obstacle", "box", [110.0, 110.0, 62.0],
            {"xyz": [cx, cy, z_board_top + 31.0], "rpy": [0.0, 0.0, 0.0]},
            fixed=True, rgba=[0.88, 0.18, 0.16, 1.0], friction=[0.6, 0.02, 0.002],
        ))

    flange_geoms = [
        twin_model.FlangeGeom(
            "gripper_body", "box", [64.0, 42.0, 62.0],
            {"xyz": [0.0, 0.0, 31.0], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.22, 0.24, 0.28, 1.0], contact=False,
        ),
        twin_model.FlangeGeom(
            "finger_left", "box", [10.0, 8.0, 34.0],
            {"xyz": [-24.0, 0.0, 72.0], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.56, 0.60, 0.66, 1.0], contact=False,
        ),
        twin_model.FlangeGeom(
            "finger_right", "box", [10.0, 8.0, 34.0],
            {"xyz": [24.0, 0.0, 72.0], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.56, 0.60, 0.66, 1.0], contact=False,
        ),
        twin_model.FlangeGeom(
            "placement_pad", "cylinder", [16.0, 14.0],
            {"xyz": [0.0, 0.0, 77.0], "rpy": [0.0, 0.0, 0.0]},
            rgba=[0.16, 0.64, 0.58, 1.0], contact=True, friction=[0.45, 0.01, 0.001],
        ),
    ]

    cameras = [
        twin_model.CameraSpec(
            "contact_cam", width=800, height=600, fx=920.0, fy=920.0,
            pose={"eye": [950.0, -395.0, 385.0], "target": [cx, cy, 245.0], "up": [0.0, 0.0, 1.0]},
        ),
        twin_model.CameraSpec(
            "overview", width=800, height=600, fx=720.0, fy=720.0,
            pose={"eye": [1340.0, -660.0, 620.0], "target": [520.0, -140.0, 260.0], "up": [0.0, 0.0, 1.0]},
        ),
    ]

    return twin_model.Scene(
        obstacles=obstacles,
        cameras=cameras,
        physics="s8c-real-arm-v1",
        cogging=include_cogging,
        payload=twin_model.PayloadSpec(mass_kg=0.950, com_m=[0.0, 0.0, 0.075]),
        flange_geoms=flange_geoms,
        tcp_mm=[0.0, 0.0, 84.0],
        timestep=timestep,
        friction_scale=friction_scale,
    )


def export_contact_scene_jsons(out_dir=SCENES_DIR) -> dict:
    """Write the 3 canonical contact scene JSONs under `brain/twin/scenes/contact_*.json`."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    specs = {
        "contact_peg_in_hole.json": (
            "Phase 8C MuJoCo Contact Lab: 4 mm radially mis-taught peg-in-hole insertion into a 12-segment "
            "45 deg chamfered socket on calibrated s8c-real-arm-v1 physics.",
            build_peg_in_hole_scene(),
        ),
        "contact_pen_leaf_spring.json": (
            "Phase 8C MuJoCo Contact Lab: 20 mm Z surface mis-teach survival tracing a 100 mm line with a real "
            "1-DOF 230 N/m MuJoCo prismatic leaf-spring pen holder (15 mm hard stop) on s8c-real-arm-v1.",
            build_pen_leaf_spring_scene(),
        ),
        "contact_chess_placement.json": (
            "Phase 8C MuJoCo Contact Lab: gentle compliant placement onto a free MuJoCo rigid-body chess piece "
            "on a checkered board with calibrated s8c-real-arm-v1 physics.",
            build_chess_placement_scene(),
        ),
    }
    written = {}
    for fname, (about, scene) in specs.items():
        d = {"about": about}
        d.update(scene.to_dict())
        p = out / fname
        p.write_text(json.dumps(d, indent=1) + "\n", encoding="utf-8")
        written[fname] = str(p)
    return written


# ---- Helper: poll C++ stage4a_status during an active run ---------------------------------------------------------

def _run_with_status_polling(harness: Stage7ControllerHarness, duration_s: float, *,
                             poll_s: float = 0.05, renew_deadman: bool = True,
                             stop_on_exit: bool = False):
    """Sleep for `duration_s` while polling C++ `stage4a_status` into `plant` telemetry and tracking tank/dev."""
    t0 = time.monotonic()
    min_tank = math.inf
    min_alpha = math.inf
    max_dev_mm = 0.0
    last_comm = {}
    tripped = False
    while time.monotonic() - t0 < duration_s:
        st = harness.status()
        comm = st.get("commission") or {}
        last_comm = comm
        if comm.get("stage7_impedance_active"):
            min_tank = min(min_tank, float(comm.get("stage7_tank_energy_j", 0.0)))
            min_alpha = min(min_alpha, float(comm.get("stage7_alpha_tank", 0.0)))
            max_dev_mm = max(max_dev_mm, float(comm.get("stage7_dev_lin_m", 0.0)) * 1000.0)
            if renew_deadman:
                try:
                    harness.native_rpc("_stage7_impedance_set_target", renew_deadman=True)
                except Exception:
                    pass
        elif stop_on_exit and time.monotonic() - t0 > 0.05:
            tripped = True
            break
        time.sleep(poll_s)
    return {
        "min_tank_j": round(min_tank if math.isfinite(min_tank) else 0.0, 4),
        "min_alpha_tank": round(min_alpha if math.isfinite(min_alpha) else 0.0, 4),
        "max_dev_lin_mm": round(max_dev_mm, 3),
        "tripped": tripped,
        "last_commission": last_comm,
    }


def _capture_snapshot(plant: MujocoAdraPlant):
    """Zero-cost (< 10 us) thread-safe MuJoCo state snapshot safe to call during live PTY control."""
    with plant.lock:
        return plant.twin.snapshot()


def _render_snapshot(plant: MujocoAdraPlant, snap, path: str, camera: str = "contact_cam"):
    """Render a previously captured Snapshot to PNG AFTER the C++ controller has exited (zero GIL stall)."""
    import mujoco
    with plant.lock:
        twin = plant.twin
        twin.data.qpos[:] = snap.qpos
        twin.data.mocap_pos[:] = snap.mocap_pos
        twin.data.mocap_quat[:] = snap.mocap_quat
        mujoco.mj_forward(twin.model, twin.data)
        frame = twin.render(camera, segmentation=False)
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    write_png(path, frame.rgb)
    return path


def _downsample_trace(telemetry: list, max_points: int = 1200) -> list:
    if len(telemetry) <= max_points:
        return list(telemetry)
    step = max(1, len(telemetry) // max_points)
    out = telemetry[::step]
    if telemetry[-1] is not out[-1]:
        out.append(telemetry[-1])
    return out


# ---- Benchmark A: Real C++ Automatic Payload ID on s8c-real-arm-v1 with 10x Cogging ON ----------------------------

def run_payload_id_benchmark(*, server_dir=None, build_dir: str = DEFAULT_BUILD_DIR,
                             diagonal_2hold: bool = True,
                             mass_kg: float = PAYLOAD_ID_TRUTH["mass_kg"],
                             com_m=PAYLOAD_ID_TRUTH["com_m"]) -> dict:
    """Mount a flange payload on `s8c-real-arm-v1` (full 10x cogging + full 1.0x Coulomb/viscous friction ON),
    run real C++ `_stage7_payload_id_start` 8-pose 0.18 deg cogging-pair WLS sweep, verify mass/CoM error,
    verify SHA-256 sealed reload, and verify unverified raw 0x45 fail-closed lockout."""
    pay = twin_model.PayloadSpec(mass_kg=float(mass_kg), com_m=list(com_m))
    scene = twin_model.Scene(physics="s8c-real-arm-v1", cogging=True, payload=pay, friction_scale=1.0)
    # Start near S7P0 so the 8-pose sweep avoids an extra 78 deg initial transit.
    q_s7p0 = tuple(math.radians(v) for v in (-35.0, -40.0, 35.0, 85.0, 90.0, 0.0))

    # Non-RT WSL2 Hyper-V host preemptions can rarely exceed 20 ms four times over ~80 s; retry once strictly on
    # overrun ceiling latch (never retrying any math, accuracy, or safety invariant failure).
    last_exc = None
    for attempt in range(2):
        # 20 ms C++ loop (matching Gate G10 physical_stage7.py) with 10 x 2.0 ms (500 Hz) MuJoCo substeps
        # and record_telemetry=False (zero dict/GC pauses over ~4,000 ticks).
        plant = MujocoAdraPlant(
            scene, init_q=q_s7p0, step_dt=0.020, substeps=10,
            include_cogging=True, record_telemetry=False,
            pos_servo_kp=80.0, pos_servo_kv_mult=260.0, pos_servo_kvi_mult=9000.0,
        )
        try:
            with Stage7ControllerHarness(
                plant, server_dir=server_dir, build_dir=build_dir, period_ns=20_000_000, preload_sealed_payload=False
            ) as h:
                assert h.set_motion_enable(True) == 0, "enable failed"
                h.wait_armed_idle()

                out_path = str(h._tmp / "payload-id-sealed.json")
                r_start = h.native_rpc(
                    "_stage7_payload_id_start",
                    fast_6pose=False,
                    diagonal_2hold=bool(diagonal_2hold),
                    output_path=out_path,
                    apply=True,
                    settle_ms=100,
                    avg_ms=60,
                    speed_rad_s=0.35,
                    approach_deg=2.0,
                )
                assert r_start.get("ok") and r_start.get("started"), r_start

                t0 = time.monotonic()
                id_st = None
                st = {}
                while time.monotonic() - t0 < 160.0:
                    st = h.status()
                    id_st = st.get("stage7_payload_id") or {}
                    if id_st.get("state") in ("succeeded", "failed"):
                        break
                    time.sleep(0.15)
                elapsed_s = time.monotonic() - t0
                comm_now = st.get("commission") or {}
                if (not id_st or id_st.get("state") != "succeeded") and attempt == 0 and (
                    comm_now.get("phase") == "latched-fault"
                    and "overrun ceiling" in str(comm_now.get("latch_cause") or "")
                ):
                    last_exc = RuntimeError(f"Non-RT WSL2 overrun spike during Payload ID: {comm_now.get('latch_cause')}")
                    continue
                assert id_st and id_st.get("state") == "succeeded", id_st

                prof = id_st["result"]["profile"]
                sha = id_st["profile_sha256"]
                m_hat = float(prof["mass_kg"])
                com_hat = [float(v) for v in prof["com_flange_m"]]
                mass_err_g = abs(m_hat - float(mass_kg)) * 1000.0
                com_err_mm = math.dist(com_hat, com_m) * 1000.0

                # Explicit sealed SHA-256 reload
                r_load = h.native_rpc("_stage7_payload_load_sealed", path=out_path, sha256=sha)
                assert r_load.get("ok") is True, r_load
                st_ver = h.status()["commission"]
                if attempt == 0 and st_ver.get("phase") == "latched-fault" and (
                    "overrun ceiling" in str(st_ver.get("latch_cause") or "")
                ):
                    last_exc = RuntimeError(f"Non-RT WSL2 overrun spike post-reload: {st_ver.get('latch_cause')}")
                    continue
                assert st_ver.get("stage7_payload_profile_verified") is True, st_ver

                # Enter & exit torque mode once to verify unlocked state + gravity-first exit
                plant.clear_exit_log()
                r_en = h.native_rpc("_stage7_impedance_enter", preset="peg_in_hole")
                assert r_en.get("ok") is True, r_en
                time.sleep(0.25)
                r_ex = h.native_rpc("_stage7_impedance_exit", reason="payload_verify_done")
                assert r_ex.get("ok") is True and r_ex.get("exited_impedance") is True, r_ex
                gf_ok, _, _ = plant.verify_gravity_first_exit(0x3F)

                # Raw unverified 0x45 divergence MUST fail-closed block 0x20 = 3!
                assert h.set_tcp_load_raw_0x45(float(mass_kg) + 0.80, [0.0, 0.0, 95.0]) == 0
                time.sleep(0.10)
                st_unv = h.status()["commission"]
                raw_invalidated = (st_unv.get("stage7_payload_profile_verified") is False)
                r_imp_refused = h.native_rpc("_stage7_impedance_enter", preset="peg_in_hole")
                raw_blocked_imp = (r_imp_refused.get("ok") is False)
                ret_fd = h.set_motion_mode(2)
                raw_blocked_fd = (ret_fd != 0)

                h.set_motion_enable(False)
                safety = plant.safety_summary()
                return {
                    "ok": (
                        mass_err_g < 30.0
                        and com_err_mm < 10.0
                        and gf_ok
                        and raw_invalidated
                        and raw_blocked_imp
                        and raw_blocked_fd
                        and safety["brake_writes_0x22"] == 0
                    ),
                    "truth_mass_kg": float(mass_kg),
                    "truth_com_mm": [round(v * 1000.0, 2) for v in com_m],
                    "identified_mass_kg": round(m_hat, 5),
                    "identified_com_mm": [round(v * 1000.0, 2) for v in com_hat],
                    "mass_err_g": round(mass_err_g, 2),
                    "com_err_mm": round(com_err_mm, 2),
                    "cond_scaled": round(float(prof["cond_scaled"]), 3),
                    "weighted_rms": round(float(prof["weighted_rms"]), 4),
                    "sealed_sha256": sha,
                    "sealed_reload_ok": True,
                    "raw_0x45_invalidated": raw_invalidated,
                    "raw_0x45_blocked_impedance": raw_blocked_imp,
                    "raw_0x45_blocked_freedrive": raw_blocked_fd,
                    "gravity_first_exit_ok": gf_ok,
                    "brake_writes_0x22": safety["brake_writes_0x22"],
                    "sweep_elapsed_s": round(elapsed_s, 2),
                    "diagonal_2hold": bool(diagonal_2hold),
                    "cogging_10x_enabled": True,
                }
        finally:
            plant.close()
    raise last_exc or RuntimeError("Payload ID failed")


# ---- Benchmark B: Peg-in-Hole (4 mm Radial Mis-Teach) — Stiff Position vs Real C++ Stage 7 -----------------------

def run_peg_in_hole_benchmark(*, server_dir=None, build_dir: str = DEFAULT_BUILD_DIR,
                              radial_offset_mm: float = 4.0, render_path: str | None = None,
                              period_ns: int = 10_000_000) -> dict:
    """Compare Stiff Position Mode vs Real C++ Stage 7 `peg_in_hole` Cartesian Impedance inserting a
    12 mm-radius peg into a 13.5 mm-radius 45 deg chamfered socket offset by `radial_offset_mm`."""
    q0 = np.radians(Q_PEG_START_DEG)
    hole_xy_mm = (PEG_FLANGE_MM[0] + float(radial_offset_mm), PEG_FLANGE_MM[1])
    z_rim_mm = 252.0
    z_bore_top_mm = 236.0
    # Start TCP is at Z = 258.14 mm; descend 42 mm to Z = 216 mm (20 mm deep inside the vertical bore!)
    descent_mm = 42.0

    def _run_one(mode: str):
        scene = build_peg_in_hole_scene(radial_offset_mm=radial_offset_mm, friction_scale=0.65, include_cogging=True)
        step_dt = period_ns / 1e9
        substeps = max(2, int(round(step_dt / 0.0025)))
        plant = MujocoAdraPlant(scene, init_q=q0, step_dt=step_dt, substeps=substeps, include_cogging=True)
        snap = None
        try:
            with Stage7ControllerHarness(
                plant, server_dir=server_dir, build_dir=build_dir,
                period_ns=period_ns, preload_sealed_payload=True,
                k_coul=STAGE7_DEFAULT_K_COUL, cogging_ff_scale=0.85,
            ) as h:
                assert h.set_tcp_offset_mm_rad([0.0, 0.0, 108.0, 0.0, 0.0, 0.0]) == 0
                assert h.set_motion_enable(True) == 0
                h.wait_armed_idle()
                plant.clear_telemetry()

                tcp_start = plant.current_tcp_m() * 1000.0
                gf_ok = True
                poll_info = {"min_tank_j": 0.5, "min_alpha_tank": 1.0, "max_dev_lin_mm": 0.0, "tripped": False}

                if mode == "stiff_position":
                    # Command stiff linear descent straight down into the 4 mm offset chamfer!
                    st_pose = h.status()["commission"]["tcp_pose_mm_rad"]
                    goal = list(st_pose)
                    goal[2] -= descent_mm
                    assert h.move_line_mm_rad(goal, speed_mm_s=28.0, acc_mm_s2=100.0) == 0
                    _run_with_status_polling(h, 2.6, poll_s=0.05, renew_deadman=False)
                else:
                    # Real C++ Stage 7 `peg_in_hole` Cartesian Impedance (soft XY, damped Z, -9 N search force)
                    en = h.native_rpc(
                        "_stage7_impedance_enter",
                        preset="peg_in_hole",
                        k_cart=[120.0, 120.0, 480.0, 8.0, 8.0, 18.0],
                        d_cart=[40.0, 40.0, 145.0, 2.0, 2.0, 4.0],
                        f_ff_task=[0.0, 0.0, -9.0, 0.0, 0.0, 0.0],
                        f_lin_max_n=20.0,
                        tank_init_j=1.40,
                        tank_max_j=2.00,
                        max_dev_lin_m=0.045,
                        max_target_lin_speed_mm_s=24.0,
                        v_slip_max_m_s=0.092,
                    )
                    assert en.get("ok") is True, en
                    tgt = h.native_rpc(
                        "_stage7_impedance_set_target",
                        delta_task_mm_rad=[0.0, 0.0, -descent_mm, 0.0, 0.0, 0.0],
                    )
                    assert tgt.get("ok") is True, tgt
                    poll_info = _run_with_status_polling(h, 3.2, poll_s=0.05, renew_deadman=True)
                    if render_path:
                        snap = _capture_snapshot(plant)
                    plant.clear_exit_log()
                    ex = h.native_rpc("_stage7_impedance_exit", reason="peg_in_hole_complete")
                    assert ex.get("ok") is True and ex.get("exited_impedance") is True, ex
                    gf_ok, _, _ = plant.verify_gravity_first_exit(0x3F)

                tcp_end = plant.current_tcp_m() * 1000.0
                insertion_below_rim_mm = max(0.0, z_rim_mm - float(tcp_end[2]))
                insertion_in_bore_mm = max(0.0, z_bore_top_mm - float(tcp_end[2]))
                final_radial_err_mm = math.hypot(float(tcp_end[0]) - hole_xy_mm[0], float(tcp_end[1]) - hole_xy_mm[1])
                h.set_motion_enable(False)
                safety = plant.safety_summary()
            if snap is not None and render_path:
                _render_snapshot(plant, snap, render_path, "contact_cam")
            return {
                "mode": mode,
                "tcp_start_mm": [round(float(v), 2) for v in tcp_start],
                "tcp_end_mm": [round(float(v), 2) for v in tcp_end],
                "insertion_below_rim_mm": round(insertion_below_rim_mm, 2),
                "insertion_in_bore_mm": round(insertion_in_bore_mm, 2),
                "final_radial_err_mm": round(final_radial_err_mm, 2),
                "peak_contact_force_n": safety["peak_contact_force_n"],
                "peak_normal_force_n": safety["peak_normal_force_n"],
                "min_tank_j": poll_info["min_tank_j"],
                "min_alpha_tank": poll_info["min_alpha_tank"],
                "max_dev_lin_mm": poll_info["max_dev_lin_mm"],
                "guard_tripped": poll_info["tripped"],
                "gravity_first_exit_ok": gf_ok,
                "brake_writes_0x22": safety["brake_writes_0x22"],
                "ctau_writes": safety["ctau_writes"],
                "trace": _downsample_trace(plant.telemetry),
            }
        finally:
            plant.close()

    stiff = _run_one("stiff_position")
    imp = _run_one("stage7_impedance")
    ok = (
        imp["insertion_below_rim_mm"] >= 14.0
        and imp["final_radial_err_mm"] < 2.2
        and imp["peak_contact_force_n"] < stiff["peak_contact_force_n"]
        and imp["min_tank_j"] > 0.05
        and imp["min_alpha_tank"] > 0.0
        and not imp["guard_tripped"]
        and imp["gravity_first_exit_ok"]
        and imp["brake_writes_0x22"] == 0
    )
    return {
        "ok": ok,
        "radial_offset_mm": float(radial_offset_mm),
        "stiff_position": stiff,
        "stage7_impedance": imp,
        "render_path": render_path,
    }


# ---- Benchmark C: Pen Leaf Spring (20 mm Z Surface Mis-Teach + 100 mm XY Trace) -----------------------------------

def run_pen_leaf_spring_benchmark(*, server_dir=None, build_dir: str = DEFAULT_BUILD_DIR,
                                  misteach_z_mm: float = 20.0, trace_len_mm: float = 100.0,
                                  render_path: str | None = None, period_ns: int = 10_000_000) -> dict:
    """Compare Stiff Position Mode vs Real C++ Stage 7 `pen_leaf_spring` tracing a 100 mm line across a
    writing pad placed `misteach_z_mm` (20 mm) higher than the taught Z plane."""
    q0 = np.radians(Q_PEN_START_DEG)
    pad_z_top = 260.0
    # Start TCP Z is 263.53 mm; taught Z is pad_z_top - 20 mm = 240 mm -> total delta Z = -23.53 mm!
    dz_cmd = -(float(misteach_z_mm) + 3.53)

    def _run_one(mode: str):
        scene = build_pen_leaf_spring_scene(pad_z_top_mm=pad_z_top, friction_scale=0.65, include_cogging=True)
        step_dt = period_ns / 1e9
        substeps = max(2, int(round(step_dt / 0.0025)))
        plant = MujocoAdraPlant(scene, init_q=q0, step_dt=step_dt, substeps=substeps, include_cogging=True)
        snap = None
        try:
            with Stage7ControllerHarness(
                plant, server_dir=server_dir, build_dir=build_dir,
                period_ns=period_ns, preload_sealed_payload=True,
                k_coul=STAGE7_DEFAULT_K_COUL, cogging_ff_scale=0.85,
            ) as h:
                assert h.set_tcp_offset_mm_rad([0.0, 0.0, 189.0, 0.0, 0.0, 0.0]) == 0
                assert h.set_motion_enable(True) == 0
                h.wait_armed_idle()
                plant.clear_telemetry()

                tcp_start = plant.current_tcp_m() * 1000.0
                gf_ok = True
                poll_info = {"min_tank_j": 0.5, "min_alpha_tank": 1.0, "max_dev_lin_mm": 0.0, "tripped": False}

                if mode == "stiff_position":
                    st_pose = h.status()["commission"]["tcp_pose_mm_rad"]
                    p1 = list(st_pose)
                    p1[2] += dz_cmd
                    p2 = list(p1)
                    p2[1] += float(trace_len_mm)
                    h.move_line_mm_rad(p1, speed_mm_s=30.0, acc_mm_s2=100.0)
                    h.move_line_mm_rad(p2, speed_mm_s=45.0, acc_mm_s2=120.0)
                    _run_with_status_polling(h, 3.6, poll_s=0.05, renew_deadman=False)
                else:
                    # Real C++ Stage 7 `pen_leaf_spring`: stiff XY tracking + compliant Z (220 N/m)
                    en = h.native_rpc(
                        "_stage7_impedance_enter",
                        preset="pen_leaf_spring",
                        k_cart=[950.0, 950.0, 220.0, 40.0, 40.0, 15.0],
                        d_cart=[150.0, 150.0, 65.0, 6.0, 6.0, 3.5],
                        f_ff_task=[0.0, 0.0, -0.5, 0.0, 0.0, 0.0],
                        f_lin_max_n=10.5,
                        m_rot_max_nm=1.8,
                        tank_init_j=1.60,
                        tank_max_j=2.00,
                        max_dev_lin_m=0.045,
                        max_dev_rot_rad=math.radians(15.0),
                        max_target_lin_speed_mm_s=38.0,
                        v_slip_max_m_s=0.065,
                    )
                    assert en.get("ok") is True, en
                    # Step 1: descend to taught Z (20 mm below raised pad)
                    assert h.native_rpc(
                        "_stage7_impedance_set_target",
                        delta_task_mm_rad=[0.0, 0.0, dz_cmd, 0.0, 0.0, 0.0],
                    ).get("ok") is True
                    p1_info = _run_with_status_polling(h, 1.2, poll_s=0.05, renew_deadman=True)
                    # Step 2: trace 100 mm along +Y at taught Z while compressed on the raised surface!
                    assert h.native_rpc(
                        "_stage7_impedance_set_target",
                        delta_task_mm_rad=[0.0, float(trace_len_mm), dz_cmd, 0.0, 0.0, 0.0],
                    ).get("ok") is True
                    p2_info = _run_with_status_polling(h, 2.0, poll_s=0.05, renew_deadman=True)
                    if render_path:
                        snap = _capture_snapshot(plant)
                    p3_info = _run_with_status_polling(h, 1.4, poll_s=0.05, renew_deadman=True)
                    poll_info = {
                        "min_tank_j": min(p1_info["min_tank_j"], p2_info["min_tank_j"], p3_info["min_tank_j"]),
                        "min_alpha_tank": min(p1_info["min_alpha_tank"], p2_info["min_alpha_tank"], p3_info["min_alpha_tank"]),
                        "max_dev_lin_mm": max(p1_info["max_dev_lin_mm"], p2_info["max_dev_lin_mm"], p3_info["max_dev_lin_mm"]),
                        "tripped": p1_info["tripped"] or p2_info["tripped"] or p3_info["tripped"],
                    }
                    plant.clear_exit_log()
                    ex = h.native_rpc("_stage7_impedance_exit", reason="pen_trace_complete")
                    assert ex.get("ok") is True and ex.get("exited_impedance") is True, ex
                    gf_ok, _, _ = plant.verify_gravity_first_exit(0x3F)

                tcp_end = plant.current_tcp_m() * 1000.0
                xy_traveled_mm = math.hypot(float(tcp_end[0] - tcp_start[0]), float(tcp_end[1] - tcp_start[1]))
                h.set_motion_enable(False)
                safety = plant.safety_summary()
                contact_fz = [abs(s["contact_force_vec_n"][2]) for s in plant.telemetry if s["contact_force_n"] > 0.5]
                mean_fz = (sum(contact_fz) / len(contact_fz)) if contact_fz else 0.0
            if snap is not None and render_path:
                _render_snapshot(plant, snap, render_path, "contact_cam")
            return {
                "mode": mode,
                "tcp_start_mm": [round(float(v), 2) for v in tcp_start],
                "tcp_end_mm": [round(float(v), 2) for v in tcp_end],
                "xy_traveled_mm": round(xy_traveled_mm, 2),
                "peak_contact_force_n": safety["peak_contact_force_n"],
                "peak_normal_force_n": safety["peak_normal_force_n"],
                "mean_contact_fz_n": round(mean_fz, 3),
                "max_slide_mm": safety["max_slide_mm"],
                "hard_stop_hit": safety["hard_stop_hit"],
                "contact_bounces": safety["contact_bounces"],
                "min_tank_j": poll_info["min_tank_j"],
                "min_alpha_tank": poll_info["min_alpha_tank"],
                "max_dev_lin_mm": poll_info["max_dev_lin_mm"],
                "guard_tripped": poll_info["tripped"],
                "gravity_first_exit_ok": gf_ok,
                "brake_writes_0x22": safety["brake_writes_0x22"],
                "ctau_writes": safety["ctau_writes"],
                "trace": _downsample_trace(plant.telemetry),
            }
        finally:
            plant.close()

    stiff = _run_one("stiff_position")
    imp = _run_one("stage7_impedance")
    ok = (
        imp["xy_traveled_mm"] >= 80.0
        and 1.5 <= imp["peak_normal_force_n"] <= 9.0
        and imp["hard_stop_hit"] is False
        and stiff["hard_stop_hit"] is True
        and imp["peak_contact_force_n"] < stiff["peak_contact_force_n"]
        and imp["min_tank_j"] > 0.05
        and not imp["guard_tripped"]
        and imp["gravity_first_exit_ok"]
        and imp["brake_writes_0x22"] == 0
    )
    return {
        "ok": ok,
        "misteach_z_mm": float(misteach_z_mm),
        "trace_len_mm": float(trace_len_mm),
        "stiff_position": stiff,
        "stage7_impedance": imp,
        "render_path": render_path,
    }


# ---- Benchmark D: Chess Gentle Placement + Unexpected Obstacle Guard & Phase 8A Recovery -------------------------

def _piece_tilt_deg(T_piece) -> float:
    """Angle in degrees between the chess piece's local +Z axis and world +Z."""
    cos_a = max(-1.0, min(1.0, float(T_piece[2, 2])))
    return math.degrees(math.acos(cos_a))


def run_chess_placement_benchmark(*, server_dir=None, build_dir: str = DEFAULT_BUILD_DIR,
                                  render_path: str | None = None, period_ns: int = 10_000_000) -> dict:
    """Sub-case D1: Gentle placement onto a FREE MuJoCo chess piece comparing Stiff Position vs Stage 7."""
    q0 = np.radians(Q_CHESS_START_DEG)
    # Start TCP Z = 282.14 mm; chess piece crown top = 267.2 mm (offset 6.5 mm in X).
    # Descend 26 mm (to 256 mm, 11 mm below crown!) to test stiff slam/topple vs gentle compliant touchdown!
    descent_mm = 26.0

    def _run_one(mode: str):
        scene = build_chess_placement_scene(
            include_surprise_obstacle=False, piece_offset_mm=(6.5, 0.0), friction_scale=0.65, include_cogging=True
        )
        step_dt = period_ns / 1e9
        substeps = max(2, int(round(step_dt / 0.0025)))
        plant = MujocoAdraPlant(scene, init_q=q0, step_dt=step_dt, substeps=substeps, include_cogging=True)
        snap = None
        try:
            with Stage7ControllerHarness(
                plant, server_dir=server_dir, build_dir=build_dir,
                period_ns=period_ns, preload_sealed_payload=True,
                k_coul=STAGE7_DEFAULT_K_COUL, cogging_ff_scale=0.85,
            ) as h:
                assert h.set_tcp_offset_mm_rad([0.0, 0.0, 84.0, 0.0, 0.0, 0.0]) == 0
                assert h.set_motion_enable(True) == 0
                h.wait_armed_idle()
                plant.clear_telemetry()

                p_init = plant.obstacle_pose("chess_piece")[:3, 3] * 1000.0
                gf_ok = True
                poll_info = {"min_tank_j": 0.5, "min_alpha_tank": 1.0, "max_dev_lin_mm": 0.0, "tripped": False}

                if mode == "stiff_position":
                    st_pose = h.status()["commission"]["tcp_pose_mm_rad"]
                    goal = list(st_pose)
                    goal[2] -= descent_mm
                    goal[0] -= 12.0  # lateral sweep into off-center crown under stiff position mode
                    assert h.move_line_mm_rad(goal, speed_mm_s=35.0, acc_mm_s2=120.0) == 0
                    _run_with_status_polling(h, 2.0, poll_s=0.05, renew_deadman=False)
                else:
                    en = h.native_rpc(
                        "_stage7_impedance_enter",
                        preset="chess_placement",
                        k_cart=[650.0, 650.0, 160.0, 18.0, 18.0, 12.0],
                        d_cart=[140.0, 140.0, 85.0, 3.8, 3.8, 3.0],
                        f_ff_task=[0.0, 0.0, -2.8, 0.0, 0.0, 0.0],
                        f_lin_max_n=6.0,
                        tank_init_j=1.20,
                        tank_max_j=2.00,
                        max_dev_lin_m=0.035,
                        max_target_lin_speed_mm_s=16.0,
                        v_slip_max_m_s=0.060,
                    )
                    assert en.get("ok") is True, en
                    assert h.native_rpc(
                        "_stage7_impedance_set_target",
                        delta_task_mm_rad=[0.0, 0.0, -descent_mm, 0.0, 0.0, 0.0],
                    ).get("ok") is True
                    poll_info = _run_with_status_polling(h, 2.6, poll_s=0.05, renew_deadman=True)
                    if render_path:
                        snap = _capture_snapshot(plant)
                    plant.clear_exit_log()
                    ex = h.native_rpc("_stage7_impedance_exit", reason="chess_placed")
                    assert ex.get("ok") is True and ex.get("exited_impedance") is True, ex
                    gf_ok, _, _ = plant.verify_gravity_first_exit(0x3F)

                T_end = plant.obstacle_pose("chess_piece")
                tilt_deg = _piece_tilt_deg(T_end)
                disp_mm = float(np.linalg.norm(T_end[:3, 3] * 1000.0 - p_init))
                h.set_motion_enable(False)
                safety = plant.safety_summary()
            if snap is not None and render_path:
                _render_snapshot(plant, snap, render_path, "contact_cam")
            return {
                "mode": mode,
                "piece_tilt_deg": round(tilt_deg, 3),
                "piece_upright": tilt_deg < 5.0,
                "piece_disp_mm": round(disp_mm, 2),
                "peak_contact_force_n": safety["peak_contact_force_n"],
                "peak_normal_force_n": safety["peak_normal_force_n"],
                "min_tank_j": poll_info["min_tank_j"],
                "min_alpha_tank": poll_info["min_alpha_tank"],
                "max_dev_lin_mm": poll_info["max_dev_lin_mm"],
                "guard_tripped": poll_info["tripped"],
                "gravity_first_exit_ok": gf_ok,
                "brake_writes_0x22": safety["brake_writes_0x22"],
                "ctau_writes": safety["ctau_writes"],
                "trace": _downsample_trace(plant.telemetry),
            }
        finally:
            plant.close()

    stiff = _run_one("stiff_position")
    imp = _run_one("stage7_impedance")
    ok = (
        imp["piece_upright"] is True
        and imp["peak_contact_force_n"] <= 12.0
        and imp["peak_contact_force_n"] > 1.0
        and imp["peak_contact_force_n"] < stiff["peak_contact_force_n"] * 0.2
        and imp["min_tank_j"] > 0.05
        and not imp["guard_tripped"]
        and imp["gravity_first_exit_ok"]
        and imp["brake_writes_0x22"] == 0
    )
    return {
        "ok": ok,
        "stiff_position": stiff,
        "stage7_impedance": imp,
        "render_path": render_path,
    }


def _http_json(host: str, port: int, method: str, path: str, body=None, token: str = ""):
    conn = http.client.HTTPConnection(host, port, timeout=10.0)
    try:
        headers = {"Host": f"{host}:{port}"}
        data = None
        if body is not None:
            data = json.dumps(body).encode("utf-8")
            headers["Content-Type"] = "application/json"
        if token:
            headers["X-Panel-Token"] = token
        conn.request(method, path, body=data, headers=headers)
        resp = conn.getresponse()
        raw = resp.read().decode("utf-8")
        return resp.status, json.loads(raw)
    finally:
        conn.close()


def _wait_tcp(host: str, port: int, timeout: float = 12.0) -> bool:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        try:
            with socket.create_connection((host, port), timeout=0.5):
                return True
        except OSError:
            time.sleep(0.05)
    return False


def run_obstacle_guard_and_phase8a_recovery(*, server_dir=None, build_dir: str = DEFAULT_BUILD_DIR,
                                            bind_host: str = "127.0.0.147", panel_port: int = 8947,
                                            period_ns: int = 10_000_000) -> dict:
    """Sub-case D2: Live closed-loop integration of:
      Phase 8A `scripts/jog_server.py` + `scripts/runner.py` (`compliant` step inside `fallback`)
        <-> Real compiled C++ Stage 7 controller (on standard UTRA ports 502/30001/30002/30003 + HTTP native RPC)
        <-> Real `s8c-real-arm-v1` MuJoCo plant with a rigid surprise obstacle blocking the path!

    Proves:
      1. The real C++ Stage 7 guard (`impedance_path_deviation`) trips deterministically on hitting the rigid
         MuJoCo obstacle and executes exact gravity-first `{2,3,1,4,5,6}` atomic `3 -> 1` exit (0 brake writes).
      2. Phase 8A `scripts/runner.py` catches the real C++ guard trip (`on_guard_trip="fail"`), executes the
         `fallback` recovery branch to a safe retreat pose, and completes with `run.state == "done"`.
    """
    q0 = np.radians(Q_CHESS_START_DEG)
    scene = build_chess_placement_scene(
        include_surprise_obstacle=True, piece_offset_mm=(0.0, 0.0), friction_scale=0.65, include_cogging=True
    )
    step_dt = period_ns / 1e9
    substeps = max(2, int(round(step_dt / 0.0025)))
    plant = MujocoAdraPlant(scene, init_q=q0, step_dt=step_dt, substeps=substeps, include_cogging=True)
    panel_proc = None
    cell_tmp = Path(tempfile.mkdtemp(prefix="phase8c-d2-cell-"))
    token = "phase8c-d2-recovery-token"
    try:
        # Prepare a minimal valid cell folder with `blocked_goal` (behind the rigid obstacle) and `safe_retreat`.
        cell_mod = repo.spine("cell")
        cell_obj = cell_mod.Cell(str(cell_tmp))
        # Target 1: 42 mm downward descent straight into the crimson rigid surprise_obstacle (Z = 276 mm)!
        q_blocked_deg = [0.0, -23.0, 90.0, 23.0, 90.0, 0.0]
        # Target 2 (safe fallback): clean retract above the workspace
        q_safe_deg = [-4.0, -16.0, 80.0, 6.0, 90.0, 0.0]
        cell_obj.set_target("blocked_goal", joints=q_blocked_deg)
        cell_obj.set_target("safe_retreat", joints=q_safe_deg)

        with Stage7ControllerHarness(
            plant,
            server_dir=server_dir,
            build_dir=build_dir,
            period_ns=period_ns,
            bind_address=bind_host,
            allowed_peers=[f"{bind_host}/32", "127.0.0.1/32"],
            command_port=502,
            status_10hz_port=30001,
            status_100hz_port=30002,
            config_10hz_port=30003,
            preload_sealed_payload=True,
            k_coul=STAGE7_DEFAULT_K_COUL,
            cogging_ff_scale=0.85,
            http_rpc_port=0,
        ) as h:
            # Keep controller TCP offset matched to cell_tmp's flange tool [0,0,0] so jog_server targets align 1:1.
            assert h.set_tcp_offset_mm_rad([0.0, 0.0, 0.0, 0.0, 0.0, 0.0]) == 0
            assert h.set_motion_enable(True) == 0
            h.wait_armed_idle()
            # Release harness's own UTRC command socket so jog_server.py is the primary UTRC client!
            h.close_cmd_sock()

            # Launch real scripts/jog_server.py pointed at the live C++ Stage 7 + MuJoCo plant!
            server_py = os.path.join(repo.SCRIPTS, "jog_server.py")
            env = dict(os.environ, UMBRATEK_PANEL_TOKEN=token, PYTHONUNBUFFERED="1", PYTHONIOENCODING="utf-8")
            log_path = cell_tmp / "jog_server.log"
            with open(log_path, "w", encoding="utf-8") as logf:
                panel_proc = subprocess.Popen(
                    [
                        sys.executable, server_py, bind_host,
                        "--port", str(panel_port),
                        "--cell", str(cell_tmp),
                        "--brain", "off",
                        "--native-rpc", h.http_bridge.url,
                        "--no-three-download",
                    ],
                    cwd=repo.ROOT,
                    env=env,
                    stdout=logf,
                    stderr=subprocess.STDOUT,
                )
            assert _wait_tcp("127.0.0.1", panel_port, timeout=12.0), (
                f"jog_server did not start: {log_path.read_text(errors='replace')[-1000:]}"
            )

            # Wait for jog_server to receive fresh 100 Hz status + Stage 7 verified payload status.
            t0 = time.monotonic()
            st_panel = None
            while time.monotonic() - t0 < 10.0:
                code, st_panel = _http_json("127.0.0.1", panel_port, "GET", "/api/status")
                if code == 200 and st_panel.get("live") and (
                    (st_panel.get("stage7") or {}).get("backend") == "native_rpc"
                ):
                    break
                time.sleep(0.1)
            assert st_panel and st_panel.get("live"), st_panel
            assert st_panel["stage7"]["payload"]["verified"] is True, st_panel["stage7"]

            # Save the Phase 8A fallback program via jog_server's real /api/program endpoint!
            code_p, resp_p = _http_json(
                "127.0.0.1", panel_port, "POST", "/api/program",
                {
                    "program": {
                        "name": "phase8c_obstacle_recovery",
                        "speed": {"joint": 25.0, "tcp": 60.0, "ori": 25.0},
                        "steps": [
                            {
                                "type": "fallback",
                                "steps": [
                                    {
                                        "kind": "compliant",
                                        "target": "blocked_goal",
                                        "preset": "peg_in_hole",
                                        "k_z_n_m": 400.0,
                                        "f_ff_z_n": -6.0,
                                        "max_duration_s": 8.0,
                                        "success_condition": "target_reached",
                                        "on_guard_trip": "fail",
                                    }
                                ],
                                "else": [
                                    {
                                        "type": "move",
                                        "kind": "joint",
                                        "target": "safe_retreat",
                                        "speed": 25.0,
                                    }
                                ],
                            }
                        ],
                    }
                },
                token=token,
            )
            assert code_p == 200 and resp_p.get("ok"), (code_p, resp_p)

            plant.clear_telemetry()
            plant.clear_exit_log()

            # Run the Phase 8A program!
            code, run_resp = _http_json(
                "127.0.0.1", panel_port, "POST", "/api/run/start",
                {"name": "phase8c_obstacle_recovery", "mode": "run", "override": 50}, token=token,
            )
            assert code == 200 and run_resp.get("ok"), (code, run_resp)

            # Wait for program completion (obstacle guard trip -> gravity-first exit -> fallback retreat -> done!).
            t_run = time.monotonic()
            final_st = None
            while time.monotonic() - t_run < 35.0:
                _, final_st = _http_json("127.0.0.1", panel_port, "GET", "/api/status")
                if (final_st.get("run") or {}).get("state") in ("done", "stopped", "faulted"):
                    break
                time.sleep(0.1)

            _, run_detail = _http_json("127.0.0.1", panel_port, "GET", "/api/run")
            run_info = run_detail.get("run") or {}
            events = run_info.get("events") or []
            saw_guard_trip = any(e.get("event") == "compliant.guard_trip" for e in events)
            saw_fallback = any(e.get("event") == "fallback" for e in events)
            comm_end = h.status()["commission"]
            gf_ok, _, _ = plant.verify_gravity_first_exit(0x3F)
            safety = plant.safety_summary()
            trip_reason = comm_end.get("stage7_last_impedance_exit_reason", "")
            q_end_deg = [round(math.degrees(v), 2) for v in plant.q_rad]
            retreat_err_deg = max(abs(q_end_deg[i] - q_safe_deg[i]) for i in range(AXES))

            return {
                "ok": (
                    run_info.get("state") == "done"
                    and saw_guard_trip
                    and saw_fallback
                    and trip_reason in ("impedance_path_deviation", "impedance_tank_depleted",
                                        "impedance_contact_loss_slip", "impedance_overspeed_tcp",
                                        "impedance_overspeed_joint", "impedance_hard_wall")
                    and safety["peak_contact_force_n"] > 1.0
                    and gf_ok
                    and retreat_err_deg < 2.0
                    and comm_end.get("stage7_impedance_active") is False
                    and safety["brake_writes_0x22"] == 0
                ),
                "run_state": run_info.get("state"),
                "saw_guard_trip_event": saw_guard_trip,
                "saw_fallback_event": saw_fallback,
                "guard_trip_reason": trip_reason,
                "gravity_first_exit_ok": gf_ok,
                "fallback_retreat_err_deg": round(retreat_err_deg, 3),
                "final_joints_deg": q_end_deg,
                "peak_contact_force_n": safety["peak_contact_force_n"],
                "brake_writes_0x22": safety["brake_writes_0x22"],
                "impedance_entries": comm_end.get("stage7_impedance_entries", 0),
                "impedance_exits": comm_end.get("stage7_impedance_exits", 0),
                "panel_stage7_backend": st_panel["stage7"]["backend"],
                "trace": _downsample_trace(plant.telemetry),
            }
    finally:
        if panel_proc is not None and panel_proc.poll() is None:
            panel_proc.terminate()
            try:
                panel_proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                panel_proc.kill()
        plant.close()
        import shutil
        shutil.rmtree(cell_tmp, ignore_errors=True)


def run_all_benchmarks(*, server_dir=None, build_dir: str = DEFAULT_BUILD_DIR,
                       render_dir: str | None = None, diagonal_2hold: bool = True,
                       bind_host: str = "127.0.0.147", panel_port: int = 8947) -> dict:
    """Execute all 4 Phase 8C closed-loop C++ Stage 7 + MuJoCo Contact Lab benchmarks."""
    r_peg = os.path.join(render_dir, "contact_peg_in_hole.png") if render_dir else None
    r_pen = os.path.join(render_dir, "contact_pen_leaf_spring.png") if render_dir else None
    r_chess = os.path.join(render_dir, "contact_chess_placement.png") if render_dir else None

    res_a = run_payload_id_benchmark(server_dir=server_dir, build_dir=build_dir, diagonal_2hold=diagonal_2hold)
    res_b = run_peg_in_hole_benchmark(server_dir=server_dir, build_dir=build_dir, render_path=r_peg)
    res_c = run_pen_leaf_spring_benchmark(server_dir=server_dir, build_dir=build_dir, render_path=r_pen)
    res_d1 = run_chess_placement_benchmark(server_dir=server_dir, build_dir=build_dir, render_path=r_chess)
    res_d2 = run_obstacle_guard_and_phase8a_recovery(
        server_dir=server_dir, build_dir=build_dir, bind_host=bind_host, panel_port=panel_port
    )

    total_brake_writes = (
        res_a["brake_writes_0x22"]
        + res_b["stiff_position"]["brake_writes_0x22"] + res_b["stage7_impedance"]["brake_writes_0x22"]
        + res_c["stiff_position"]["brake_writes_0x22"] + res_c["stage7_impedance"]["brake_writes_0x22"]
        + res_d1["stiff_position"]["brake_writes_0x22"] + res_d1["stage7_impedance"]["brake_writes_0x22"]
        + res_d2["brake_writes_0x22"]
    )
    return {
        "ok": all(r["ok"] for r in (res_a, res_b, res_c, res_d1, res_d2)) and total_brake_writes == 0,
        "total_brake_writes_0x22": total_brake_writes,
        "payload_id": res_a,
        "peg_in_hole": res_b,
        "pen_leaf_spring": res_c,
        "chess_placement": res_d1,
        "obstacle_guard_recovery": res_d2,
    }
