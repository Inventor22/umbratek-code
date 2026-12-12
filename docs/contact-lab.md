# Phase 8C: Closed-Loop Stage 7 MuJoCo Contact Lab

This document describes the closed-loop Stage 7 MuJoCo Contact Lab in `umbratek-code`.
The lab connects the unmodified compiled Stage 7 C++ controller (`Inventor22/umbratek-server`) to the calibrated `s8c-real-arm-v1` MuJoCo rigid-body twin (`brain/twin/`).

## 1. System Architecture

The lab runs four layers in a closed loop without physical robot contact:

1. **Jog Panel and Program Runner (`scripts/jog_server.py`, `scripts/runner.py`)**: Sends standard UTRA TCP motion commands (port `502`), reads `100 Hz` controller status (`30002`), and forwards Stage 7 JSON-RPC calls over `--native-rpc`.
2. **Stage 7 C++ Controller (`utra-controller-physical-stage7-test`)**: Compiled out-of-tree into `/tmp/stage7-contact-lab-build` from the read-only `umbratek-server` source tree. Never modifies `umbratek-server`.
3. **MuJoCo ADRA Motor Plant Bridge (`brain/twin/adra_plant.py`)**: Speaks the exact UTRC/ADRA binary serial protocol over a Linux PTY pair (`0x20`, `0x21`, `0x22`, `0x30`, `0x50`, `0x60`, `0x61`, `0x62`, `0x69`, `0x2F`, `0x7F`, `0x0C`, CRC-16/Modbus).
4. **Calibrated `s8c-real-arm-v1` MuJoCo Twin (`brain/twin/model.py`, `brain/twin/twin.py`)**: Steps rigid-body dynamics with calibrated per-axis gravity scale `alpha`, Link-6 flange payload (`PayloadSpec`), native MuJoCo Coulomb `frictionloss` and viscous `damping`, Option B2 reflected `armature`, `10x` (`0.36 deg`) PMSM cogging ripple on `J3..J6`, 1-DOF spring elements (`FlangeSlideSpec`), and exact `mj_contactForce` 3D contact wrenches.

### Hardware Safety Invariants

`MujocoAdraPlant` checks these invariants on every tick:

- **Zero brake writes (`0x22`)**: `brake_writes_0x22` must remain `0` across all Stage 7 operations.
- **Asymmetric ADRA `0x20` firmware parity (`S10B-HW-ADRA1`)**: `0x20: 1 -> 3` stays hot (`enable=1, brake=1`). `0x20: 3 -> 1` clears `enable=0, brake=0` until `0x21 <- 1` re-enables the axis.
- **Gravity-first atomic exit order**: Every torque-mode exit must write `(axis, 0x20, 1)`, `(axis, 0x30, 0)`, `(axis, 0x21, 1)` in exact `{2, 3, 1, 4, 5, 6}` order.
- **Fail-closed unverified payload gate**: A raw UTRC `0x45` (`LOAD_PARAM`) write that diverges from the active sealed `utra6-1000-payload-v1` profile blocks both `0x20 = 3` Cartesian impedance and torque-mode freedrive.

## 2. Contact Fixtures and Verified Benchmarks

Three MuJoCo scene definitions live under `brain/twin/scenes/`:

- `brain/twin/scenes/contact_peg_in_hole.json`: 12 mm-radius rounded peg descending into a 12-segment `45 deg` chamfered socket (`13.5 mm` bore radius) offset `4.0 mm` radially.
- `brain/twin/scenes/contact_pen_leaf_spring.json`: Coaxial leaf-spring pen holder with a real 1-DOF `230 N/m` MuJoCo prismatic slide (`15.0 mm` rigid hard stop) tracing a `100 mm` line on a pad raised `20.0 mm` above the taught Z plane.
- `brain/twin/scenes/contact_chess_placement.json`: Checkered chess board with a free rigid-body chess piece (`0.075 kg`, `62 mm` tall) for gentle compliant touchdown, plus an optional rigid surprise obstacle for Stage 7 guard-trip and Phase 8A recovery testing.

### Quantitative Results (`s8c-real-arm-v1`, `10x` Cogging and Friction ON)

| Benchmark | Stiff Position Mode (`0x20=1`) | Real C++ Stage 7 (`0x20=3`) | Key Invariant |
|---|---|---|---|
| **A. Auto Payload ID** (`0.85 kg`, `[12, -8, 68] mm`) | N/A | Mass err `1.21 g`, CoM 3D err `2.84 mm` | SHA-256 seal verified; raw `0x45` blocks `0x20=3` |
| **B. Peg-in-Hole** (`4.0 mm` radial offset) | Peak force `237.5 N`, jammed `6 mm` short | Peak force `21.1 N` (`11.3x` lower), `0.24 mm` bore center, `24.0 mm` bore depth | Tank `min 0.86 J`, `alpha 1.0`, `0` brake writes |
| **C. Leaf-Spring Pen** (`20.0 mm` Z mis-teach, `100 mm` XY) | Peak force `158.0 N`, **hard stop hit**, `0.3 mm` XY | Peak force `4.5 N` (`34.9x` lower), slide `12.6 / 15.0 mm` (`0` hard stops), `96.7 mm` XY | Tank `min 0.49 J`, `alpha 1.0`, `0` guard trips |
| **D1. Chess Placement** (free rigid-body piece) | Peak force `209.7 N`, tilt `0.51 deg` | Peak force `9.2 N` (`22.7x` lower), tilt `0.08 deg` (upright) | Tank `min 1.14 J`, `alpha 1.0`, `0` brake writes |
| **D2. Surprise Obstacle + Phase 8A Recovery** | Unbounded slam | Contact `23.2 N` -> C++ `G4` `impedance_path_deviation` -> gravity-first `3->1` exit -> Phase 8A `Fallback` retreat `0.00 deg` err (`done`) | `0` brake writes, `100 Hz` live Jog Panel |

### Hardware-Cutover Bugs Found and Fixed

Closed-loop testing against the unmodified C++ Stage 7 binary caught two live integration issues:

1. **IEEE-754 float32 acceleration rounding (`scripts/jog_server.py`)**: `get_joint_maxacc` reports `1.2 rad/s^2` as float32 (`1.20000004768`), which exceeded the C++ controller's double ceiling (`1.2 + 1e-9`) on `MOVEJ_P2P`. Applying a `0.9999` backoff on controller-reported acceleration limits prevents false rejections.
2. **Post-exit rolling-window settle (`scripts/runner.py`)**: After a live Stage 7 impedance exit or guard trip, `_compliant()` now waits for the controller to settle in `armed-hold` before the next `Retry`, `Fallback`, or `move` step transmits a motion command.

## 3. Commands (WSL2 with MuJoCo Brain Environment)

Set `UMBRATEK_SERVER_DIR` if your read-only `umbratek-server` checkout is not at the default path.

```bash
# Export the three contact scene JSON files
~/.venvs/umbratek-brain/bin/python tools/stage7_contact_lab.py --export-scenes

# Run all five closed-loop benchmarks and save renders + telemetry JSON
~/.venvs/umbratek-brain/bin/python tools/stage7_contact_lab.py \
  --benchmark all --render-dir /tmp/p8c-renders --out-json /tmp/p8c-all.json

# Generate the contact strip and telemetry plot PNGs (requires matplotlib + Pillow)
~/.venvs/umbratek-planner/bin/python tools/stage7_contact_lab.py \
  --out-json /tmp/p8c-all.json --render-dir /tmp/p8c-renders --make-visuals /tmp/p8c-visuals

# Serve a live closed-loop C++ Stage 7 + MuJoCo controller for the Jog Panel
~/.venvs/umbratek-brain/bin/python tools/stage7_contact_lab.py \
  --serve --scene peg_in_hole --host 127.0.0.145 --rpc-port 30098 --auto-enable

# Connect scripts/jog_server.py to the live Contact Lab
python3 scripts/jog_server.py 127.0.0.145 --port 8880 --brain off \
  --native-rpc http://127.0.0.145:30098/rpc

# Run the Phase 8C test suite via run_all.py
python3 tests/run_all.py --base 101 phase8c
```
