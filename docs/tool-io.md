# J6 Tool-I/O (TGPIO RS-485 / 24 V) and Motorized Gripper Stack

This document describes the J6 end-effector I/O and motorized gripper stack on RS-485 line 2 (`RS485_LINE.TGPIO = 2`, `/dev/ttyUT1`). It matches the 16-pin J6 pogo window of the v5 Quick-Change Cobot Tool System.

## Supported Devices on RS-485 Line 2

All tool-head devices share the RT-isolated `/dev/ttyUT1` auxiliary bus (`AuxIoManager` in C++ Stage 7; `AuxLine2Bus` in `tools/utra_sim.py` and `brain/twin/adra_plant.py`). Auxiliary tool traffic never touches the 400 Hz `/dev/ttyUT0` motor bus (`line = 92`).

| Device | RS-485 ID | SDK Class | Core Capabilities |
| --- | --- | --- | --- |
| **TGPIO** | `1` | `UtraApiTcp` (`get_tgpio_in/out`, `set_tgpio_digit_out`, `0x10`) | 24 V switched tool power rail (`FUNCTRL 0x10` bit 0), 16-bit digital inputs and outputs (`0x6E`/`0x6F`, `0x13`), analog voltage and current telemetry |
| **FlxiE2** | `101` | `UtraFlxiE2Api` | Parallel motorized gripper: `0–100 mm` aperture, position (`1`) and current (`3`) modes, speed and current limits, `UNLOCK_FUN (0x22)`, `SENSER1 (0x60)` live grasp state / aperture / current / estimated force, error reset (`0x0C`) |
| **FlxiV** | `102` | `UtraFlxiVApi` | Vacuum gripper: suction on (`mode=1, enable=1`), release/vent (`enable=0, mode=0`), `SENSER1 (0x60)` vacuum-hold state and gauge pressure (`0` to `-75 kPa`), error reset (`0x0C`) |

## Wire Protocol Parity

`tools/utra_sim.py` and `brain/twin/adra_plant.py` (`AuxTgpioPlant`) share `AuxLine2Bus` and match `ut_sdk_python` and the unmodified C++ Stage 7 `AuxIoManager` across all UTRC auxiliary opcodes:

- Immediate reads and writes: `0x60` (`UTRC_INT8_NOW`), `0x61` (`UTRC_INT32_NOW`), `0x62` (`UTRC_FP32_NOW`), `0x63` (`UTRC_INT8N_NOW`), `0x6A` (`UTRC_U8FP32_NOW`), `0x6B` (`UTRC_FP32N_NOW`), `0x6E` (`GPIO_IN`), and `0x6F` (`GPIO_OU`).
- Motion-queued writes: `0x64`–`0x67` (`UTRC_*_QUE`).
- Safety refusals: writes to motor line `92` and destructive device registers (`0x0B` shutdown, `0x0D` reboot, `0x0E` NVM erase) are permanently refused.
- Power gating: clearing `FUNCTRL (0x10)` bit 0 turns off the 24 V J6 tool rail, drops rail voltage to `0.0 V`, and powers down `FlxiE2` and `FlxiV`. Restoring the 24 V rail brings devices back with `motion_enable = 0`.

## Fail-Closed Safety Rules

`scripts/jog_server.py` enforces fail-closed Tool-I/O safety on every manual and program command:

- **Blocked when halted or in fault:** Actuator and output energization (`FlxiE2` close/grasp/narrowing presets, `FlxiV` suction on, `TGPIO` 24 V rail on or digital output set to `1`) is refused (`safetyBlocked: true`) while E-stop is active, a controller fault is latched, status is stale, or the arm session is halted (`status == 4`).
- **Always allowed for safe release:** Safe open (`FlxiE2` Open / Unlock / Disable / Reset Error), vacuum vent (`FlxiV` Release / Reset Error), and power-off (`TGPIO` 24 V rail OFF / DO = `0`) remain available even during STOP or E-stop so an operator can always release a held part.
- **Graceful standby when offline:** When no gripper responds on `/dev/ttyUT1`, `scripts/tool_io.py` reports `status: "standby"` and backs off polling for `3.0 s` per absent device so `/api/status` and `/api/state` never stall.

## Jog Server REST API

Every `POST` endpoint requires the `X-Panel-Token` header.

- `GET /api/tool-io/state`: force-poll and return live `tgpio`, `flxie2`, and `flxiv` telemetry.
- `GET /api/status` and `GET /api/state`: include compact cached `tool_io` telemetry with zero blocking serial I/O.
- `POST /api/tool-io/select`: `{"tool": "flxie2" | "flxiv" | "tgpio"}`.
- `POST /api/tool-io/flxie2`: `{"action": "open" | "close" | "grasp" | "move" | "unlock" | "lock" | "disable" | "reset_error", "width_mm": 0..100, "force_a": 0.1..2.5, "speed_mm_s": 10..300, "mode": 1|3, "expect_grasp": bool, "timeout_s": 0.2..30}`.
- `POST /api/tool-io/preset`: `{"preset": "open" | "soft_pinch" | "firm_grasp" | "chess_piece", "expect_grasp": bool, "timeout_s": float}`.
- `POST /api/tool-io/flxiv`: `{"action": "suction" | "grasp" | "release" | "reset_error", "expect_grasp": bool, "timeout_s": float}`.
- `POST /api/tool-io/tgpio`: `{"rail_24v": bool, "pin": 0..15, "value": 0|1, "digit_out": mask, "mask": mask, "reset_error": bool}`.

## FlxiE2 Quick Presets

| Preset ID | Label | Target Width | Current Limit | Speed |
| --- | --- | --- | --- | --- |
| `open` | Open | `85.0 mm` | `1.00 A` | `120 mm/s` |
| `soft_pinch` | Soft Pinch | `12.0 mm` | `0.45 A` | `70 mm/s` |
| `firm_grasp` | Firm Grasp | `0.0 mm` | `1.50 A` | `90 mm/s` |
| `chess_piece` | Chess Piece | `22.0 mm` | `0.65 A` | `60 mm/s` |

## Program Runner Steps (`grip` and `tool_io`)

Programs in `scripts/runner.py` support two first-class J6 Tool-I/O step types that integrate with `follow_path`, `compliant`, `Retry`, and `Fallback`:

- **`grip`**: drives `flxie2` (`open`, `close`, `grasp`, `move`, `preset`, `unlock`, `reset_error`) or `flxiv` (`suction`, `grasp`, `release`, `reset_error`). Set `"expect_grasp": true` to verify workpiece detection (`FlxiE2` object-caught current spike or `FlxiV` vacuum hold). A missed grasp raises a catchable step failure (`GraspFailed`) so surrounding `Retry` or `Fallback` blocks can recover.
- **`tool_io`**: controls `TGPIO` on `/dev/ttyUT1` with `"action": "rail_24v"` (`"value": 0|1`), `"set_pin"` (`"pin": 0..15`, `"value": 0|1`), or `"wait_pin"` (`"pin": 0..15`, `"value": 0|1`, `"timeout_s": 0.1..300`). A `wait_pin` timeout raises a catchable step failure.

## Offline and C++ Parity Verification

Run the complete Phase 8B verification suite (SDK round-trips, API safety guards, runner recovery, Chromium E2E, and real unmodified C++ Stage 7 `AuxIoManager` 400 Hz isolation):

```bash
python tests/run_all.py --base 101 phase8b
```
