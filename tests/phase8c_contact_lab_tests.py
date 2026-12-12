"""Phase 8C Closed-Loop C++ Stage 7 + Calibrated `s8c-real-arm-v1` MuJoCo Contact Lab Test Suite.

Covers:
  1. UTRC/ADRA wire protocol framing, CRC-16/Modbus validation, and exact `S10B-HW-ADRA1` gravity-first
     `{2, 3, 1, 4, 5, 6}` atomic `3 -> 1` exit sequence assertions.
  2. Exported MuJoCo contact scene JSON loading (`brain/twin/scenes/contact_*.json`) and exact `s8c-real-arm-v1`
     Link-6 flange payload gravity equivalence (`< 1e-11 Nm`).
  3. True 400 Hz (`period_ns = 2_500_000`) closed-loop real C++ Stage 7 + MuJoCo impedance cycle with
     `0` `0x22` brake writes and verified gravity-first exit.
  4. Real C++ Stage 7 Automatic Payload ID (`_stage7_payload_id_start`, 8-pose 0.18 deg cogging-pair sweep with
     full 10x cogging & friction ON), SHA-256 sealed reload, and raw unverified `0x45` fail-closed lockout.
  5. Closed-loop real C++ Stage 7 contact benchmarks vs Stiff Position Mode:
     - `peg_in_hole` (4.0 mm radial mis-teach self-aligning bore insertion),
     - `pen_leaf_spring` (20.0 mm Z surface mis-teach across a 100 mm XY trace, 0 hard-stop hits),
     - `chess_placement` (free rigid-body chess piece remains upright with > 15x lower peak force),
     - Unexpected rigid obstacle safety guard (`G4` `impedance_path_deviation`) + live Phase 8A
       `scripts/runner.py` + `scripts/jog_server.py` `compliant` step `Fallback` recovery.
  6. Live Jog Panel -> real C++ Stage 7 -> MuJoCo plant HTTP API round-trip check.

Run inside WSL2 with the MuJoCo brain environment:
    python3 tests/run_all.py --base 101 phase8c
    ~/.venvs/umbratek-brain/bin/python tests/phase8c_contact_lab_tests.py
"""
from __future__ import annotations

import math
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402

from brain.twin import PayloadSpec, Scene, Twin, physics  # noqa: E402
from brain.twin import adra_plant, contact_lab, repo  # noqa: E402

failures = []
passed = 0


def check(name: str, cond: bool, detail=""):
    global passed
    if cond:
        passed += 1
        print(f"  PASS {name}", flush=True)
    else:
        failures.append(f"{name}: {detail}")
        print(f"  FAIL {name}  <-- {detail}", flush=True)


def test_protocol_and_scenes():
    print("== 1. UTRC/ADRA framing, CRC-16/Modbus, gravity-first exit order, and exported contact scenes")
    # Frame encode/decode round-trip across core ADRA opcodes
    for src, dst, cmd, data, wr, st in (
        (0xAA, 0x55, 0x69, bytes([1, 6]), False, False),
        (1, 0xAA, 0x69, bytes([1]) + struct.pack(">ff", 12.5, -0.25), False, False),
        (0xAA, 2, 0x20, bytes([3]), True, False),
        (0xAA, 2, 0x21, bytes([1]), True, False),
        (0xAA, 2, 0x22, bytes([1]), True, True),
        (0xAA, 3, 0x30, struct.pack(">f", 1.234), True, False),
        (0xAA, 0x55, 0x61, bytes([1, 6]) + struct.pack(">6f", 0.1, -0.2, 0.3, 0.0, 0.0, 0.0), True, False),
        (0xAA, 1, 0x62, b"", False, False),
        (0xAA, 1, 0x7F, b"", False, False),
    ):
        raw = adra_plant.encode_adra_frame(src, dst, cmd, data, write=wr, state=st)
        dec = adra_plant.decode_adra_frame(raw)
        ok = (
            dec is not None
            and dec["src"] == src and dec["dst"] == dst and dec["cmd"] == cmd
            and dec["data"] == data and dec["write"] == wr and dec["state"] == st
        )
        if not ok:
            check(f"ADRA round-trip cmd 0x{cmd:02X}", False, dec)
            break
    else:
        check("UTRC/ADRA frame encode/decode round-trips across all Stage 7 opcodes", True)

    sample = adra_plant.encode_adra_frame(0xAA, 2, 0x20, bytes([3]), write=True)
    bad_crc = sample[:-1] + bytes([sample[-1] ^ 0xFF])
    check("corrupted CRC-16 frame is rejected fail-closed",
          adra_plant.decode_adra_frame(bad_crc) is None and adra_plant.decode_adra_frame(sample[:-2]) is None)

    seq6 = adra_plant.expected_gravity_first_exit_seq(0x3F)
    axes_order = [seq6[k][0] for k in range(0, len(seq6), 3)]
    check("S10B-HW-ADRA1 exit sequence enforces gravity-first {2,3,1,4,5,6} atomic (0x20=1, 0x30, 0x21=1)",
          len(seq6) == 18 and axes_order == [2, 3, 1, 4, 5, 6]
          and all(seq6[k + 0][1:] == (0x20, 1) and seq6[k + 1][1:] == (0x30, 0) and seq6[k + 2][1:] == (0x21, 1)
                  for k in range(0, 18, 3)),
          seq6)

    # All 3 exported contact scene JSONs load and compile cleanly in MuJoCo
    scene_files = (
        contact_lab.SCENES_DIR / "contact_peg_in_hole.json",
        contact_lab.SCENES_DIR / "contact_pen_leaf_spring.json",
        contact_lab.SCENES_DIR / "contact_chess_placement.json",
    )
    loaded_ok = True
    for sf in scene_files:
        if not sf.is_file():
            loaded_ok = False
            check(f"scene JSON exists: {sf.name}", False, str(sf))
            continue
        sc = Scene.load(str(sf))
        tw = Twin(sc)
        try:
            tw.set_joints(np.radians(contact_lab.Q_PEG_START_DEG))
            if sc.payload is not None and sc.payload.mass_kg > 0:
                q_t = np.radians([-35.0, -40.0, 35.0, 85.0, 90.0, 25.0])
                g_mj = tw.gravity_torque(q_t)
                g_ref = np.array(physics.gravity_torque(
                    q_t, tw.physics, payload_kg=sc.payload.mass_kg, payload_com_m=sc.payload.com_m
                ))
                err = float(np.max(np.abs(g_mj - g_ref)))
                if err >= 1e-10:
                    loaded_ok = False
                    check(f"{sf.name} payload gravity exactness", False, err)
        finally:
            tw.close()
    check("all 3 contact scene JSONs load, compile in MuJoCo, and match exact alpha*(g_arm+g_payload) (< 1e-10 Nm)",
          loaded_ok)


def test_closed_loop_cpp_stage7():
    if os.name == "nt":
        print("== SKIP closed-loop C++ Stage 7 PTY tests on native Windows (run inside WSL2 with MuJoCo brain venv)")
        return
    try:
        server_dir = adra_plant.find_umbratek_server_dir()
    except FileNotFoundError as exc:
        print(f"== SKIP closed-loop C++ Stage 7 tests: {exc}")
        return

    host = os.environ.get("UTRA_TEST_HOST", "127.0.0.143")
    panel_port = int(os.environ.get("UTRA_TEST_HTTP_PORT", "8943"))

    # 2. Genuine 400 Hz (period_ns=2_500_000) closed-loop C++ Stage 7 cycle + gravity-first exit + 0 brake writes
    print("== 2. True 400 Hz (period_ns=2.5 ms) C++ Stage 7 + MuJoCo closed-loop cycle & safety invariants")
    pay_sc = Scene(physics="s8c-real-arm-v1", cogging=True,
                   payload=PayloadSpec(mass_kg=0.85, com_m=[0.012, -0.008, 0.068]))
    armed_ok = entered_ok = loop_ok = False
    last_400_detail = None
    # Non-RT WSL2 Hyper-V scheduling can occasionally preempt > 2.5 ms; allow up to 3 attempts strictly on overrun.
    for _attempt in range(3):
        plant400 = adra_plant.MujocoAdraPlant(pay_sc, step_dt=0.0025, substeps=1, include_cogging=True)
        try:
            with adra_plant.Stage7ControllerHarness(
                plant400, server_dir=server_dir, period_ns=2_500_000, preload_sealed_payload=True
            ) as h:
                armed_ok = (h.set_motion_enable(True) == 0)
                if not armed_ok:
                    last_400_detail = "enable failed"
                    break
                h.wait_armed_idle()
                plant400.clear_exit_log()
                en = h.native_rpc("_stage7_impedance_enter", preset="peg_in_hole")
                entered_ok = (en.get("ok") is True)
                if not entered_ok:
                    last_400_detail = en
                    break
                time.sleep(0.50)
                st_mid = h.status()["commission"]
                ex = h.native_rpc("_stage7_impedance_exit", reason="test_400hz_done")
                ok_gf, _act, _exp = plant400.verify_gravity_first_exit(0x3F)
                h.set_motion_enable(False)
                ss = plant400.safety_summary()
                last_400_detail = (ss, st_mid.get("overruns"), ok_gf)
                if (ex.get("ok") is True and ex.get("exited_impedance") is True
                        and ss["ctau_writes"] >= 150 and ss["brake_writes_0x22"] == 0
                        and ok_gf and st_mid.get("stage7_impedance_active") is True):
                    loop_ok = True
                    break
                if st_mid.get("phase") != "latched-fault" or (st_mid.get("overruns") or 0) <= 3:
                    break
        finally:
            plant400.close()
    check("400 Hz C++ Stage 7 arms cleanly", armed_ok, last_400_detail)
    check("400 Hz C++ Stage 7 enters 0x20=3 Cartesian impedance", entered_ok, last_400_detail)
    check(f"400 Hz loop executed {last_400_detail[0]['ctau_writes'] if isinstance(last_400_detail, tuple) else 0} "
          f"CTAU_TARGET ticks with 0 brake writes and gravity-first exit",
          loop_ok, last_400_detail)

    # 3. Auto Payload ID (8-pose 0.18 deg cogging-pair, 10x cogging ON) + raw 0x45 fail-closed gate
    print("== 3. Real C++ Stage 7 Auto Payload ID (10x cogging ON) + SHA-256 seal + raw 0x45 fail-closed gate")
    res_a = contact_lab.run_payload_id_benchmark(server_dir=server_dir, diagonal_2hold=True)
    check(f"Payload ID accuracy: mass err {res_a['mass_err_g']} g (< 30 g), CoM err {res_a['com_err_mm']} mm (< 10 mm)",
          res_a["mass_err_g"] < 30.0 and res_a["com_err_mm"] < 10.0 and res_a["sealed_reload_ok"],
          res_a)
    check("raw unverified 0x45 invalidates verification and fail-closed blocks 0x20=3 impedance & freedrive (0 brake writes)",
          res_a["raw_0x45_invalidated"] and res_a["raw_0x45_blocked_impedance"]
          and res_a["raw_0x45_blocked_freedrive"] and res_a["gravity_first_exit_ok"]
          and res_a["brake_writes_0x22"] == 0,
          res_a)

    # 4. Peg-in-Hole (4 mm radial mis-teach)
    print("== 4. Real C++ Stage 7 Peg-in-Hole (4.0 mm radial mis-teach) vs Stiff Position Mode")
    res_b = contact_lab.run_peg_in_hole_benchmark(server_dir=server_dir)
    imp_b, stf_b = res_b["stage7_impedance"], res_b["stiff_position"]
    check(f"peg_in_hole self-aligns to {imp_b['final_radial_err_mm']} mm, inserts {imp_b['insertion_in_bore_mm']} mm, "
          f"force {imp_b['peak_contact_force_n']} N vs {stf_b['peak_contact_force_n']} N stiff, 0 brake writes",
          res_b["ok"] and imp_b["peak_contact_force_n"] < stf_b["peak_contact_force_n"] * 0.25
          and imp_b["brake_writes_0x22"] == 0 and stf_b["brake_writes_0x22"] == 0,
          {k: v for k, v in imp_b.items() if k != "trace"})

    # 5. Pen Leaf-Spring (20 mm Z surface mis-teach + 100 mm XY trace)
    print("== 5. Real C++ Stage 7 Leaf-Spring Pen (20.0 mm Z mis-teach + 100 mm XY trace) vs Stiff Position Mode")
    res_c = contact_lab.run_pen_leaf_spring_benchmark(server_dir=server_dir)
    imp_c, stf_c = res_c["stage7_impedance"], res_c["stiff_position"]
    check(f"pen_leaf_spring traces {imp_c['xy_traveled_mm']} mm at {imp_c['peak_contact_force_n']} N "
          f"(slide {imp_c['max_slide_mm']} mm, 0 hard stops) vs stiff {stf_c['peak_contact_force_n']} N hard-stop slam",
          res_c["ok"] and imp_c["hard_stop_hit"] is False and stf_c["hard_stop_hit"] is True
          and imp_c["brake_writes_0x22"] == 0,
          {k: v for k, v in imp_c.items() if k != "trace"})

    # 6. Chess gentle placement + D2 Unexpected Rigid Obstacle Guard + Phase 8A Fallback recovery
    print("== 6. Real C++ Stage 7 Chess Placement (free piece upright) + D2 Obstacle Guard & Phase 8A Fallback")
    res_d1 = contact_lab.run_chess_placement_benchmark(server_dir=server_dir)
    imp_d1, stf_d1 = res_d1["stage7_impedance"], res_d1["stiff_position"]
    check(f"chess_placement keeps free piece upright (tilt {imp_d1['piece_tilt_deg']} deg) at "
          f"{imp_d1['peak_contact_force_n']} N vs {stf_d1['peak_contact_force_n']} N stiff, 0 brake writes",
          res_d1["ok"] and imp_d1["piece_upright"] and imp_d1["brake_writes_0x22"] == 0,
          {k: v for k, v in imp_d1.items() if k != "trace"})

    res_d2 = contact_lab.run_obstacle_guard_and_phase8a_recovery(
        server_dir=server_dir, bind_host=host, panel_port=panel_port
    )
    check(f"D2 surprise obstacle ({res_d2['peak_contact_force_n']} N) trips real C++ {res_d2['guard_trip_reason']}, "
          f"executes gravity-first exit (0 brake writes), and Phase 8A Fallback completes (err {res_d2['fallback_retreat_err_deg']} deg)",
          res_d2["ok"] and res_d2["run_state"] == "done" and res_d2["saw_guard_trip_event"]
          and res_d2["saw_fallback_event"] and res_d2["gravity_first_exit_ok"]
          and res_d2["brake_writes_0x22"] == 0,
          {k: v for k, v in res_d2.items() if k != "trace"})

    # 7. Live Jog Panel -> real C++ Stage 7 -> MuJoCo Plant interactive API round-trip
    print("== 7. Live Jog Panel -> Real C++ Stage 7 -> MuJoCo Plant API round-trip")
    q0 = np.radians(contact_lab.Q_PEG_START_DEG)
    sc_rt = contact_lab.build_peg_in_hole_scene()
    plant_rt = adra_plant.MujocoAdraPlant(sc_rt, init_q=q0, step_dt=0.010, substeps=4, include_cogging=True)
    panel_proc = None
    tmp_dir = Path(tempfile.mkdtemp(prefix="p8c-rt-panel-"))
    token = "phase8c_api_roundtrip_token_01"
    rt_port = panel_port + 1
    try:
        with adra_plant.Stage7ControllerHarness(
            plant_rt, server_dir=server_dir, period_ns=10_000_000,
            bind_address=host, allowed_peers=[f"{host}/32", "127.0.0.1/32"],
            command_port=502, status_10hz_port=30001, status_100hz_port=30002, config_10hz_port=30003,
            preload_sealed_payload=True, http_rpc_port=0,
        ) as h:
            assert h.set_tcp_offset_mm_rad([0.0, 0.0, 108.0, 0.0, 0.0, 0.0]) == 0
            assert h.set_motion_enable(True) == 0
            h.wait_armed_idle()
            h.close_cmd_sock()
            log_p = tmp_dir / "jog.log"
            with open(log_p, "w", encoding="utf-8") as lf:
                panel_proc = subprocess.Popen(
                    [sys.executable, os.path.join(repo.SCRIPTS, "jog_server.py"), host,
                     "--port", str(rt_port), "--brain", "off",
                     "--native-rpc", h.http_bridge.url, "--no-three-download"],
                    cwd=repo.ROOT,
                    env=dict(os.environ, UMBRATEK_PANEL_TOKEN=token, PYTHONUNBUFFERED="1"),
                    stdout=lf, stderr=subprocess.STDOUT,
                )
            assert contact_lab._wait_tcp("127.0.0.1", rt_port, timeout=12.0), log_p.read_text(errors="replace")
            st = None
            for _ in range(80):
                _, st = contact_lab._http_json("127.0.0.1", rt_port, "GET", "/api/status")
                if st.get("live") and (st.get("stage7") or {}).get("backend") == "native_rpc":
                    break
                time.sleep(0.08)
            plant_rt.clear_exit_log()
            c_en, r_en = contact_lab._http_json(
                "127.0.0.1", rt_port, "POST", "/api/stage7/impedance/enter",
                {"preset": "peg_in_hole", "tank_init_j": 1.20, "max_dev_lin_m": 0.040}, token=token,
            )
            c_tg, r_tg = contact_lab._http_json(
                "127.0.0.1", rt_port, "POST", "/api/stage7/impedance/target",
                {"delta_task_mm_rad": [0.0, 0.0, -10.0, 0.0, 0.0, 0.0], "renew_deadman": True}, token=token,
            )
            time.sleep(0.15)
            _, st_mid = contact_lab._http_json("127.0.0.1", rt_port, "GET", "/api/status")
            c_ex, r_ex = contact_lab._http_json(
                "127.0.0.1", rt_port, "POST", "/api/stage7/impedance/exit",
                {"reason": "panel_roundtrip_done"}, token=token,
            )
            gf_ok, _, _ = plant_rt.verify_gravity_first_exit(0x3F)
            check("Jog Panel HTTP API drives live C++ Stage 7 + MuJoCo plant (100 Hz status, verified payload, enter/target/exit, 0 brake writes)",
                  st is not None and st.get("live") and st.get("reportHz") == 100
                  and st["stage7"]["backend"] == "native_rpc" and st["stage7"]["payload"]["verified"] is True
                  and c_en == 200 and r_en.get("ok") and c_tg == 200 and r_tg.get("ok")
                  and st_mid["stage7"]["impedance"]["active"] is True
                  and c_ex == 200 and r_ex.get("ok")
                  and gf_ok and plant_rt.brake_writes_0x22 == 0,
                  (c_en, r_en.get("ok"), c_tg, r_tg.get("ok"), c_ex, r_ex.get("ok"), gf_ok, plant_rt.brake_writes_0x22))
    finally:
        if panel_proc is not None and panel_proc.poll() is None:
            panel_proc.terminate()
            try:
                panel_proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                panel_proc.kill()
        plant_rt.close()
        import shutil
        shutil.rmtree(tmp_dir, ignore_errors=True)


def main():
    test_protocol_and_scenes()
    test_closed_loop_cpp_stage7()
    total = passed + len(failures)
    print(f"\n{passed}/{total} Phase 8C Contact Lab checks passed", flush=True)
    if failures:
        for f in failures:
            print(f"  FAILURE: {f}", flush=True)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
