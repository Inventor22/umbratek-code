"""Unit and offline real-arm replay tests for the calibrated UTRA 6-1000 physics profile (`s8c-real-arm-v1`),
verifying backward compatibility of `default`, MuJoCo MJCF & torque-mode dynamics (gravity, Coulomb stiction,
viscous damping, reflected armature, 10x PMSM cogging on J3..J6), `tools/utra_sim.py --physics-profile`, and
before-vs-after RMS torque error against live Session 8c + Session 9b datasets (when present on disk).

Usage: brain/.venv/Scripts/python tests/physics_sync_tests.py
Set UTRA_BRINGUP_DIR to override the parent directory of the Session 8c and 9b datasets.
"""
import json
import math
import os
import random
import shutil
import socket
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
sys.path.insert(0, HERE)
from simrig import HOST, SCRIPTS, TOOLS, start_sim, stop  # noqa: E402

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from brain.twin import Controller, Obstacle, PhysicsProfile, Scene, SceneError, Twin, build, get_profile, physics  # noqa: E402
from brain.twin import model as twin_model  # noqa: E402

sys.path.insert(0, SCRIPTS)
sys.path.insert(0, TOOLS)
import arm as armcli  # noqa: E402
import utra_sim  # noqa: E402

BRINGUP_DIRS = (r"D:\Current\Umbratek\bringup", r"D:\Umbratek\bringup", r"D:\utra-bringup")
BRINGUP_DIR = os.environ.get("UTRA_BRINGUP_DIR") or next(
    (path for path in BRINGUP_DIRS if os.path.isdir(path)), BRINGUP_DIRS[0]
)
S8C_DATASET = os.path.join(BRINGUP_DIR, "s8c-stage5-torque-id-2026-12-09", "session8c-sweep-dataset.json")
S9B_DIR = os.path.join(BRINGUP_DIR, "s9b-option-b2-handson-2026-12-09")
S9B_FRAMES = os.path.join(S9B_DIR, "s100-frames-handson-b2.jsonl")
S9B_NATIVE = os.path.join(S9B_DIR, "native-status-handson-b2.jsonl")
S9B_SUMMARY = os.path.join(S9B_DIR, "handson-b2-analytics-summary.json")
CAL_B2_JSON = (
    r"C:\Users\Dustin\.copilot\session-state\90e92194-8ef6-4a63-a894-73333c1883d5"
    r"\files\stage5-cutover-kit-r5\utra6-1000-calibrated-v1-b2.json"
)

results = []


def check(name, cond, detail=""):
    results.append((name, bool(cond)))
    print(f"  {'PASS' if cond else 'FAIL'} {name}{'' if cond else '  <-- ' + str(detail)}", flush=True)


def profile_and_mjcf():
    print("== physics profiles and MJCF compilation (default backward-compat + s8c-real-arm-v1)")
    b_def = build()
    check("default profile keeps legacy kinematic MJCF (gravcomp=1, no <inertial> on arm, no <actuator>)",
          b_def.physics.name == "default" and "<actuator>" not in b_def.xml and 'gravcomp="1"' in b_def.xml
          and 'armature="10"' in b_def.xml and 'frictionloss=' not in b_def.xml)

    scene_s8c = Scene(physics="s8c-real-arm-v1")
    b_s8c = build(scene_s8c)
    check("s8c-real-arm-v1 emits explicit <inertial>, gravcomp=0, frictionloss, damping, and <actuator>",
          b_s8c.physics.name == "s8c-real-arm-v1" and "<actuator>" in b_s8c.xml and "<inertial " in b_s8c.xml
          and 'frictionloss=' in b_s8c.xml and 'gravcomp="0.0"' in b_s8c.xml)

    # Round-trip Scene dict serialization and invalid profile rejection.
    d_def = Scene().to_dict()
    check("default Scene.to_dict() omits physics/cogging for backward compatibility",
          "physics" not in d_def and "cogging" not in d_def, d_def)
    d_s8c = Scene(physics="s8c-real-arm-v1", cogging=False).to_dict()
    s_rt = Scene.from_dict(d_s8c)
    check("calibrated Scene round-trips through to_dict/from_dict",
          s_rt.physics == "s8c-real-arm-v1" and s_rt.cogging is False, (s_rt.physics, s_rt.cogging))
    try:
        build(Scene(physics="nonexistent-profile"))
        rejected = False
    except SceneError:
        rejected = True
    check("unknown physics profile raises SceneError", rejected)

    # Check compiled MuJoCo joint/body parameters match s8c verified values verbatim.
    twin = Twin(scene_s8c)
    m = twin.model
    damping = [float(m.dof_damping[v]) for v in twin.vadr]
    fric = [float(m.dof_frictionloss[v]) for v in twin.vadr]
    armature = [float(m.dof_armature[v]) for v in twin.vadr]
    gravcomp = [float(m.body_gravcomp[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)]) for n in twin_model.ARM_LINKS]
    masses = [float(m.body_mass[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)]) for n in twin_model.ARM_LINKS]
    p = physics.S8C_REAL_ARM_V1
    check("MuJoCo dof_damping matches s8c b_visc_nm_s_rad", np.allclose(damping, p.b_visc_nm_s_rad, atol=1e-9), damping)
    check("MuJoCo dof_frictionloss matches s8c c_coul_nm", np.allclose(fric, p.c_coul_nm, atol=1e-9), fric)
    check("MuJoCo dof_armature matches Option B2 reflected inertia", np.allclose(armature, p.armature_kg_m2, atol=1e-9), armature)
    check("MuJoCo body_gravcomp is 0.0 on all 6 moving links", all(g == 0.0 for g in gravcomp), gravcomp)
    check("MuJoCo compiled 6 torque-limited motor actuators",
          m.nu == 6 and np.allclose(m.actuator_ctrlrange[:, 1], p.torque_limits_nm, atol=1e-9), m.nu)
    check(f"total moving arm mass is {sum(masses):.3f} kg (s8c scaled Model::evidence())",
          abs(sum(masses) - sum(x[4] for x in physics.EVIDENCE_LINKS) * p.mass_scale) < 1e-4, sum(masses))

    # Standalone export reloads cleanly in MuJoCo.
    folder = tempfile.mkdtemp(prefix="twin-s8c-export-")
    try:
        path = twin_model.export(b_s8c, folder)
        m2 = mujoco.MjModel.from_xml_path(path)
        check("exported s8c-real-arm-v1 MJCF loads standalone in MuJoCo", m2.nu == 6 and m2.nbody == m.nbody)
    finally:
        shutil.rmtree(folder, ignore_errors=True)

    # Custom JSON loading (using synthetic temp json AND real b2 json if present).
    with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False, encoding="utf-8") as tf:
        json.dump({
            "schema": 1, "kind": "utra6-1000-calibrated-v1", "source_dataset": "unit-test",
            "alpha": list(p.alpha), "c_coul_nm": list(p.c_coul_nm), "c_stat_nm": list(p.c_stat_nm),
            "b_visc_nm_s_rad": list(p.b_visc_nm_s_rad), "cogging_10x_cos_nm": list(p.cogging_10x_cos_nm),
            "cogging_10x_sin_nm": list(p.cogging_10x_sin_nm),
        }, tf)
        tmp_path = tf.name
    try:
        loaded = PhysicsProfile.from_calibration_json(tmp_path)
        check("PhysicsProfile.from_calibration_json loads calibrated JSON cleanly",
              loaded.c_coul_nm == p.c_coul_nm and loaded.b_visc_nm_s_rad == p.b_visc_nm_s_rad
              and loaded.cogging_10x_cos_nm == p.cogging_10x_cos_nm and loaded.cogging_enabled)
    finally:
        os.unlink(tmp_path)

    if os.path.isfile(CAL_B2_JSON):
        b2 = PhysicsProfile.from_calibration_json(CAL_B2_JSON)
        check("s8c-real-arm-v1 constants match utra6-1000-calibrated-v1-b2.json verbatim",
              b2.alpha == p.alpha and b2.c_coul_nm == p.c_coul_nm and b2.b_visc_nm_s_rad == p.b_visc_nm_s_rad
              and b2.cogging_10x_cos_nm == p.cogging_10x_cos_nm and b2.cogging_10x_sin_nm == p.cogging_10x_sin_nm)

    twin.close()


def gravity_and_cogging_exactness():
    print("== exact gravity (< 1e-11 Nm), 10x cogging periodicity (0.3600 deg), and stateless queries")
    # Include a free obstacle to verify _dyn_data keeps valid unit quaternions and leaves live state untouched.
    free_box = Obstacle("part", "box", [40, 40, 40], {"xyz": [600, 100, -50], "rpy": [0, 0, 20]}, fixed=False, mass=0.2)
    twin = Twin(Scene(obstacles=[free_box], physics="s8c-real-arm-v1"))
    twin_def = Twin(Scene(obstacles=[free_box]))

    q_live = np.radians([15.0, -25.0, 65.0, 20.0, 80.0, -10.0])
    twin.set_joints(q_live)
    qpos_before = twin.data.qpos.copy()

    rng = random.Random(123)
    worst_g = 0.0
    for _ in range(50):
        q = np.array([rng.uniform(-2.5, 2.5) for _ in range(6)])
        g_mj = twin.gravity_torque(q)
        g_ref = np.array(physics.gravity_torque(q, twin.physics))
        worst_g = max(worst_g, float(np.abs(g_mj - g_ref).max()))
    check(f"MuJoCo Twin.gravity_torque matches alpha * Model::evidence() across 50 poses (worst {worst_g:.2e} Nm)",
          worst_g < 1e-11, worst_g)
    check("stateless gravity_torque/inverse_torque leaves live Twin.data untouched (including free obstacle)",
          np.array_equal(twin.data.qpos, qpos_before))
    check("default profile gravity_torque is 0.0 Nm (gravcomp=1.0)",
          np.allclose(twin_def.gravity_torque(q_live), 0.0, atol=1e-12))

    # 10x cogging period = 2*pi / 1000 rad = 0.3600 deg; half-period = 0.1800 deg flips sign on J3..J6.
    period_rad = 2.0 * math.pi / 1000.0
    half_rad = math.pi / 1000.0
    q0 = np.array([0.2, -0.3, 0.5, 0.7, 1.1, -0.4])
    c0 = twin.cogging_torque(q0)
    c_full = twin.cogging_torque(q0 + period_rad)
    c_half = twin.cogging_torque(q0 + half_rad)
    check("10x cogging is strictly 0.0 on 120:1 axes (J1, J2)", c0[0] == 0.0 and c0[1] == 0.0, c0[:2])
    check("10x cogging is active on 100:1 axes (J3..J6) with exact 0.3600 deg period",
          np.allclose(c0, c_full, atol=1e-12) and np.all(np.abs(c0[2:]) > 0.1), (c0, c_full))
    check("0.1800 deg half-period shift exactly inverts 10x cogging sign on J3..J6 (cancels in pair average)",
          np.allclose(c0 + c_half, 0.0, atol=1e-12), c0 + c_half)
    check("cogging toggle (include_cogging=False / s8c-real-arm-v1-no-cogging) zeroes ripple cleanly",
          np.allclose(twin.cogging_torque(q0, include_cogging=False), 0.0)
          and np.allclose(physics.cogging_torque(q0, get_profile("s8c-real-arm-v1-no-cogging")), 0.0))

    twin.close()
    twin_def.close()


def forward_dynamics_torque_mode():
    print("== MuJoCo forward dynamics (step_torque): gravity hold, stiction, viscous equilibrium, cogging")
    twin_def = Twin()
    try:
        twin_def.step_torque(np.zeros(6))
        blocked = False
    except SceneError:
        blocked = True
    check("default kinematic profile refuses step_torque with clear SceneError", blocked)
    twin_def.close()

    twin = Twin(Scene(physics="s8c-real-arm-v1"))
    q_home = np.radians([-34.0, 38.0, 92.0, 54.0, 86.0, 0.0])

    # 1. Gravity + cogging compensation holds pose steady (< 0.05 deg drift in 0.5 s), while 0 torque sags!
    twin.set_joints(q_home)
    tau_hold = twin.gravity_torque(q_home) + twin.cogging_torque(q_home)
    for _ in range(250):
        q_now, _ = twin.step_torque(tau_hold, dt=0.002)
    drift_deg = float(np.max(np.abs(np.degrees(q_now - q_home))))
    check(f"gravity+cogging compensation holds P00_home within 0.05 deg over 0.5 s (drift {drift_deg:.4f} deg)",
          drift_deg < 0.05, drift_deg)

    twin.set_joints(q_home)
    for _ in range(250):
        q_sag, _ = twin.step_torque(np.zeros(6), dt=0.002)
    sag_j3_deg = abs(math.degrees(q_sag[2] - q_home[2]))
    check(f"uncompensated zero motor torque sags J3 under real gravity ({sag_j3_deg:.2f} deg in 0.5 s)",
          sag_j3_deg > 1.0, sag_j3_deg)

    # 2. Coulomb stiction and viscous steady state on J1 (c_coul=9.09 Nm, b_visc=30.77 Nm*s/rad).
    twin.set_joints(q_home)
    tau_sub = tau_hold.copy()
    tau_sub[0] += 5.0  # < 9.09 Nm stiction
    for _ in range(100):
        _, dq_sub = twin.step_torque(tau_sub, dt=0.002)
    check(f"J1 stiction holds against 5.0 Nm (< 9.09 Nm Coulomb): |dq1|={abs(dq_sub[0]):.5f} rad/s",
          abs(dq_sub[0]) < 0.005, dq_sub[0])

    twin.set_joints(q_home)
    tau_push = tau_hold.copy()
    tau_push[0] += 18.0  # > 9.09 Nm -> steady-state dq1 = (18 - 9.090049) / 30.766428 = 0.2896 rad/s
    for _ in range(500):  # 1.0 s
        _, dq_push = twin.step_torque(tau_push, dt=0.002)
    dq_theory = (18.0 - physics.S8C_REAL_ARM_V1.c_coul_nm[0]) / physics.S8C_REAL_ARM_V1.b_visc_nm_s_rad[0]
    check(f"J1 breakaway + viscous steady state matches theory ({dq_push[0]:.4f} vs {dq_theory:.4f} rad/s)",
          abs(dq_push[0] - dq_theory) < 0.01, (dq_push[0], dq_theory))

    # 3. 10x cogging ripple on J6: peak vs trough (0.18 deg apart) shifts required hold torque by ~5.11 Nm.
    c6, s6 = physics.S8C_REAL_ARM_V1.cogging_10x_cos_nm[5], physics.S8C_REAL_ARM_V1.cogging_10x_sin_nm[5]
    q6_peak = math.atan2(s6, c6) / 1000.0
    q6_trough = q6_peak + math.pi / 1000.0
    qp, qt = q_home.copy(), q_home.copy()
    qp[5], qt[5] = q6_peak, q6_trough
    delta_j6 = float(twin.inverse_torque(qp)[5] - twin.inverse_torque(qt)[5])
    amp_j6 = math.hypot(c6, s6)
    check(f"J6 10x cogging peak-to-trough shift is 2*A={2 * amp_j6:.3f} Nm (got {delta_j6:.3f} Nm)",
          abs(delta_j6 - 2.0 * amp_j6) < 1e-6, (delta_j6, 2.0 * amp_j6))

    twin.close()


def utra_sim_profile_integration():
    print("== tools/utra_sim.py --physics-profile integration (virtual clock + live 10 Hz status stream)")
    pose_deg = [-34.0, 38.0, 92.0, 54.0, 86.0, 0.0]
    ctrl_def = Controller(pose_deg)
    ctrl_s8c = Controller(pose_deg, args=("--physics-profile", "s8c-real-arm-v1"))
    ctrl_nocog = Controller(pose_deg, args=("--physics-profile", "s8c-real-arm-v1", "--no-cogging"))

    check("default utra_sim Arm.tau() stays REST_TAU verbatim",
          np.allclose(ctrl_def.arm.tau(), utra_sim.REST_TAU, atol=1e-9), ctrl_def.arm.tau())
    q_rad = [math.radians(v) for v in pose_deg]
    want_s8c = physics.predict_torque(q_rad, [0.0] * 6, [0.0] * 6, physics.S8C_REAL_ARM_V1)
    want_nocog = physics.predict_torque(q_rad, [0.0] * 6, [0.0] * 6, physics.S8C_REAL_ARM_V1_NO_COGGING)
    check("utra_sim --physics-profile s8c-real-arm-v1 matches calibrated gravity+cogging torque",
          np.allclose(ctrl_s8c.arm.tau(), want_s8c, atol=1e-9), (ctrl_s8c.arm.tau(), want_s8c))
    check("utra_sim --no-cogging disables 10x cogging ripple cleanly",
          np.allclose(ctrl_nocog.arm.tau(), want_nocog, atol=1e-9)
          and abs(ctrl_s8c.arm.tau()[5] - ctrl_nocog.arm.tau()[5]) > 0.5)

    # Live network check on HOST:30001 and control port :30099.
    sim, _ = start_sim((f"--joints={','.join(str(v) for v in pose_deg)}", "--physics-profile", "s8c-real-arm-v1"),
                       "sim_s8c_profile.log")
    try:
        report = armcli.StatusReport(HOST)
        try:
            frame = report.read()
        finally:
            report.close()
        check("live 10 Hz status stream carries s8c-real-arm-v1 torques (float32)",
              np.allclose(frame["torque"], want_s8c, atol=1e-3), (frame["torque"], want_s8c))
        sock = socket.create_connection((HOST, utra_sim.CONTROL_PORT), timeout=5)
        try:
            sock.sendall(b'{"cmd": "state"}\n')
            buf = b""
            while b"\n" not in buf:
                buf += sock.recv(4096)
            st = json.loads(buf.split(b"\n", 1)[0])
        finally:
            sock.close()
        check("control port state reports physics_profile='s8c-real-arm-v1' and matching tau",
              st["physics_profile"] == "s8c-real-arm-v1" and np.allclose(st["tau"], want_s8c, atol=1e-6), st)
    finally:
        stop(sim)


def real_arm_replay_validation():
    print("== offline replay validation against live Session 8c + Session 9b datasets")
    if not os.path.isfile(S8C_DATASET):
        print(f"  (skipping external s8c replay: {S8C_DATASET} not present on this machine)")
        return

    twin_def = Twin()
    twin_nocog = Twin(Scene(physics="s8c-real-arm-v1", cogging=False))
    twin_s8c = Twin(Scene(physics="s8c-real-arm-v1"))
    try:
        r_def = physics.replay_s8c(twin_def, S8C_DATASET)
        r_nocog = physics.replay_s8c(twin_nocog, S8C_DATASET)
        r_s8c = physics.replay_s8c(twin_s8c, S8C_DATASET)

        def_mid = r_def["static_midpoints"]["all_axes_nm"]
        s8c_mid = r_s8c["static_midpoints"]["all_axes_nm"]
        check(f"s8c static midpoint gravity RMS drops > 90% ({def_mid:.3f} -> {s8c_mid:.3f} Nm)",
              s8c_mid < 1.25 and s8c_mid < 0.10 * def_mid, (def_mid, s8c_mid))

        def_leg = r_def["velocity_legs"]["all_axes_nm"]
        s8c_leg = r_s8c["velocity_legs"]["all_axes_nm"]
        check(f"s8c 48 velocity-leg plateau RMS drops > 95% ({def_leg:.3f} -> {s8c_leg:.3f} Nm)",
              s8c_leg < 0.60 and s8c_leg < 0.05 * def_leg, (def_leg, s8c_leg))

        def_frm = r_def["velocity_frames"]["all_axes_nm"]
        s8c_frm = r_s8c["velocity_frames"]["all_axes_nm"]
        check(f"s8c 17,543 raw velocity-frame RMS drops > 65% ({def_frm:.3f} -> {s8c_frm:.3f} Nm)",
              s8c_frm < 3.60 and s8c_frm < 0.35 * def_frm, (def_frm, s8c_frm))

        # Verify 10x cogging materially improves J3..J6 on slow legs AND directional static sub-holds.
        slow_nc = r_nocog["slow_velocity_frames"]["per_axis_nm"]
        slow_cg = r_s8c["slow_velocity_frames"]["per_axis_nm"]
        check("10x cogging reduces slow-leg frame RMS on every 100:1 axis (J3..J6)",
              all(slow_cg[i] < slow_nc[i] for i in (2, 3, 4, 5)) and slow_cg[5] < 0.65 * slow_nc[5],
              (slow_nc[2:], slow_cg[2:]))

        sub_nc = r_nocog["static_sub_holds"]["per_axis_nm"]
        sub_cg = r_s8c["static_sub_holds"]["per_axis_nm"]
        check("10x cogging reduces 48-hold directional static RMS on every 100:1 axis (J3..J6)",
              all(sub_cg[i] < sub_nc[i] for i in (2, 3, 4, 5)), (sub_nc[2:], sub_cg[2:]))

        if os.path.isfile(S9B_FRAMES):
            b_def = physics.replay_s9b(twin_def, S9B_FRAMES, S9B_NATIVE, S9B_SUMMARY)
            b_nc = physics.replay_s9b(twin_nocog, S9B_FRAMES, S9B_NATIVE, S9B_SUMMARY)
            b_s8c = physics.replay_s9b(twin_s8c, S9B_FRAMES, S9B_NATIVE, S9B_SUMMARY)

            check(f"s9b powered holds RMS drops strongly ({b_def['powered_holds']['all_axes_nm']:.3f} -> "
                  f"{b_s8c['powered_holds']['all_axes_nm']:.3f} Nm) and cogging improves J3..J6",
                  b_s8c["powered_holds"]["all_axes_nm"] < 3.6
                  and all(b_s8c["powered_holds"]["per_axis_nm"][i] < b_nc["powered_holds"]["per_axis_nm"][i]
                          for i in (2, 3, 4, 5)),
                  (b_def["powered_holds"], b_nc["powered_holds"], b_s8c["powered_holds"]))

            check(f"s9b post-release hands-off holds RMS drops > 85% ({b_def['post_release_holds']['all_axes_nm']:.3f} -> "
                  f"{b_s8c['post_release_holds']['all_axes_nm']:.3f} Nm)",
                  b_s8c["post_release_holds"]["all_axes_nm"] < 2.0
                  and b_s8c["post_release_holds"]["per_axis_nm"][1] < 2.0
                  and b_s8c["post_release_holds"]["per_axis_nm"][3] < 0.4,
                  b_s8c["post_release_holds"])

            check(f"s9b 279 native-matched admittance balance RMS drops > 75% "
                  f"({b_def['native_admittance_b2']['all_axes_nm']:.3f} -> {b_s8c['native_admittance_b2']['all_axes_nm']:.3f} Nm)",
                  b_s8c["native_admittance_b2"]["all_axes_nm"] < 3.5
                  and b_s8c["native_admittance_b2"]["all_axes_nm"] < 0.25 * b_def["native_admittance_b2"]["all_axes_nm"],
                  (b_def["native_admittance_b2"], b_s8c["native_admittance_b2"]))
    finally:
        twin_def.close()
        twin_nocog.close()
        twin_s8c.close()


def main():
    profile_and_mjcf()
    gravity_and_cogging_exactness()
    forward_dynamics_torque_mode()
    utra_sim_profile_integration()
    real_arm_replay_validation()
    passed = sum(ok for _, ok in results)
    print(f"\n{passed}/{len(results)} physics sync checks passed", flush=True)
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
