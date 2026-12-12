"""The twin: the arm on its cart in the cell, as a MuJoCo model generated from the repo's sources (model.py), with its
joints following the controller's stand-in (coupling.py), obstacles that can be placed and moved, contacts, keep-out
zone clearances and simulated RGB-D cameras (cameras.py).

    twin = Twin(Scene.load("brain/twin/scenes/example.json"))
    twin.follow(t, joints_rad)           # the arm where the controller has it at time t; free obstacles step along
    frame = twin.render("overhead")      # rgb, depth, K, T_base_camera
    twin.contacts()                      # what the arm or tool touches
    snap = twin.snapshot()               # its state now, for another thread to render or send (Snapshot)
"""
from __future__ import annotations

import dataclasses
import math

import numpy as np

from . import model as twin_model
from . import physics as twin_physics
from . import repo
from .cameras import Cameras, frame_of

MAX_CATCH_UP_S = 0.25  # after a longer gap between follow() calls, free obstacles jump rather than replay it all


@dataclasses.dataclass(frozen=True, eq=False)
class Layout:
    """One build of the twin's model, as other threads see it: they may read the model, never change it."""
    revision: int  # counts the twin's builds, from 1
    model: object  # the compiled MjModel
    built: object  # model.Built: the MJCF, cameras, obstacles
    scene: dict  # the Scene it was built from, as Scene.to_dict() gave it then (later moves aren't in it)
    fingerprint: str  # model.fingerprint(built)
    seen: list  # geom id -> "kind: label" for what cameras see, else None
    qadr: np.ndarray  # the arm's joints' addresses in qpos
    free: dict  # free obstacle -> (qpos address, dof address)
    mocap: dict  # fixed obstacle -> mocap index


@dataclasses.dataclass(eq=False)
class Snapshot:
    """The twin's state at one step of its loop: copies, so another thread can use them while the loop carries on."""
    layout: Layout
    t: float  # s, on the controller's clock
    qpos: np.ndarray
    mocap_pos: np.ndarray
    mocap_quat: np.ndarray
    seq: int = 0  # set by whoever publishes it (server.TwinServer.publish)

    def joints(self):
        """The arm's joints (rad)."""
        return self.qpos[self.layout.qadr]

    def obstacles(self):
        """Where each obstacle is: {name: [x, y, z (m), qw, qx, qy, qz]}, base frame, its body's pose exactly."""
        out = {}
        for name in self.layout.built.obstacles:
            if name in self.layout.free:
                a = self.layout.free[name][0]
                out[name] = self.qpos[a:a + 7].tolist()
            else:
                k = self.layout.mocap[name]
                out[name] = self.mocap_pos[k].tolist() + self.mocap_quat[k].tolist()
        return out

    def sample(self):
        """What GET /pose and /pose/stream send: the model's own units (metres, radians), unrounded, and which build
        they belong to (its revision, and its fingerprint: a follower needs a new model exactly when that changes)."""
        return {"seq": self.seq, "time": self.t, "revision": self.layout.revision,
                "fingerprint": self.layout.fingerprint, "joints": self.joints().tolist(), "obstacles": self.obstacles()}


class Twin:
    def __init__(self, scene=None):
        self.scene = scene or twin_model.Scene()
        self.cameras = None
        self.t, self.q = None, None
        self.revision = 0
        self._build()

    # ---- building -------------------------------------------------------------------------------------------------
    def _build(self):
        import mujoco
        keep = None
        if self.cameras is not None:
            keep = (self.data.qpos[self.qadr].copy(), {n: (self.data.qpos[a:a + 7].copy(), self.data.qvel[v:v + 6].copy())
                                                       for n, (a, v) in self.free.items()})
            self.cameras.close()
        self.built = twin_model.build(self.scene)
        self.physics = self.built.physics
        self.model = twin_model.compile_model(self.built)
        self.data = mujoco.MjData(self.model)
        self._dyn_data = mujoco.MjData(self.model)
        m = self.model
        joints = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n) for n in twin_model.JOINTS]
        self.qadr = np.array([m.jnt_qposadr[j] for j in joints])
        self.vadr = np.array([m.jnt_dofadr[j] for j in joints])
        self.flange_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, twin_model.FLANGE)
        self.slide_qadr = None
        if self.scene.flange_slide is not None:
            sj = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, self.scene.flange_slide.name)
            if sj >= 0:
                self.slide_qadr = int(m.jnt_qposadr[sj])
        self.geoms = [self.built.labels.get(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g)) for g in range(m.ngeom)]
        self.seen = [self.built.seen.get(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g)) for g in range(m.ngeom)]
        self.free, self.mocap = {}, {}
        for name, o in self.built.obstacles.items():
            body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"obstacle_{name}")
            if o.fixed:
                self.mocap[name] = m.body_mocapid[body]
            else:
                j = m.body_jntadr[body]
                self.free[name] = (m.jnt_qposadr[j], m.jnt_dofadr[j])
        if keep is not None:
            self.data.qpos[self.qadr] = keep[0]
            for name, (qpos, qvel) in keep[1].items():
                if name in self.free:
                    a, v = self.free[name]
                    self.data.qpos[a:a + 7], self.data.qvel[v:v + 6] = qpos, qvel
        mujoco.mj_forward(m, self.data)
        self.cameras = Cameras(m)
        self.revision += 1
        self.layout = Layout(self.revision, m, self.built, self.scene.to_dict(), twin_model.fingerprint(self.built),
                             self.seen, self.qadr, dict(self.free), dict(self.mocap))

    def close(self):
        if self.cameras is not None:
            self.cameras.close()

    def snapshot(self):
        """The twin's state now (a Snapshot: copies, with this build's Layout), for another thread to render or send
        while this one carries on."""
        return Snapshot(self.layout, self.t if self.t is not None else 0.0, self.data.qpos.copy(),
                        self.data.mocap_pos.copy(), self.data.mocap_quat.copy())

    # ---- the arm --------------------------------------------------------------------------------------------------
    def set_joints(self, q, qd=None):
        """Put the arm at joints q (rad), moving at qd (rad/s, default still), and update everything that follows."""
        import mujoco
        self.data.qpos[self.qadr] = q
        self.data.qvel[self.vadr] = 0.0 if qd is None else qd
        mujoco.mj_forward(self.model, self.data)

    def follow(self, t, q):
        """The arm where the controller has it at time t (s, its clock): joints q (rad). Free obstacles are stepped
        from the last call with the arm moving steadily between the two, so it pushes what it meets."""
        import mujoco
        q = np.asarray(q, dtype=float)
        if self.t is None or t <= self.t:
            self.set_joints(q)
        elif not self.free:
            self.set_joints(q, (q - self.q) / (t - self.t))
        else:
            dt = self.model.opt.timestep
            span = min(t - self.t, MAX_CATCH_UP_S)
            steps = max(1, int(math.ceil(span / dt - 1e-9)))
            qd = (q - self.q) / (t - self.t)
            for k in range(1, steps + 1):
                self.data.qpos[self.qadr] = q - qd * (span - k * span / steps)
                self.data.qvel[self.vadr] = qd
                mujoco.mj_step(self.model, self.data)
            self.set_joints(q, qd)
        self.t, self.q = t, q

    def flange(self):
        """base <- flange (4x4, metres)."""
        T = np.eye(4)
        T[:3, :3] = self.data.xmat[self.flange_body].reshape(3, 3)
        T[:3, 3] = self.data.xpos[self.flange_body]
        return T

    def fk(self, q):
        """base <- flange for joints q (rad), by the twin's model; kinematics only (contacts and cameras aren't
        updated: call set_joints or follow for those)."""
        import mujoco
        self.data.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.model, self.data)
        return self.flange()

    def tcp(self):
        """base <- tool point of the cell's tool in use (the flange without a cell)."""
        return self.flange() @ self.built.tool

    def link_poses(self):
        """base <- each moving link (4x4, metres), J1's link first."""
        import mujoco
        out = []
        for name in twin_model.ARM_LINKS:
            b = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, name)
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = self.data.xmat[b].reshape(3, 3), self.data.xpos[b]
            out.append(T)
        return out

    # ---- physics / torque-mode dynamics ---------------------------------------------------------------------------
    def _static_mujoco_gravity(self, q):
        """Uncompensated MuJoCo gravity torque (qfrc_bias at dq=0) using scratch _dyn_data, without mutating data."""
        import mujoco
        d = self._dyn_data
        d.qpos[:] = self.model.qpos0
        d.qvel[:] = 0.0
        d.qacc[:] = 0.0
        d.qpos[self.qadr] = q
        mujoco.mj_forward(self.model, d)
        return d.qfrc_bias[self.vadr].copy(), d.qfrc_gravcomp[self.vadr].copy()

    def _payload_params(self):
        pay = self.scene.payload
        if pay is None or float(pay.mass_kg) <= 0.0:
            return 0.0, (0.0, 0.0, 0.0)
        return float(pay.mass_kg), tuple(float(v) for v in pay.com_m)

    def _gravity_residual(self, q_arr, net_static):
        """Difference (tau_grav_calibrated - net_mj_static) to inject via qfrc_applied so MuJoCo matches exact
        per-axis alpha * (g_arm + g_payload) + tau_bias_nm."""
        if not self.physics.use_explicit_inertials:
            return np.zeros(twin_physics.AXES, dtype=float)
        pmass, pcom = self._payload_params()
        if pmass > 0.0:
            g_cal = np.asarray(
                twin_physics.gravity_torque(q_arr, self.physics, payload_kg=pmass, payload_com_m=pcom),
                dtype=float,
            )
            return g_cal - net_static
        ratio = np.asarray(self.physics.alpha, dtype=float) / float(self.physics.mass_scale)
        return (ratio - 1.0) * net_static + np.asarray(self.physics.tau_bias_nm, dtype=float)

    def gravity_torque(self, q=None):
        """Net static gravity torque (Nm) for joints `q` (default: current), scaled by the profile's per-axis alpha.
        Returns zeros for gravcomp=1.0 profiles ('default')."""
        q_arr = self.data.qpos[self.qadr] if q is None else np.asarray(q, dtype=float)
        g_bias, g_comp = self._static_mujoco_gravity(q_arr)
        net = g_bias - g_comp
        if not self.physics.use_explicit_inertials:
            return net
        return net + self._gravity_residual(q_arr, net)

    def cogging_torque(self, q=None, include_cogging=None, scale=None):
        """10x-per-motor-rev (N=1000/rev, 0.3600 deg period) PMSM cogging torque (Nm) on J3..J6."""
        q_arr = self.data.qpos[self.qadr] if q is None else np.asarray(q, dtype=float)
        return np.asarray(
            twin_physics.cogging_torque(q_arr, self.physics, include_cogging=include_cogging, scale=scale),
            dtype=float,
        )

    def friction_torque(self, dq=None, smooth=True):
        """Joint friction torque (Nm): Stribeck/Coulomb + viscous damping for this profile (scaled by friction_scale)."""
        dq_arr = self.data.qvel[self.vadr] if dq is None else np.asarray(dq, dtype=float)
        base = np.asarray(twin_physics.friction_torque(dq_arr, self.physics, smooth=smooth), dtype=float)
        return base * float(self.scene.friction_scale)

    def inverse_torque(self, q=None, dq=None, ddq=None, include_cogging=None, smooth_friction=True):
        """Required motor torque (Nm) at `(q, dq, ddq)` computed from MuJoCo's rigid-body dynamics (M(q)*ddq +
        C(q, dq) + g_mj(q)) plus per-axis gravity scale alpha, joint friction, and optional 10x PMSM cogging."""
        import mujoco
        q_arr = self.data.qpos[self.qadr] if q is None else np.asarray(q, dtype=float)
        dq_arr = np.zeros(twin_physics.AXES, dtype=float) if dq is None else np.asarray(dq, dtype=float)
        ddq_arr = np.zeros(twin_physics.AXES, dtype=float) if ddq is None else np.asarray(ddq, dtype=float)

        g_bias_static, g_comp_static = self._static_mujoco_gravity(q_arr)
        d = self._dyn_data
        d.qpos[:] = self.model.qpos0
        d.qvel[:] = 0.0
        d.qacc[:] = 0.0
        d.qpos[self.qadr] = q_arr
        d.qvel[self.vadr] = dq_arr
        mujoco.mj_forward(self.model, d)
        ddq_full = np.zeros(self.model.nv, dtype=float)
        ddq_full[self.vadr] = ddq_arr
        qfrc_inert = np.zeros(self.model.nv, dtype=float)
        mujoco.mj_mulM(self.model, d, qfrc_inert, ddq_full)
        tau = qfrc_inert[self.vadr] + d.qfrc_bias[self.vadr] - d.qfrc_gravcomp[self.vadr]
        if self.physics.use_explicit_inertials:
            net_static = g_bias_static - g_comp_static
            tau = tau + self._gravity_residual(q_arr, net_static)
        tau = tau + self.friction_torque(dq_arr, smooth=smooth_friction)
        tau = tau + self.cogging_torque(q_arr, include_cogging=include_cogging)
        return tau

    def apply_physics_forces(self, tau_ext=None, include_cogging=None):
        """Apply calibrated internal joint torques not native to MJCF (per-axis alpha gravity residual and 10x PMSM
        cogging ripple) plus optional external torque `tau_ext` (e.g. human hand push in freedrive) to qfrc_applied."""
        q_arr = self.data.qpos[self.qadr]
        applied = np.zeros(twin_physics.AXES, dtype=float)
        if self.physics.use_explicit_inertials:
            g_bias_static, g_comp_static = self._static_mujoco_gravity(q_arr)
            net_static = g_bias_static - g_comp_static
            applied -= self._gravity_residual(q_arr, net_static)
        applied -= self.cogging_torque(q_arr, include_cogging=include_cogging)
        if tau_ext is not None:
            applied += np.asarray(tau_ext, dtype=float)
        self.data.qfrc_applied[self.vadr] = applied
        return applied

    def slide_compression_mm(self):
        """Current flange slide compression in mm (0.0 if no flange_slide is configured)."""
        if self.slide_qadr is None:
            return 0.0
        return float(self.data.qpos[self.slide_qadr]) * 1000.0

    def contact_wrench(self):
        """Net base-frame contact wrench acting ON the arm/tool from MuJoCo mj_contactForce.

        Returns {"force_n": [fx, fy, fz], "torque_nm": [mx, my, mz], "force_mag_n": float,
        "max_normal_n": float, "count": int, "pairs": [...]}.
        """
        import mujoco
        tcp_pos = self.tcp()[:3, 3]
        f_total = np.zeros(3, dtype=float)
        m_total = np.zeros(3, dtype=float)
        max_normal = 0.0
        count = 0
        pairs = []
        cf = np.zeros(6, dtype=float)
        for i in range(self.data.ncon):
            c = self.data.contact[i]
            g1 = self.geoms[c.geom1] or ("?", "?")
            g2 = self.geoms[c.geom2] or ("?", "?")
            g1_arm = g1[0] in ("arm", "tool")
            g2_arm = g2[0] in ("arm", "tool")
            if g1_arm == g2_arm:
                continue
            mujoco.mj_contactForce(self.model, self.data, i, cf)
            # In MuJoCo, cf[:3] is [normal, t1, t2] in contact frame (rows of frame) acting FROM geom1 ON geom2.
            R_c = c.frame.reshape(3, 3)
            f_1on2 = R_c.T @ cf[:3]
            f_on_arm = f_1on2 if g2_arm else -f_1on2
            f_total += f_on_arm
            m_total += np.cross(c.pos - tcp_pos, f_on_arm)
            fn = float(abs(cf[0]))
            if fn > max_normal:
                max_normal = fn
            count += 1
            a, b = (g1, g2) if g1_arm else (g2, g1)
            pairs.append({
                "a": a[1], "b": b[1], "normal_n": round(fn, 4),
                "force_n": [round(float(v), 4) for v in f_on_arm],
                "at_mm": [round(float(v) * 1000.0, 2) for v in c.pos],
            })
        return {
            "force_n": [float(v) for v in f_total],
            "torque_nm": [float(v) for v in m_total],
            "force_mag_n": float(np.linalg.norm(f_total)),
            "max_normal_n": float(max_normal),
            "count": count,
            "pairs": pairs,
        }

    def step_torque(self, tau_cmd, dt=None, tau_ext=None, include_cogging=None):
        """Advance MuJoCo forward dynamics in torque-control / freedrive mode over `dt` seconds (default: one model
        timestep) with motor torques `tau_cmd` (Nm), native MuJoCo Coulomb frictionloss & viscous damping, exact
        per-axis gravity scale alpha, optional 10x cogging ripple, and optional external hand torque `tau_ext`."""
        import mujoco
        if self.model.nu < twin_physics.AXES:
            raise twin_model.SceneError(
                f"Torque-mode stepping requires a calibrated physics profile with actuators (got {self.physics.name!r}; "
                "use Scene(physics='s8c-real-arm-v1'))."
            )
        step_dt = self.model.opt.timestep
        span = step_dt if dt is None else float(dt)
        if span <= 0.0:
            raise twin_model.SceneError(f"dt must be positive, got {dt!r}.")
        steps = max(1, int(round(span / step_dt)))
        tau_arr = np.asarray(tau_cmd, dtype=float)
        if tau_arr.shape != (twin_physics.AXES,):
            raise twin_model.SceneError(f"tau_cmd must have {twin_physics.AXES} torques (Nm), got shape {tau_arr.shape}.")
        for _ in range(steps):
            self.data.ctrl[:twin_physics.AXES] = tau_arr
            self.apply_physics_forces(tau_ext=tau_ext, include_cogging=include_cogging)
            mujoco.mj_step(self.model, self.data)
        self.t = (0.0 if self.t is None else self.t) + steps * step_dt
        self.q = self.data.qpos[self.qadr].copy()
        return self.q, self.data.qvel[self.vadr].copy()

    # ---- obstacles ------------------------------------------------------------------------------------------------
    def add_obstacle(self, obstacle):
        """Place an Obstacle (rebuilds the model; the arm and free obstacles keep their state)."""
        if any(o.name == obstacle.name for o in self.scene.obstacles):
            raise twin_model.SceneError(f"There's already an obstacle called {obstacle.name!r}.")
        self.scene.obstacles.append(obstacle.check())
        try:
            self._build()
        except Exception:
            self.scene.obstacles.pop()
            self._build()
            raise

    def remove_obstacle(self, name):
        self._obstacle(name)
        self.scene.obstacles = [o for o in self.scene.obstacles if o.name != name]
        self._build()

    def move_obstacle(self, name, pose, frame=None):
        """Move an obstacle to `pose` ({"xyz": mm, "rpy": deg}) in `frame` (default: its own). A free one stops."""
        import mujoco
        o = self._obstacle(name)
        twin_model.check_pose(pose, f"obstacle {name!r}")
        frame = frame or o.frame
        base = np.eye(4) if frame == "base" else twin_model.matrix(self.built.cell.frame_matrix(frame)) \
            if self.built.cell is not None else None
        if base is None:
            raise twin_model.SceneError(f"Frame {frame!r}: the scene has no cell.")
        T = base @ twin_model.matrix(repo.spine("kinematics").pose_to_matrix(pose))
        o.pose, o.frame = pose, frame
        if o.fixed:
            k = self.mocap[name]
            self.data.mocap_pos[k], self.data.mocap_quat[k] = T[:3, 3], twin_model.quat(T)
        else:
            a, v = self.free[name]
            self.data.qpos[a:a + 3], self.data.qpos[a + 3:a + 7] = T[:3, 3], twin_model.quat(T)
            self.data.qvel[v:v + 6] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def obstacle_pose(self, name):
        """base <- obstacle (4x4, metres), where it is now."""
        import mujoco
        self._obstacle(name)
        b = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"obstacle_{name}")
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = self.data.xmat[b].reshape(3, 3), self.data.xpos[b]
        return T

    def _obstacle(self, name):
        for o in self.scene.obstacles:
            if o.name == name:
                return o
        raise twin_model.SceneError(f"There's no obstacle called {name!r}.")

    # ---- contacts and clearances ----------------------------------------------------------------------------------
    def contacts(self, include_world=False):
        """What touches what now: [{"a", "b" (labels), "kinds", "depth_mm" (penetration), "at_mm" (base frame)}],
        the arm or tool first. Free obstacles resting on the world are left out unless include_world."""
        out = []
        for i in range(self.data.ncon):
            c = self.data.contact[i]
            a, b = self.geoms[c.geom1] or ("?", "?"), self.geoms[c.geom2] or ("?", "?")
            if b[0] in ("arm", "tool") and a[0] not in ("arm", "tool"):
                a, b = b, a
            if not include_world and a[0] not in ("arm", "tool"):
                continue
            out.append({"a": a[1], "b": b[1], "kinds": [a[0], b[0]], "depth_mm": round(-c.dist * 1000.0, 3),
                        "at_mm": [round(v * 1000.0, 2) for v in c.pos]})
        return out

    def zone_clearances(self):
        """For each keep-out zone, the arm or tool part nearest to it: {zone: (gap mm, part)}; a negative gap is
        inside. The spine keeps 10 mm (utra_model.MARGIN_M) from every zone; the twin shows what happened."""
        import mujoco
        out = {}
        zones = [g for g, info in enumerate(self.geoms) if info and info[0] == "zone"]
        parts = [g for g, info in enumerate(self.geoms) if info and info[0] in ("arm", "tool")]
        fromto = np.zeros(6)
        for z in zones:
            best = (math.inf, None)
            for p in parts:
                d = mujoco.mj_geomDistance(self.model, self.data, p, z, 1.0, fromto)
                if d < best[0]:
                    best = (d, self.geoms[p][1])
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, z)[len("zone_"):]
            out[name] = (round(best[0] * 1000.0, 3), best[1])
        return out

    # ---- cameras --------------------------------------------------------------------------------------------------
    def camera(self, name):
        try:
            return self.built.cameras[name]
        except KeyError:
            raise twin_model.SceneError(f"There's no camera called {name!r}.") from None

    def render(self, name, segmentation=True):
        """A Frame from camera `name`, as the scene is now."""
        return frame_of(self.cameras, self.data, self.camera(name), self.seen, self.t if self.t is not None else 0.0,
                        self.data.qpos[self.qadr], segmentation)

    def add_camera(self, spec):
        if any(c.name == spec.name for c in self.scene.cameras):
            raise twin_model.SceneError(f"There's already a camera called {spec.name!r}.")
        self.scene.cameras.append(spec.check())
        try:
            self._build()
        except Exception:
            self.scene.cameras.pop()
            self._build()
            raise

    def update_camera(self, name, **changes):
        """Change a camera's pose, mount or intrinsics (rebuilds the model)."""
        old = self.camera(name)
        new = dataclasses.replace(old, **changes)
        if "width" in changes or "height" in changes:
            new.cx = changes.get("cx", (new.width - 1) / 2.0)
            new.cy = changes.get("cy", (new.height - 1) / 2.0)
        new.check()
        self.scene.cameras = [new if c.name == name else c for c in self.scene.cameras]
        try:
            self._build()
        except Exception:
            self.scene.cameras = [old if c.name == name else c for c in self.scene.cameras]
            self._build()
            raise

    def remove_camera(self, name):
        self.camera(name)
        self.scene.cameras = [c for c in self.scene.cameras if c.name != name]
        self._build()
