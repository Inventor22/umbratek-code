"""Calibrated real-arm physics profiles for the UTRA 6-1000 simulator (tools/utra_sim.py) and MuJoCo twin
(brain/twin/). Pure Python standard library only so both the spine/simulator and the MuJoCo twin share one source
of truth.

Profiles:
  - "default": backward-compatible kinematic twin profile (gravcomp=1, capsule-derived inertia, armature=10,
    damping=0, frictionloss=0, no cogging; utra_sim reports REST_TAU + TAU_PER_ACC * accel).
  - "s8c-real-arm-v1": calibrated against live Session 8c (0.18 deg cogging-pair torque-ID sweep, 12 static holds +
    48 velocity legs / 17,543 samples) and verified against Session 9b (60 s Option B2 all-6-axis hands-on freedrive),
    matching utra6-1000-calibrated-v1-b2.json (SHA-256 6ae275ef2f0ea1a68ccab0faec28a31dfbee77ea4940f6d666c07f5a333fa2f2).
    Incorporates Model::evidence() link masses & CoMs (uniform MJCF mass scale 1.153596 + exact per-axis gravity
    scale alpha), real Coulomb & viscous friction, Option B2 reflected rotor armature, and 10x-per-motor-rev
    (N=1000/rev, 0.3600 deg period) PMSM cogging ripple on the 100:1 axes (J3..J6).
  - "s8c-real-arm-v1-no-cogging": identical to "s8c-real-arm-v1" with the 10x cogging ripple disabled.
"""
from __future__ import annotations

import dataclasses
import json
import math

AXES = 6
PI = math.pi
COGGING_HARMONIC_N = 1000.0  # 10x per motor rev on 100:1 axes (J3..J6) -> 0.3600 deg joint period
S8C_B2_CALIBRATION_SHA256 = "6ae275ef2f0ea1a68ccab0faec28a31dfbee77ea4940f6d666c07f5a333fa2f2"

# Exact Model::evidence() Craig-MDH links: (a, d, alpha, offset, mass_kg, com_mdh_m).
# Total nominal moving mass = 18.371240 kg.
EVIDENCE_LINKS = (
    (0.0,    0.1175,  0.0,       0.0,      4.1512941, (-0.0000052, -0.0094161, -0.0115687)),
    (0.0,    0.0,     PI / 2.0,  PI / 2.0, 7.6876298, ( 0.1772008, -0.0000046,  0.1375011)),
    (0.463, -0.036,   PI,        0.0,      3.3014994, ( 0.2518695, -0.0000053, -0.0080663)),
    (0.4325, 0.1045, -PI,       -PI / 2.0, 1.5211471, (-0.0000113,  0.0128778, -0.0065681)),
    (0.0,    0.1045, -PI / 2.0,  0.0,      1.5211471, ( 0.0000128, -0.0128778, -0.0065844)),
    (0.0,    0.0745,  PI / 2.0,  0.0,      0.1885225, ( 0.0000119,  0.0000069, -0.0104583)),
)

# Exact URDF-frame link inertials at mass_scale=1.0: (mass_kg, com_urdf_m, diaginertia_urdf_kg_m2).
# Mapped via the exact constant rigid transform inv(T_urdf_k) @ T_mdh_k (verified to < 1e-13 Nm against MuJoCo).
URDF_EVIDENCE_INERTIALS = (
    (4.1512941, (-0.0000052, -0.0094161,  0.1059313), (0.0305754, 0.0216805, 0.0201247)),
    (7.6876298, ( 0.0000046, -0.1375011,  0.1772008), (0.2469694, 0.2288192, 0.0407465)),
    (3.3014994, (-0.0000053, -0.0440663,  0.2518695), (0.0889451, 0.0819870, 0.0134957)),
    (1.5211471, (-0.0000113, -0.1339319,  0.0128778), (0.0054292, 0.0043712, 0.0035831)),
    (1.5211471, ( 0.0000128, -0.0128778, -0.0065844), (0.0056861, 0.0036654, 0.0041017)),
    (0.1885225, ( 0.0000119,  0.0000069, -0.0104583), (0.0002602, 0.0002602, 0.0002602)),
)

# Optimal gravity-energy-weighted scalar mass scale matching s8c alpha=[1.18, 1.135842, 1.188969, 1.001429, 1.18, 1.18]
# directly in standalone MuJoCo MJCF (total arm moving mass = 21.193 kg, standalone static RMS = 1.146 Nm).
S8C_UNIFORM_MASS_SCALE = 1.153596

# Verified Option B2 reflected rotor inertia (kg*m^2 at joint side) and drive torque limits (Nm).
S8C_ARMATURE_KG_M2 = (3.5, 4.2, 1.8, 0.3, 0.25, 0.2)
DRIVE_TORQUE_LIMITS_NM = (90.0, 100.0, 75.0, 30.0, 18.0, 12.0)


def _tuple6(values, name):
    if not isinstance(values, (list, tuple)) or len(values) != AXES:
        raise ValueError(f"{name} must have {AXES} numeric entries, got {values!r}.")
    out = tuple(float(v) for v in values)
    if not all(math.isfinite(v) for v in out):
        raise ValueError(f"{name} must be finite numbers, got {values!r}.")
    return out


def _effective_mass_scale(alpha):
    """Gravity-weighted scalar link mass scale from per-axis alpha (weights J2/J3/J4 by their squared gravity spans)."""
    weights = (0.0, 94.859 ** 2, 43.113 ** 2, 3.519 ** 2, 0.143 ** 2, 0.0)
    num = sum(w * a for w, a in zip(weights, alpha))
    den = sum(weights)
    return num / den if den > 0 else 1.0


@dataclasses.dataclass(frozen=True)
class PhysicsProfile:
    """Complete rigid-body + joint-friction + cogging physics specification for the twin and simulator."""
    name: str
    source: str
    gravcomp: float
    use_explicit_inertials: bool
    mass_scale: float
    alpha: tuple
    tau_bias_nm: tuple
    c_coul_nm: tuple
    c_stat_nm: tuple
    b_visc_nm_s_rad: tuple
    stribeck_v_rad_s: tuple
    tanh_eps_rad_s: tuple
    armature_kg_m2: tuple
    cogging_enabled: bool
    cogging_harmonic_n: float
    cogging_10x_cos_nm: tuple
    cogging_10x_sin_nm: tuple
    cogging_scale: float = 1.0
    torque_limits_nm: tuple = DRIVE_TORQUE_LIMITS_NM
    level3_thresholds_nm: tuple = (12.0, 10.0, 10.0, 4.5, 5.0, 5.5)

    def with_cogging(self, enabled=True, scale=None):
        """Return a copy of this profile with 10x cogging toggled or scaled."""
        sc = self.cogging_scale if scale is None else max(0.0, min(1.0, float(scale)))
        return dataclasses.replace(self, cogging_enabled=bool(enabled), cogging_scale=sc)

    def link_inertials(self):
        """Six URDF-frame (mass_kg, com_urdf_m, diaginertia_urdf_kg_m2) tuples scaled by mass_scale."""
        s = float(self.mass_scale)
        return tuple(
            (mass * s, com, tuple(iv * s for iv in diag))
            for mass, com, diag in URDF_EVIDENCE_INERTIALS
        )

    def cogging_amplitudes_nm(self):
        """Per-axis 10x cogging peak amplitude hypot(cos, sin) in Nm."""
        return tuple(math.hypot(c, s) for c, s in zip(self.cogging_10x_cos_nm, self.cogging_10x_sin_nm))

    @classmethod
    def from_calibration_json(cls, path, name=None, cogging=True, cogging_scale=1.0, armature_kg_m2=S8C_ARMATURE_KG_M2):
        """Load a Stage 5 utra6-1000-calibrated-v1 JSON file into a PhysicsProfile."""
        with open(path, encoding="utf-8") as f:
            cal = json.load(f)
        if cal.get("schema") != 1 or cal.get("kind") != "utra6-1000-calibrated-v1":
            raise ValueError(f"Unsupported calibration file {path!r}: expected schema=1, kind='utra6-1000-calibrated-v1'.")
        alpha = _tuple6(cal["alpha"], "alpha")
        tau_bias = _tuple6(cal.get("tau_bias_nm", [0.0] * AXES), "tau_bias_nm")
        c_coul = _tuple6(cal["c_coul_nm"], "c_coul_nm")
        c_stat = _tuple6(cal.get("c_stat_nm", c_coul), "c_stat_nm")
        b_visc = _tuple6(cal["b_visc_nm_s_rad"], "b_visc_nm_s_rad")
        stribeck_v = _tuple6(cal.get("stribeck_v_rad_s", [0.05] * AXES), "stribeck_v_rad_s")
        tanh_eps = _tuple6(cal.get("tanh_eps_rad_s", [0.015] * AXES), "tanh_eps_rad_s")
        cog_cos = _tuple6(cal.get("cogging_10x_cos_nm", [0.0] * AXES), "cogging_10x_cos_nm")
        cog_sin = _tuple6(cal.get("cogging_10x_sin_nm", [0.0] * AXES), "cogging_10x_sin_nm")
        l3 = _tuple6(cal.get("level3_thresholds_nm", [12.0, 10.0, 10.0, 4.5, 5.0, 5.5]), "level3_thresholds_nm")
        return cls(
            name=name or cal.get("source_dataset", "calibrated-custom"),
            source=str(path),
            gravcomp=0.0,
            use_explicit_inertials=True,
            mass_scale=_effective_mass_scale(alpha),
            alpha=alpha,
            tau_bias_nm=tau_bias,
            c_coul_nm=c_coul,
            c_stat_nm=c_stat,
            b_visc_nm_s_rad=b_visc,
            stribeck_v_rad_s=stribeck_v,
            tanh_eps_rad_s=tanh_eps,
            armature_kg_m2=_tuple6(armature_kg_m2, "armature_kg_m2"),
            cogging_enabled=bool(cogging) and any(math.hypot(c, s) > 0.0 for c, s in zip(cog_cos, cog_sin)),
            cogging_harmonic_n=COGGING_HARMONIC_N,
            cogging_10x_cos_nm=cog_cos,
            cogging_10x_sin_nm=cog_sin,
            cogging_scale=max(0.0, min(1.0, float(cogging_scale))),
            torque_limits_nm=DRIVE_TORQUE_LIMITS_NM,
            level3_thresholds_nm=l3,
        )


DEFAULT_PROFILE = PhysicsProfile(
    name="default",
    source="legacy kinematic twin (gravcomp=1, capsule inertia, zero friction/damping, armature=10)",
    gravcomp=1.0,
    use_explicit_inertials=False,
    mass_scale=1.0,
    alpha=(1.0,) * AXES,
    tau_bias_nm=(0.0,) * AXES,
    c_coul_nm=(0.0,) * AXES,
    c_stat_nm=(0.0,) * AXES,
    b_visc_nm_s_rad=(0.0,) * AXES,
    stribeck_v_rad_s=(0.05,) * AXES,
    tanh_eps_rad_s=(0.015,) * AXES,
    armature_kg_m2=(10.0,) * AXES,
    cogging_enabled=False,
    cogging_harmonic_n=COGGING_HARMONIC_N,
    cogging_10x_cos_nm=(0.0,) * AXES,
    cogging_10x_sin_nm=(0.0,) * AXES,
    cogging_scale=0.0,
)

S8C_REAL_ARM_V1 = PhysicsProfile(
    name="s8c-real-arm-v1",
    source=f"utra6-1000-calibrated-v1-b2.json (sha256:{S8C_B2_CALIBRATION_SHA256[:12]}, Session 8c + 9b verified)",
    gravcomp=0.0,
    use_explicit_inertials=True,
    mass_scale=S8C_UNIFORM_MASS_SCALE,
    alpha=(1.18, 1.135842, 1.188969, 1.001429, 1.18, 1.18),
    tau_bias_nm=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
    c_coul_nm=(9.090049, 6.348174, 4.79216, 2.032922, 2.341599, 2.592551),
    c_stat_nm=(9.090049, 6.348174, 4.79216, 2.032922, 2.341599, 2.592551),
    b_visc_nm_s_rad=(30.766428, 31.956165, 9.094347, 5.190618, 5.499963, 4.589677),
    stribeck_v_rad_s=(0.05, 0.05, 0.05, 0.05, 0.05, 0.05),
    tanh_eps_rad_s=(0.015, 0.015, 0.015, 0.015, 0.015, 0.015),
    armature_kg_m2=S8C_ARMATURE_KG_M2,
    cogging_enabled=True,
    cogging_harmonic_n=COGGING_HARMONIC_N,
    cogging_10x_cos_nm=(0.0, 0.0, 0.656744, 1.455997, 1.35988, 1.170034),
    cogging_10x_sin_nm=(0.0, 0.0, -1.864494, -0.592682, -1.383149, 2.272289),
    cogging_scale=1.0,
)

S8C_REAL_ARM_V1_NO_COGGING = dataclasses.replace(
    S8C_REAL_ARM_V1,
    name="s8c-real-arm-v1-no-cogging",
    cogging_enabled=False,
)

PROFILES = {
    DEFAULT_PROFILE.name: DEFAULT_PROFILE,
    S8C_REAL_ARM_V1.name: S8C_REAL_ARM_V1,
    S8C_REAL_ARM_V1_NO_COGGING.name: S8C_REAL_ARM_V1_NO_COGGING,
}


def get_profile(profile="default", cogging=None):
    """Resolve a profile name (or PhysicsProfile instance), optionally overriding cogging."""
    if profile is None:
        resolved = DEFAULT_PROFILE
    elif isinstance(profile, PhysicsProfile):
        resolved = profile
    elif isinstance(profile, str) and profile in PROFILES:
        resolved = PROFILES[profile]
    else:
        known = ", ".join(sorted(PROFILES))
        raise ValueError(f"Unknown physics profile {profile!r}; expected one of: {known}.")
    if cogging is not None:
        resolved = resolved.with_cogging(bool(cogging))
    return resolved


# ---- exact pure-stdlib rigid-body gravity, Stribeck friction, and 10x cogging ----

def _v_add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _v_sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _v_scale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def _v_dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _v_cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _m_mul_v(m, v):
    return (_v_dot(m[0], v), _v_dot(m[1], v), _v_dot(m[2], v))


def _m_mul(a, b):
    return tuple(
        tuple(a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] for j in range(3))
        for i in range(3)
    )


def _rot_x(x):
    c, s = math.cos(x), math.sin(x)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def _rot_z(x):
    c, s = math.cos(x), math.sin(x)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _t_mul(a, b):
    return (_m_mul(a[0], b[0]), _v_add(a[1], _m_mul_v(a[0], b[1])))


def evidence_gravity_torque(q_rad, payload_kg=0.0, payload_com_m=(0.0, 0.0, 0.0), g_dir=(0.0, 0.0, -1.0)):
    """Exact port of Model::evidence().dynamics(q, 0, 0) (Nm), matching MuJoCo qfrc_bias to < 1e-13 Nm."""
    gn = math.sqrt(_v_dot(g_dir, g_dir))
    if math.isfinite(gn) and gn > 0.5:
        gravity = (g_dir[0] / gn * 9.81, g_dir[1] / gn * 9.81, g_dir[2] / gn * 9.81)
    else:
        gravity = (0.0, 0.0, -9.81)
    payload = max(0.0, min(5.0, float(payload_kg)))

    t = (((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), (0.0, 0.0, 0.0))
    origins, directions, links_t = [], [], []
    for i in range(AXES):
        a, d, alpha, offset, _, _ = EVIDENCE_LINKS[i]
        j = _t_mul(t, (_rot_x(alpha), (a, 0.0, 0.0)))
        origins.append(j[1])
        directions.append(_m_mul_v(j[0], (0.0, 0.0, 1.0)))
        t = _t_mul(j, (_rot_z(float(q_rad[i]) + offset), (0.0, 0.0, d)))
        links_t.append(t)

    forces, moments = [], []
    neg_g = _v_scale(gravity, -1.0)
    for i in range(AXES):
        _, _, _, _, mass, com_local = EVIDENCE_LINKS[i]
        com_w = _m_mul_v(links_t[i][0], com_local)
        fi = _v_scale(neg_g, mass)
        forces.append(fi)
        moments.append(_v_cross(com_w, fi))

    if payload != 0.0:
        r_pay = _m_mul_v(links_t[5][0], tuple(float(x) for x in payload_com_m))
        fp = _v_scale(neg_g, payload)
        forces[5] = _v_add(forces[5], fp)
        moments[5] = _v_add(moments[5], _v_cross(r_pay, fp))

    tau = [0.0] * AXES
    for i in range(AXES - 1, -1, -1):
        lever = _v_sub(links_t[i][1], origins[i])
        tau[i] = _v_dot(directions[i], _v_add(moments[i], _v_cross(lever, forces[i])))
        if i > 0:
            link_delta = _v_sub(links_t[i][1], links_t[i - 1][1])
            moments[i - 1] = _v_add(_v_add(moments[i - 1], moments[i]), _v_cross(link_delta, forces[i]))
            forces[i - 1] = _v_add(forces[i - 1], forces[i])
    return tau


def gravity_torque(q_rad, profile=S8C_REAL_ARM_V1, payload_kg=0.0, payload_com_m=(0.0, 0.0, 0.0), g_dir=(0.0, 0.0, -1.0)):
    """Net static gravity torque (Nm) for `profile` (0 for gravcomp=1.0 profiles)."""
    p = get_profile(profile)
    scale = max(0.0, 1.0 - float(p.gravcomp))
    if scale <= 0.0:
        return [0.0] * AXES
    g = evidence_gravity_torque(q_rad, payload_kg, payload_com_m, g_dir)
    return [scale * (p.alpha[i] * g[i] + p.tau_bias_nm[i]) for i in range(AXES)]


def friction_torque(dq_rad_s, profile=S8C_REAL_ARM_V1, smooth=True):
    """Joint friction torque (Nm): exact Stage 5 Stribeck + viscous model (smooth=True) or dry Coulomb + viscous."""
    p = get_profile(profile)
    out = [0.0] * AXES
    for i in range(AXES):
        v = float(dq_rad_s[i])
        if not math.isfinite(v):
            continue
        c_coul = max(float(p.c_coul_nm[i]), 0.0)
        b_visc = max(float(p.b_visc_nm_s_rad[i]), 0.0)
        if smooth:
            vs = max(float(p.stribeck_v_rad_s[i]), 0.005)
            eps = max(float(p.tanh_eps_rad_s[i]), 0.002)
            c_stat = max(float(p.c_stat_nm[i]), c_coul)
            ratio = v / vs
            stribeck = c_coul + (c_stat - c_coul) * math.exp(-(ratio * ratio))
            val = stribeck * math.tanh(v / eps) + b_visc * v
        else:
            sgn = 1.0 if v > 0.0 else (-1.0 if v < 0.0 else 0.0)
            val = c_coul * sgn + b_visc * v
        out[i] = val if math.isfinite(val) else 0.0
    return out


def cogging_torque(q_rad, profile=S8C_REAL_ARM_V1, include_cogging=None, scale=None):
    """10x-per-motor-rev (N=1000/rev, 0.3600 deg period) PMSM cogging torque (Nm) on J3..J6."""
    p = get_profile(profile)
    enabled = p.cogging_enabled if include_cogging is None else bool(include_cogging)
    if not enabled:
        return [0.0] * AXES
    sc = p.cogging_scale if scale is None else max(0.0, min(1.0, float(scale)))
    if sc <= 0.0:
        return [0.0] * AXES
    n_harm = float(p.cogging_harmonic_n)
    out = [0.0] * AXES
    for i in range(AXES):
        q = float(q_rad[i])
        if not math.isfinite(q):
            continue
        ang = n_harm * q
        val = sc * (p.cogging_10x_cos_nm[i] * math.cos(ang) + p.cogging_10x_sin_nm[i] * math.sin(ang))
        out[i] = val if math.isfinite(val) else 0.0
    return out


def inertial_torque(ddq_rad_s2, profile=S8C_REAL_ARM_V1):
    """Reflected rotor inertial torque armature * ddq (Nm)."""
    p = get_profile(profile)
    out = [0.0] * AXES
    for i in range(AXES):
        a = float(ddq_rad_s2[i])
        out[i] = p.armature_kg_m2[i] * a if math.isfinite(a) else 0.0
    return out


def predict_torque(q_rad, dq_rad_s=None, ddq_rad_s2=None, profile=S8C_REAL_ARM_V1, include_cogging=None,
                   smooth_friction=True, payload_kg=0.0, payload_com_m=(0.0, 0.0, 0.0), g_dir=(0.0, 0.0, -1.0)):
    """Total required motor torque (Nm): gravity + friction + optional 10x cogging + reflected inertia."""
    p = get_profile(profile)
    tau = gravity_torque(q_rad, p, payload_kg, payload_com_m, g_dir)
    if dq_rad_s is not None:
        tf = friction_torque(dq_rad_s, p, smooth=smooth_friction)
        tau = [a + b for a, b in zip(tau, tf)]
    tc = cogging_torque(q_rad, p, include_cogging=include_cogging)
    tau = [a + b for a, b in zip(tau, tc)]
    if ddq_rad_s2 is not None:
        ti = inertial_torque(ddq_rad_s2, p)
        tau = [a + b for a, b in zip(tau, ti)]
    return tau
