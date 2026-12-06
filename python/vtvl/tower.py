"""DC-1 increment 1: the catch tower, its two arms and capture contact: the placeholder files, the command
line of vtvl_tower, and an INDEPENDENT Python reference of the model (docs/specs/DC1_TOWER_CAPTURE.md,
DC1-12), written from the equations in src/tower/tower.hpp, not from the C++.

Hypothetical tower and vehicles (E3); every value is an UNRESOLVED placeholder (config/tower/*.toml).
"""
from __future__ import annotations

import json
import math
import subprocess
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
TOWER_FILE = ROOT / "config" / "tower" / "tower.toml"
BOOSTER_FILE = ROOT / "config" / "tower" / "capture_booster.toml"
SPACECRAFT_FILE = ROOT / "config" / "tower" / "capture_spacecraft.toml"
DEG = math.pi / 180


@dataclass
class Arm:
    pivot_x: float
    pivot_y: float
    length: float
    radius: float
    angle_min_deg: float
    angle_max_deg: float
    rate_deg_s: float
    tau_s: float
    mass: float
    spring: float
    damper: float
    stroke: float
    bump_factor: float
    rated_load: float


@dataclass
class Tower:
    carriage_height: float
    catch_x: float
    gravity: float
    column: tuple
    arms: list
    stiffness: float
    damping: float
    ramp: float
    friction: float
    friction_velocity: float
    dt: float


@dataclass
class Hardpoint:
    station: float
    azimuth_deg: float
    protrusion: float
    radius: float


@dataclass
class Interface:
    name: str
    mass: float
    length: float
    diameter: float
    x_cg: float
    i_axial: float
    i_trans: float
    hardpoints: list = field(default_factory=list)
    clearance: float = 0.1


def tower_from_file(path: Path = TOWER_FILE) -> Tower:
    d = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    t, a, c = d["tower"], d["arm"], d["contact"]
    arm = Arm(a["pivot_x_m"], a["pivot_y_m"], a["length_m"], a["radius_m"], a["angle_min_deg"], a["angle_max_deg"],
              a["rate_deg_s"], a["tau_s"], a["mass_kg"], a["spring_n_m"], a["damper_n_s_m"], a["stroke_m"], a["bump_factor"],
              a["rated_load_n"])
    return Tower(t["carriage_height_m"], t["catch_x_m"], t["gravity_m_s2"], tuple(t["column_box_m"]),
                 [Arm(**arm.__dict__), Arm(**arm.__dict__)], c["stiffness_n_m"], c["damping_n_s_m"], c["ramp_m"], c["friction"],
                 c["friction_velocity_m_s"], d["numerics"]["dt_s"])


def interface_from_file(path: Path) -> Interface:
    d = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    v = d["vehicle"]
    hps = [Hardpoint(h["station_m"], h["azimuth_deg"], h["protrusion_m"], h["radius_m"]) for h in d["hardpoint"]]
    if len(hps) != 2:
        raise ValueError(f"{path}: two hardpoints expected")
    return Interface(v["name"], v["mass_kg"], v["length_m"], v["diameter_m"], v["x_cg_m"], v["i_axial_kg_m2"],
                     v["i_trans_kg_m2"], hps, d["approach"]["clearance_m"])


def cli_args(tw: Tower, v: Interface) -> list[str]:
    """--set pairs passing every value to vtvl_tower."""
    out = []
    put = lambda k, x: out.extend(["--set", k, repr(float(x))])  # noqa: E731
    put("tower.carriage_height", tw.carriage_height)
    put("tower.catch_x", tw.catch_x)
    put("tower.gravity", tw.gravity)
    for i, x in enumerate(tw.column):
        put(f"column.{i}", x)
    for k, name in (("stiffness", "stiffness"), ("damping", "damping"), ("ramp", "ramp"), ("friction", "friction"),
                    ("friction_velocity", "friction_velocity")):
        put(f"contact.{k}", getattr(tw, name))
    for i, a in enumerate(tw.arms):
        for k in ("pivot_x", "pivot_y", "length", "radius", "angle_min_deg", "angle_max_deg", "rate_deg_s", "tau_s", "mass",
                  "spring", "damper", "stroke", "bump_factor", "rated_load"):
            put(f"arm{i}.{k}", getattr(a, k))
    for k in ("mass", "length", "diameter", "x_cg", "i_axial", "i_trans"):
        put(f"vehicle.{k}", getattr(v, k))
    for j, h in enumerate(v.hardpoints):
        put(f"hp{j}.station", h.station)
        put(f"hp{j}.azimuth_deg", h.azimuth_deg)
        put(f"hp{j}.protrusion", h.protrusion)
        put(f"hp{j}.radius", h.radius)
    return out


def run_cpp(exe: Path, tw: Tower, v: Interface, state, cmd, duration: float, dt: float | None = None, thrust=(0, 0, 0),
            csv: Path | None = None) -> dict:
    args = [str(exe), "run", *cli_args(tw, v), "--state", *[repr(float(x)) for x in state], "--cmd", *[repr(float(x)) for x in cmd],
            "--thrust", *[repr(float(x)) for x in thrust], "--dt", repr(dt or tw.dt), "--duration", repr(float(duration))]
    if csv:
        args += ["--csv", str(csv)]
    r = subprocess.run(args, capture_output=True, text=True)
    return json.loads(r.stdout)


# --- the independent reference ----------------------------------------------------------------------

UPRIGHT = np.array([math.cos(-math.pi / 4), 0.0, math.sin(-math.pi / 4), 0.0])   # body +x along T +z


def q_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw])


def rot(q, v):
    return q_mul(q_mul(q, np.r_[0.0, v]), q * [1, -1, -1, -1])[1:]


def seg_closest(p0, p1, q0, q1):
    """Parameters (s, t) of the closest points of segments p0-p1 and q0-q1 (Ericson, Real-Time Collision Detection 5.1.9)."""
    d1, d2, r = p1 - p0, q1 - q0, p0 - q0
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    if a <= 1e-24 and e <= 1e-24:
        return 0.0, 0.0
    if a <= 1e-24:
        return 0.0, min(max(f / e, 0.0), 1.0)
    c = d1 @ r
    if e <= 1e-24:
        return min(max(-c / a, 0.0), 1.0), 0.0
    b = d1 @ d2
    den = a * e - b * b
    s = min(max((b * f - c * e) / den, 0.0), 1.0) if den > 1e-24 else 0.0
    t = (b * s + f) / e
    if t < 0:
        return min(max(-c / a, 0.0), 1.0), 0.0
    if t > 1:
        return min(max((b - c) / a, 0.0), 1.0), 1.0
    return s, t


def sgn(i):
    return 1.0 if i == 0 else -1.0


def arm_seg(tw: Tower, i, th, z):
    a = tw.arms[i]
    p = np.array([a.pivot_x, sgn(i) * a.pivot_y, tw.carriage_height + z])
    return p, p + a.length * np.array([math.cos(th), -sgn(i) * math.sin(th), 0.0])


def hp_point(v: Interface, j, f):
    h = v.hardpoints[j]
    er = np.array([0.0, math.cos(h.azimuth_deg * DEG), math.sin(h.azimuth_deg * DEG)])
    return np.array([h.station - v.x_cg, 0.0, 0.0]) + (v.diameter / 2 + f * h.protrusion) * er


def gap_angle(tw: Tower, i, v: Interface, clearance=None):
    a = tw.arms[i]
    yc = v.diameter / 2 + (v.clearance if clearance is None else clearance) + a.radius
    return math.atan2(a.pivot_y - yc, tw.catch_x - a.pivot_x)


def swing_rate(tw: Tower, cmd, s, i):
    a = tw.arms[i]
    th = s[13 if i == 0 else 16]
    rate = min(max((cmd[i] - th) / a.tau_s, -a.rate_deg_s * DEG), a.rate_deg_s * DEG)
    if (th <= a.angle_min_deg * DEG and rate < 0) or (th >= a.angle_max_deg * DEG and rate > 0):
        rate = 0.0
    return rate


def contact_forces(tw: Tower, v: Interface, s, rates):
    """(force_T on the vehicle, moment_B, vertical load on each arm, load-cell magnitudes, damping power, friction power,
    strike, list of (depth) of active pairs)."""
    r, vel, q, w = s[0:3], s[3:6], s[6:10], s[10:13]
    wT = rot(q, w)
    R = v.diameter / 2
    F, M = np.zeros(3), np.zeros(3)
    armz, cell = [0.0, 0.0], [0.0, 0.0]
    pd = pf = 0.0
    strike = False
    depths = []
    qc = q * [1, -1, -1, -1]

    def law(depth, n, pt, vrel, arm):
        nonlocal F, M, pd, pf
        vn = vrel @ n
        damp = tw.damping * min(1.0, depth / tw.ramp)
        N = max(0.0, tw.stiffness * depth + damp * (-vn))
        u = vrel - vn * n
        k = tw.friction * N / math.sqrt(u @ u + tw.friction_velocity ** 2)
        f = N * n - k * u
        F = F + f
        M = M + rot(qc, np.cross(pt - r, f))
        if N > 0:
            pd += damp * vn * vn
        pf += k * (u @ u)
        depths.append(depth)
        if arm is not None:
            cell[arm] += float(np.linalg.norm(f))
            armz[arm] -= f[2]

    b0, b1 = r + rot(q, [-v.x_cg, 0, 0]), r + rot(q, [v.length - v.x_cg, 0, 0])
    for i in range(2):
        a = tw.arms[i]
        th, z, zd = (s[13], s[14], s[15]) if i == 0 else (s[16], s[17], s[18])
        a0, a1 = arm_seg(tw, i, th, z)
        om = -sgn(i) * rates[i]

        def va(pt):
            rp = pt - a0
            return np.array([-om * rp[1], om * rp[0], zd])
        others = [(r + rot(q, hp_point(v, j, 0.0)), r + rot(q, hp_point(v, j, 1.0)), v.hardpoints[j].radius, False) for j in range(2)]
        others.append((b0, b1, R, True))
        for h0, h1, rad, is_body in others:
            sa, sh = seg_closest(a0, a1, h0, h1)
            ca, ch = a0 + sa * (a1 - a0), h0 + sh * (h1 - h0)
            d = ch - ca
            dist = float(np.linalg.norm(d))
            depth = a.radius + rad - dist
            if depth > 0 and dist > 1e-12:
                n = d / dist
                pt = ca + a.radius * n
                law(depth, n, pt, vel + np.cross(wT, pt - r) - va(pt), i)
                strike |= is_body
    best, bn, bp = 0.0, None, None
    c = tw.column
    for k in range(21):
        x = b0 + k / 20 * (b1 - b0)
        cl = np.array([min(max(x[0], c[0]), c[1]), min(max(x[1], c[2]), c[3]), min(max(x[2], c[4]), c[5])])
        d = x - cl
        dist = float(np.linalg.norm(d))
        if dist > 1e-12:
            depth, n = R - dist, d / dist
        else:
            faces = [x[0] - c[0], c[1] - x[0], x[1] - c[2], c[3] - x[1], x[2] - c[4], c[5] - x[2]]
            m = int(np.argmin(faces))
            n = np.array([[-1, 0, 0], [1, 0, 0], [0, -1, 0], [0, 1, 0], [0, 0, -1], [0, 0, 1]][m], float)
            depth = R + faces[m]
        if depth > best:
            best, bn, bp = depth, n, x - R * n
    if best > 0:
        law(best, bn, bp, vel + np.cross(wT, bp - r), None)
        strike = True
    return F, M, armz, cell, pd, pf, strike, depths


def deriv(tw: Tower, v: Interface, cmd, thrust, s):
    rates = [swing_rate(tw, cmd, s, 0), swing_rate(tw, cmd, s, 1)]
    F, M, armz, _, pd, pf, _, _ = contact_forces(tw, v, s, rates)
    q, w = s[6:10], s[10:13]
    d = np.zeros(22)
    d[0:3] = s[3:6]
    d[3:6] = (F + np.asarray(thrust, float)) / v.mass + [0, 0, -tw.gravity]
    d[6:10] = 0.5 * q_mul(q, np.r_[0.0, w])
    I = np.array([v.i_axial, v.i_trans, v.i_trans])
    d[10:13] = (M - np.cross(w, I * w)) / I
    loss = 0.0
    for i in range(2):
        a = tw.arms[i]
        TH, Z, ZD = (13, 14, 15) if i == 0 else (16, 17, 18)
        d[TH] = rates[i]
        z, zd = s[Z], s[ZD]
        f = -a.spring * z - a.damper * zd + armz[i]
        if z < -a.stroke:
            f += -a.bump_factor * a.spring * (z + a.stroke)
        d[Z], d[ZD] = zd, f / a.mass
        loss += a.damper * zd * zd
    d[19], d[20], d[21] = pd, pf, loss
    return d


def step(tw, v, cmd, thrust, s, h):
    k1 = deriv(tw, v, cmd, thrust, s)
    k2 = deriv(tw, v, cmd, thrust, s + 0.5 * h * k1)
    k3 = deriv(tw, v, cmd, thrust, s + 0.5 * h * k2)
    k4 = deriv(tw, v, cmd, thrust, s + h * k3)
    o = s + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    o[6:10] /= np.linalg.norm(o[6:10])
    for i, TH in ((0, 13), (1, 16)):
        a = tw.arms[i]
        o[TH] = min(max(o[TH], a.angle_min_deg * DEG), a.angle_max_deg * DEG)
    return o


def resting_state(tw: Tower, v: Interface, drop_m: float = 0.0, angles=None):
    """The vehicle upright on the catch axis with its hardpoints drop_m above resting on the arms at the gap angle."""
    s = np.zeros(22)
    hp_axis_z = tw.carriage_height + tw.arms[0].radius + v.hardpoints[0].radius
    s[0:3] = [tw.catch_x, 0.0, hp_axis_z - (v.hardpoints[0].station - v.x_cg) + drop_m]
    s[6:10] = UPRIGHT
    th = angles if angles is not None else (gap_angle(tw, 0, v), gap_angle(tw, 1, v))
    s[13], s[16] = th
    return s


# --- DC-1 increment 2: sensing, approach guidance and arm timing (front end only; the model is C++) --------

SENSING_DEFAULT = {"rate_hz": 20.0, "pos_sigma": 0.05, "vel_sigma": 0.02, "bias_x": 0.0, "bias_y": 0.0, "bias_z": 0.0,
                   "att_sigma_deg": 0.1, "rate_sigma_deg_s": 0.05, "filter_tau": 0.5,
                   "att_bias_y_deg": 0.0,                    "seed": 20261129}   # DC1-06 placeholders (capture.hpp)

_APPROACH_KEYS = {  # config key -> CLI name
    ("engines", "max_thrust_n"): "max_thrust", ("engines", "throttle_min"): "throttle_min",
    ("engines", "throttle_max"): "throttle_max", ("engines", "thrust_tau_s"): "thrust_tau",
    ("engines", "torque_max_nm"): "torque_max", ("guidance", "guidance_hz"): "guidance_hz",
    ("guidance", "att_wn"): "att_wn", ("guidance", "att_zeta"): "att_zeta", ("guidance", "lat_wn"): "lat_wn",
    ("guidance", "lat_zeta"): "lat_zeta", ("guidance", "a_lat_max_m_s2"): "a_lat_max", ("guidance", "v_lat_max_m_s"): "v_lat_max",
    ("guidance", "h_clear_m"): "h_clear", ("guidance", "clear_corridor_m"): "clear_corridor", ("guidance", "h_tau_s"): "h_tau",
    ("guidance", "corridor_v_m_s"): "corridor_v", ("guidance", "k_v"): "k_v",
    ("guidance", "h_align_m"): "h_align", ("guidance", "v_descent_m_s"): "v_descent", ("guidance", "v_max_m_s"): "v_max",
    ("guidance", "a_brake_m_s2"): "a_brake", ("guidance", "corridor_m"): "corridor", ("guidance", "corridor_x_m"): "corridor_x", ("guidance", "tilt_max_deg"): "tilt_max_deg",
    ("guidance", "abort_height_m"): "abort_height", ("guidance", "abort_lateral_m"): "abort_lateral",
    ("guidance", "abort_lateral_x_m"): "abort_lateral_x",
    ("guidance", "abort_tilt_deg"): "abort_tilt_deg", ("guidance", "support_fraction"): "support_fraction",
    ("guidance", "support_s"): "support_s", ("guidance", "hang_damping_nm_s"): "hang_damping",
    ("guidance", "hang_torque_max_nm"): "hang_torque_max", ("guidance", "hang_filter_tau_s"): "hang_filter_tau",
}


_CRITERIA_KEYS = {"cap1_lateral_m": "cap1_lateral", "cap2_vz_m_s": "cap2_vz", "cap3_vh_m_s": "cap3_vh",
                  "cap4_tilt_deg": "cap4_tilt_deg", "cap4_rate_deg_s": "cap4_rate_deg_s", "settle_s": "settle",
                  "rest_window_s": "rest_window", "rest_speed_m_s": "rest_speed", "rest_rate_deg_s": "rest_rate_deg_s",
                  "hold_s": "hold", "swing_window_s": "swing_window", "swing_decay_max": "swing_decay_max",
                  "swing_floor_deg_s": "swing_floor_deg_s"}


@dataclass
class CaptureSetup:
    approach: dict            # CLI name -> value
    arms: dict                # open_deg, lead_s, clearance, delay0/1, enabled0/1
    criteria: dict            # CLI name -> value (DC1-09)
    gate_height: float
    gate_offset: tuple
    gate_velocity: tuple


def capture_from_file(path: Path) -> CaptureSetup:
    d = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    ap = {cli: float(d[g][k]) for (g, k), cli in _APPROACH_KEYS.items()}
    arms = {"open_deg": float(d["arms"]["open_deg"]), "lead_s": float(d["arms"]["lead_s"]),
            "clearance": float(d["approach"]["clearance_m"]), "delay0": 0.0, "delay1": 0.0, "enabled0": 1.0, "enabled1": 1.0}
    g = d["gate"]
    crit = {cli: float(d["criteria"][k]) for k, cli in _CRITERIA_KEYS.items()}
    return CaptureSetup(ap, arms, crit, float(g["height_above_seat_m"]), tuple(g["offset_m"]), tuple(g["velocity_m_s"]))


def seat_height(tw: Tower, v: Interface) -> float:
    return tw.carriage_height + tw.arms[0].radius + v.hardpoints[0].radius


def gate_state(tw: Tower, v: Interface, cs: CaptureSetup, height=None, offset=None, velocity=None, tilt_deg=0.0):
    """The vehicle at the approach gate: upright (or tilted about T y), its reference point (midpoint of the hardpoint
    roots, on the body axis) `height` above the seat and `offset` from the catch axis; arms at the open angle."""
    h = cs.gate_height if height is None else height
    off = cs.gate_offset if offset is None else offset
    vel = cs.gate_velocity if velocity is None else velocity
    s = np.zeros(22)
    q = UPRIGHT
    if tilt_deg:
        a = tilt_deg * DEG
        q = q_mul(np.array([math.cos(a / 2), 0.0, math.sin(a / 2), 0.0]), UPRIGHT)
    arm_ref = rot(q, np.array([v.hardpoints[0].station - v.x_cg, 0.0, 0.0]))
    ref = np.array([tw.catch_x + off[0], off[1], seat_height(tw, v) + h])
    s[0:3] = ref - arm_ref
    s[3:6] = vel
    s[6:10] = q
    s[13] = s[16] = cs.arms["open_deg"] * DEG
    return s


def run_capture(exe: Path, tw: Tower, v: Interface, cs: CaptureSetup, state, duration: float = 90.0, dt: float | None = None,
                approach=None, arms=None, sensing=None, criteria=None, csv: Path | None = None) -> dict:
    """vtvl_tower capture with every value passed. approach / arms / sensing / criteria: overrides of the file values."""
    ap = {**cs.approach, **(approach or {})}
    am = {**cs.arms, **(arms or {})}
    se = {**SENSING_DEFAULT, **(sensing or {})}
    cr = {**cs.criteria, **(criteria or {})}
    extra = []
    for g, d in (("approach", ap), ("arms", am), ("sensing", se), ("criteria", cr)):
        for k, x in d.items():
            extra += ["--set", f"{g}.{k}", repr(float(x))]
    args = [str(exe), "capture", *cli_args(tw, v), *extra, "--state", *[repr(float(x)) for x in state[:19]],
            "--dt", repr(dt or tw.dt), "--duration", repr(float(duration))]
    if csv:
        args += ["--csv", str(csv)]
    r = subprocess.run(args, capture_output=True, text=True)
    return json.loads(r.stdout)


# --- DC-1 increment 3: the tower sequence (DC1-10) ----------------------------------------------------------

SEQUENCE_FILE = ROOT / "config" / "tower" / "sequence.toml"
_SEQ_KEYS = {"mount_height_m": "mount_height", "lower_rate_m_s": "lower_rate", "raise_rate_m_s": "raise_rate",
             "release_s": "release", "angle_tol_deg": "angle_tol_deg", "stroke_tol_m": "stroke_tol",
             "stroke_rate_tol_m_s": "stroke_rate_tol", "reset_timeout_s": "reset_timeout", "arrival_s": "arrival"}


def sequence_from_file(path: Path = SEQUENCE_FILE) -> dict:
    d = tomllib.loads(Path(path).read_text(encoding="utf-8"))["sequence"]
    return {cli: float(d[k]) for k, cli in _SEQ_KEYS.items()}


def _vehicle_sets(flag: str, v: Interface, cs: CaptureSetup, approach=None, arms=None, sensing=None, criteria=None) -> list[str]:
    out = []
    put = lambda k, x: out.extend([flag, k, repr(float(x))])  # noqa: E731
    for k in ("mass", "length", "diameter", "x_cg", "i_axial", "i_trans"):
        put(f"vehicle.{k}", getattr(v, k))
    for j, h in enumerate(v.hardpoints):
        put(f"hp{j}.station", h.station)
        put(f"hp{j}.azimuth_deg", h.azimuth_deg)
        put(f"hp{j}.protrusion", h.protrusion)
        put(f"hp{j}.radius", h.radius)
    groups = (("approach", {**cs.approach, **(approach or {})}), ("arms", {**cs.arms, **(arms or {})}),
              ("sensing", {**SENSING_DEFAULT, **(sensing or {})}), ("criteria", {**cs.criteria, **(criteria or {})}))
    for g, d in groups:
        for k, x in d.items():
            put(f"{g}.{k}", x)
    return out


def run_sequence(exe: Path, tw: Tower, first: tuple, second: tuple, seq: dict | None = None, dt: float | None = None,
                 durations=(80.0, 80.0), first_kw=None, second_kw=None) -> dict:
    """vtvl_tower sequence: first = (Interface, CaptureSetup), second likewise; seq overrides sequence.toml."""
    (v1, c1), (v2, c2) = first, second
    q = {**sequence_from_file(), **(seq or {})}
    args = [str(exe), "sequence", *cli_args(tw, v1), *_vehicle_sets("--set", v1, c1, **(first_kw or {})),
            *_vehicle_sets("--set2", v2, c2, **(second_kw or {}))]
    for k, x in q.items():
        args += ["--seq", k, repr(float(x))]
    args += ["--state", *[repr(float(x)) for x in gate_state(tw, v1, c1)[:19]],
             "--state2", *[repr(float(x)) for x in gate_state(tw, v2, c2)[:19]],
             "--dt", repr(dt or tw.dt), "--duration", repr(float(durations[0])), "--duration2", repr(float(durations[1]))]
    r = subprocess.run(args, capture_output=True, text=True)
    return json.loads(r.stdout)


def cap_from_trace(trace_csv: Path, r: dict, cs: CaptureSetup, tw: Tower) -> list[bool]:
    """CAP-1..CAP-8 recomputed independently (from capture.hpp's definitions, not the C++): the contact values from
    the run's JSON, everything after cut-off from the 0.05 s CSV trace (windows sampled; contact and strike flags
    latched between rows by the C++, so a brief event is not lost between samples)."""
    import csv as _csv
    lim = cs.criteria
    rows = [{k: float(x) for k, x in row.items()} for row in _csv.DictReader(open(trace_csv, newline=""))]
    if r["first_contact_s"] < 0:
        return [False] * 8
    c = [r["lateral_error_at_contact_m"] <= lim["cap1_lateral"],
         abs(r["vertical_speed_at_contact_m_s"]) <= lim["cap2_vz"],
         r["lateral_speed_at_contact_m_s"] <= lim["cap3_vh"],
         r["tilt_at_contact_deg"] <= lim["cap4_tilt_deg"] and r["tilt_rate_at_contact_deg_s"] <= lim["cap4_rate_deg_s"]]
    stroke = max(max(-x["z0"], -x["z1"]) for x in rows)
    c.append(all(r["max_arm_load_n"][i] <= tw.arms[i].rated_load for i in range(2))
             and stroke < min(a.stroke for a in tw.arms))
    c.append(not any(x["strike"] for x in rows))
    tc = r["cutoff_s"]
    if tc < 0:
        return c + [False, False]
    after = [(x["t"] - tc, x) for x in rows if x["t"] >= tc]
    rate = lambda x: math.hypot(x["wy"], x["wz"]) / DEG  # noqa: E731
    rest = [x for d, x in after if lim["settle"] <= d <= lim["settle"] + lim["rest_window"]]
    lost = [d for d, x in after if d <= lim["hold"] and not (x["on0"] and x["on1"])]
    c.append(bool(rest) and max(math.hypot(x["vx"], x["vy"], x["vz"]) for x in rest) <= lim["rest_speed"]
             and max(rate(x) for x in rest) <= lim["rest_rate_deg_s"] and not [d for d in lost if d <= lim["settle"]])
    early = [rate(x) for d, x in after if d <= lim["swing_window"]]
    late = [rate(x) for d, x in after if lim["hold"] - lim["swing_window"] <= d <= lim["hold"]]
    c.append(bool(late) and not lost and (max(late) <= lim["swing_decay_max"] * max(early)
                                          or max(late) <= lim.get("swing_floor_deg_s", 0.0)))   # CAP-8-A1
    return c
