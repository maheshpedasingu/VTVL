"""Replay files for the viewer (Phase 10a, decision P10-02).

`vtvl_sim --out DIR` writes DIR/replay.json beside the CSV files: schema "vtvl-replay",
version 1 (docs/MATHEMATICAL_MODEL.md section 24). This module loads and checks it, and
holds the reference versions of the two calculations the viewer makes (Phase 10b):

- `sample(replay, t)`: the state at time t, interpolated between the two logged samples
  around it, linearly for position and spherically (slerp) for attitude (VIS-01: the
  viewer never computes motion, it only interpolates).
- `to_three(...)`: the map from the local frame L (x East, y North, z Up) to Three.js
  axes (y up): three = (x_E, z_U, -y_N), a proper rotation, so quaternions map by the
  same rotation: (w, x, y, z)_L -> (w, x, z, -y)_three.

The viewer's JavaScript implements the same formulas; the Python versions are tested here.
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

SCHEMA = "vtvl-replay"
VERSION = 1
REQUIRED = ["t_s", "phase", "x_m", "y_m", "z_m", "vx_m_s", "vy_m_s", "vz_m_s", "qw", "qx", "qy", "qz",
            "tilt_deg", "x_cm_m", "throttle_actual", "engine_mode", "thrust_n", "gimbal_pitch_actual_rad",
            "gimbal_yaw_actual_rad", "usable_propellant_kg", "wind_x_m_s", "wind_y_m_s", "wind_z_m_s",
            "legs_in_contact", "est_x_m", "est_y_m", "est_z_m", "est_qw", "est_qx", "est_qy", "est_qz"]


class ReplayError(ValueError):
    """A replay file that does not follow the schema."""


@dataclass
class Replay:
    meta: dict                 # everything but the series
    series: dict[str, np.ndarray]  # one float array per quantity (NaN where the file has null)

    @property
    def t(self) -> np.ndarray:
        return self.series["t_s"]


def check(doc: dict) -> None:
    """Raise ReplayError unless `doc` follows schema vtvl-replay version 1."""
    if doc.get("schema") != SCHEMA:
        raise ReplayError(f"not a replay file (schema {doc.get('schema')!r})")
    if doc.get("version") != VERSION:
        raise ReplayError(f"unsupported replay version {doc.get('version')!r} (this reader: {VERSION})")
    series = doc.get("series")
    if not isinstance(series, dict):
        raise ReplayError("no series")
    legs = doc.get("geometry", {}).get("legs", {}).get("count", 0)
    names = REQUIRED + [f"leg{k + 1}_compression_m" for k in range(legs)]
    missing = [n for n in names if n not in series]
    if missing:
        raise ReplayError(f"missing series: {', '.join(missing)}")
    n = doc.get("samples")
    bad = [k for k, v in series.items() if len(v) != n]
    if bad:
        raise ReplayError(f"series with {n} samples expected: {', '.join(bad)}")
    t = series["t_s"]
    if any(b <= a for a, b in zip(t, t[1:])):
        raise ReplayError("t_s is not strictly increasing")


def load(path: str | Path) -> Replay:
    """Load DIR/replay.json (or the file itself) and check it."""
    p = Path(path)
    if p.is_dir():
        p = p / "replay.json"
    doc = json.loads(p.read_text())
    check(doc)
    series = {k: np.array([np.nan if v is None else v for v in vals], dtype=float)
              for k, vals in doc.pop("series").items()}
    return Replay(doc, series)


def slerp(q0: np.ndarray, q1: np.ndarray, u: float) -> np.ndarray:
    """Spherical linear interpolation of unit quaternions (w, x, y, z), shortest path."""
    q0 = np.asarray(q0, float)
    q1 = np.asarray(q1, float)
    d = float(np.dot(q0, q1))
    if d < 0.0:  # q and -q are the same rotation: take the shorter arc
        q1, d = -q1, -d
    if d > 0.9995:  # nearly equal: linear, then normalise
        q = q0 + u * (q1 - q0)
        return q / np.linalg.norm(q)
    th = np.arccos(d)
    return (np.sin((1.0 - u) * th) * q0 + np.sin(u * th) * q1) / np.sin(th)


def sample(r: Replay, t: float) -> dict[str, float | np.ndarray]:
    """The state at time t: clamped to the first and last samples, otherwise interpolated
    between the two samples around t. Integer-valued series (phase, engine mode, legs in
    contact) take the earlier sample's value."""
    ts = r.t
    if t <= ts[0]:
        i, u = 0, 0.0
    elif t >= ts[-1]:
        i, u = len(ts) - 2, 1.0
    else:
        i = int(np.searchsorted(ts, t, side="right")) - 1
        u = (t - ts[i]) / (ts[i + 1] - ts[i])
    j = i + 1
    out: dict[str, float | np.ndarray] = {}
    for k, v in r.series.items():
        if k in ("phase", "engine_mode", "legs_in_contact"):
            out[k] = v[j] if u >= 1.0 else v[i]
        elif not k.startswith(("q", "est_q")):
            out[k] = v[i] + u * (v[j] - v[i])
    for prefix in ("q", "est_q"):
        q0 = np.array([r.series[prefix + c][i] for c in "wxyz"])
        q1 = np.array([r.series[prefix + c][j] for c in "wxyz"])
        q = np.full(4, np.nan) if np.isnan(q0).any() or np.isnan(q1).any() else slerp(q0, q1, u)
        for c, val in zip("wxyz", q):
            out[prefix + c] = float(val)
    return out


def to_three_vector(v_L) -> np.ndarray:
    """A vector in L (East, North, Up) in Three.js axes (x, y up, z toward the viewer)."""
    x, y, z = v_L
    return np.array([x, z, -y], dtype=float)


def to_three_quaternion(q_LB) -> np.ndarray:
    """q_LB (w, x, y, z) as the Three.js quaternion of the same attitude, (w, x, y, z)."""
    w, x, y, z = q_LB
    return np.array([w, x, z, -y], dtype=float)


def rotate(q, v) -> np.ndarray:
    """Rotate v by unit quaternion q = (w, x, y, z) (Hamilton): q v q*."""
    w, x, y, z = q
    u = np.array([x, y, z], dtype=float)
    v = np.asarray(v, dtype=float)
    return v + 2.0 * np.cross(u, np.cross(u, v) + w * v)


def nozzle_axis_B(pitch: float, yaw: float) -> np.ndarray:
    """The nozzle (thrust) axis in body axes, as world::nozzle_axis_B."""
    return np.array([np.cos(yaw) * np.cos(pitch), np.sin(yaw) * np.cos(pitch), -np.sin(pitch)])


def foot_L(geometry: dict, state: dict, k: int) -> np.ndarray:
    """Where the viewer draws foot k (0-based) in L: the rigid vehicle's foot point
    (station foot_x, radius R, azimuth theta_k from body y toward body z), raised by the
    leg's logged compression (the leg strokes vertically, model M-15)."""
    legs = geometry["legs"]
    th = np.radians(legs["azimuth_deg"][k])
    q = [state["qw"], state["qx"], state["qy"], state["qz"]]
    p_B = [legs["foot_x_m"] - state["x_cm_m"], legs["footprint_radius_m"] * np.cos(th),
           legs["footprint_radius_m"] * np.sin(th)]
    p = np.array([state["x_m"], state["y_m"], state["z_m"]]) + rotate(q, p_B)
    p[2] += state.get(f"leg{k + 1}_compression_m", 0.0)
    return p
