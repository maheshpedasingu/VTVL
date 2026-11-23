// replay_math.js - the only calculations the viewer makes (Phase 10b, requirement VIS-01):
// interpolation between two logged samples, and the map from the local frame L
// (x East, y North, z Up) to Three.js axes (y up). No Three.js here: pure functions on
// arrays, checked against the Python reference python/vtvl/replay.py by
// python/tests/test_viewer.py (through Node, when it is installed).
//
// Quaternions are arrays [w, x, y, z] (Hamilton, scalar first), as in the simulator.

// Integer codes take the earlier sample's value; quaternions are slerped.
const DISCRETE = new Set(["phase", "engine_mode", "legs_in_contact"]);
const QUATERNIONS = ["q", "est_q"];

// The sample index i and blend u for time t: t_s[i] <= t < t_s[i+1], u in [0, 1].
// Clamped to the first and last samples (u = 0 before the run, u = 1 after it).
export function locate(ts, t) {
  const n = ts.length;
  if (t <= ts[0]) return { i: 0, u: 0 };
  if (t >= ts[n - 1]) return { i: n - 2, u: 1 };
  let lo = 0;
  let hi = n - 1;  // invariant: ts[lo] <= t < ts[hi]
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (ts[mid] <= t) lo = mid;
    else hi = mid;
  }
  return { i: lo, u: (t - ts[lo]) / (ts[lo + 1] - ts[lo]) };
}

// Spherical linear interpolation of unit quaternions, along the shorter arc.
export function slerp(q0, q1, u) {
  let d = q0[0] * q1[0] + q0[1] * q1[1] + q0[2] * q1[2] + q0[3] * q1[3];
  let b = q1;
  if (d < 0) {  // q and -q are the same attitude
    b = [-q1[0], -q1[1], -q1[2], -q1[3]];
    d = -d;
  }
  if (d > 0.9995) {  // nearly equal: linear, then normalise
    const q = [0, 1, 2, 3].map((k) => q0[k] + u * (b[k] - q0[k]));
    const m = Math.hypot(q[0], q[1], q[2], q[3]);
    return q.map((x) => x / m);
  }
  const th = Math.acos(d);
  const s = Math.sin(th);
  const a0 = Math.sin((1 - u) * th) / s;
  const a1 = Math.sin(u * th) / s;
  return [0, 1, 2, 3].map((k) => a0 * q0[k] + a1 * b[k]);
}

// The state at time t (VIS-01): every scalar linear between the two samples around t,
// attitudes slerped, integer codes from the earlier sample. A null (missing estimate)
// in either sample gives NaN.
export function sampleAt(series, t) {
  const { i, u } = locate(series.t_s, t);
  const j = i + 1;
  const out = {};
  for (const [k, v] of Object.entries(series)) {
    if (DISCRETE.has(k)) {
      out[k] = u >= 1 ? v[j] : v[i];
    } else if (!(/^q[wxyz]$/.test(k) || /^est_q[wxyz]$/.test(k))) {
      const a = v[i] ?? NaN;
      const b = v[j] ?? NaN;
      out[k] = a + u * (b - a);
    }
  }
  for (const p of QUATERNIONS) {
    const q0 = ["w", "x", "y", "z"].map((c) => series[p + c][i] ?? NaN);
    const q1 = ["w", "x", "y", "z"].map((c) => series[p + c][j] ?? NaN);
    const q = q0.concat(q1).some(Number.isNaN) ? [NaN, NaN, NaN, NaN] : slerp(q0, q1, u);
    ["w", "x", "y", "z"].forEach((c, k) => { out[p + c] = q[k]; });
  }
  return out;
}

// L (East, North, Up) to Three.js (x, y up, z toward the viewer): a proper rotation.
export function toThreeVector(v) {
  return [v[0], v[2], -v[1]];
}

// An attitude q_LB as the Three.js quaternion of the same attitude, [w, x, y, z].
// Body-frame points must then be placed in the mapped body axes too: bodyToThree.
export function toThreeQuaternion(q) {
  return [q[0], q[1], q[3], -q[2]];
}

export const bodyToThree = toThreeVector;

// Rotate v by the unit quaternion q: q v q*.
export function rotate(q, v) {
  const [w, x, y, z] = q;
  // t = 2 (u x v); v' = v + w t + u x t
  const tx = 2 * (y * v[2] - z * v[1]);
  const ty = 2 * (z * v[0] - x * v[2]);
  const tz = 2 * (x * v[1] - y * v[0]);
  return [v[0] + w * tx + (y * tz - z * ty), v[1] + w * ty + (z * tx - x * tz), v[2] + w * tz + (x * ty - y * tx)];
}

// Nozzle axis in body axes for gimbal angles (as world::nozzle_axis_B):
// d_B = (cos(yaw) cos(pitch), sin(yaw) cos(pitch), -sin(pitch)).
export function nozzleAxisB(pitch, yaw) {
  return [Math.cos(yaw) * Math.cos(pitch), Math.sin(yaw) * Math.cos(pitch), -Math.sin(pitch)];
}

// Position in L of a point at structural station s and body offsets (y, z), for a
// state with CoM r_L, attitude q_LB and CoM station x_cm.
export function stationToL(s, y, z, r, q, xcm) {
  const d = rotate(q, [s - xcm, y, z]);
  return [r[0] + d[0], r[1] + d[1], r[2] + d[2]];
}

// Where to draw foot k (0-based) in L: the foot point of the rigid vehicle, raised by
// the leg's logged compression (the leg strokes vertically, model M-15).
export function footL(geometry, state, k) {
  const legs = geometry.legs;
  const th = (legs.azimuth_deg[k] * Math.PI) / 180;
  const r = [state.x_m, state.y_m, state.z_m];
  const q = [state.qw, state.qx, state.qy, state.qz];
  const p = stationToL(legs.foot_x_m, legs.footprint_radius_m * Math.cos(th), legs.footprint_radius_m * Math.sin(th),
                       r, q, state.x_cm_m);
  const c = state[`leg${k + 1}_compression_m`] ?? 0;
  return [p[0], p[1], p[2] + c];
}
