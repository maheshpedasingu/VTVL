"""Independent reference for the C++ quaternion code.

Deliberately computed a DIFFERENT way from src/core/quaternion.hpp:
  * rotation matrices come from Rodrigues' rotation formula (axis and angle),
    not from the quaternion-to-matrix polynomial;
  * composition is checked as a matrix product, not a quaternion product.
Only the convention itself is shared: a unit quaternion [w, x, y, z] represents a
rotation by angle = 2*atan2(|(x,y,z)|, w) about axis (x,y,z)/|(x,y,z)|, active,
right-hand rule, mapping body coordinates to local coordinates (q_LB).
"""

from __future__ import annotations

import numpy as np


def axis_angle(q: np.ndarray) -> tuple[np.ndarray, float]:
    """Axis (unit vector) and angle [rad] of unit quaternion q = [w, x, y, z]."""
    q = np.asarray(q, dtype=float)
    q = q / np.linalg.norm(q)
    v = q[1:]
    s = np.linalg.norm(v)
    if s < 1e-300:
        return np.array([1.0, 0.0, 0.0]), 0.0
    return v / s, 2.0 * np.arctan2(s, q[0])


def skew(a: np.ndarray) -> np.ndarray:
    """Matrix K with K @ b == cross(a, b)."""
    return np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])


def rotation_matrix(q: np.ndarray) -> np.ndarray:
    """Rodrigues' formula: R = I + sin(t) K + (1 - cos(t)) K^2, K = skew(axis)."""
    axis, angle = axis_angle(q)
    k = skew(axis)
    return np.eye(3) + np.sin(angle) * k + (1.0 - np.cos(angle)) * (k @ k)


def rotation_vector(q: np.ndarray) -> np.ndarray:
    """Axis * angle with angle wrapped into [0, pi] (q and -q are the same rotation)."""
    axis, angle = axis_angle(q)
    if angle > np.pi:
        angle = 2.0 * np.pi - angle
        axis = -axis
    return axis * angle


def tilt_from_vertical(q: np.ndarray) -> float:
    """Angle between the body x axis (in L) and local up z_L."""
    x_body_in_l = rotation_matrix(q)[:, 0]
    return float(np.arccos(np.clip(x_body_in_l[2], -1.0, 1.0)))


def rotation_angle_between_matrices(ra: np.ndarray, rb: np.ndarray) -> float:
    """Angle of the relative rotation ra^T rb, from its trace."""
    c = (np.trace(ra.T @ rb) - 1.0) / 2.0
    return float(np.arccos(np.clip(c, -1.0, 1.0)))
