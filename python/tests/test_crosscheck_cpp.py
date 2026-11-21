"""Cross-language validation: C++ core math vs the independent Python reference.

Runs the `vtvl_core_crosscheck` program built by CMake. Set the environment
variable VTVL_CROSSCHECK_EXE to its path, or build into one of the default
locations below. Skipped (not passed) if the program is not found.
"""

import csv
import io
import subprocess

import numpy as np
import pytest

from vtvl import quaternion_ref as qr

from conftest import find_exe


@pytest.fixture(scope="module")
def rows():
    exe = find_exe("vtvl_core_crosscheck", "VTVL_CROSSCHECK_EXE")
    if exe is None:
        pytest.skip("vtvl_core_crosscheck not built; set VTVL_CROSSCHECK_EXE")
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
    return list(csv.DictReader(io.StringIO(out)))


def _vec(row, *keys):
    return np.array([float(row[k]) for k in keys])


def test_rotation_of_vector(rows):
    for r in rows:
        a = _vec(r, "aw", "ax", "ay", "az")
        v = _vec(r, "vx", "vy", "vz")
        cpp = _vec(r, "Rav_x", "Rav_y", "Rav_z")
        assert np.allclose(cpp, qr.rotation_matrix(a) @ v, atol=1e-12 * max(1.0, np.linalg.norm(v))), r["case"]


def test_composition_matches_matrix_product(rows):
    for r in rows:
        a = _vec(r, "aw", "ax", "ay", "az")
        b = _vec(r, "bw", "bx", "by", "bz")
        ab = _vec(r, "ab_w", "ab_x", "ab_y", "ab_z")
        expected = qr.rotation_matrix(a) @ qr.rotation_matrix(b)
        assert np.allclose(qr.rotation_matrix(ab), expected, atol=1e-13), r["case"]


def test_rotation_vector(rows):
    for r in rows:
        a = _vec(r, "aw", "ax", "ay", "az")
        cpp = _vec(r, "phi_x", "phi_y", "phi_z")
        ref = qr.rotation_vector(a)
        if np.linalg.norm(ref) > np.pi - 1e-5:
            # Near a half turn, phi and -phi describe almost the same rotation.
            assert np.allclose(np.abs(cpp), np.abs(ref), atol=1e-9), r["case"]
        else:
            assert np.allclose(cpp, ref, atol=1e-12), r["case"]


def test_tilt(rows):
    for r in rows:
        a = _vec(r, "aw", "ax", "ay", "az")
        # arccos in the reference is less accurate near 0 than the C++ atan2 form.
        assert abs(float(r["tilt"]) - qr.tilt_from_vertical(a)) < 1e-7, r["case"]
