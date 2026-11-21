"""Read a VTVL run directory (telemetry.csv + run.json)."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np


def load_run(run_dir: str | Path) -> tuple[dict, np.ndarray]:
    """Returns (metadata, telemetry) where telemetry is a NumPy structured array
    whose fields are the CSV column names (t_s, z_m, vz_m_s, mass_kg, ...)."""
    run_dir = Path(run_dir)
    meta = json.loads((run_dir / "run.json").read_text())
    data = np.genfromtxt(run_dir / "telemetry.csv", delimiter=",", names=True, dtype=float)
    return meta, np.atleast_1d(data)
