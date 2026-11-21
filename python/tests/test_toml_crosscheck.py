"""The C++ TOML-subset reader must agree with Python's standard tomllib on every
value in every shipped configuration file (decision P2-01).

`vtvl_sim <scenario> --print-config` prints each parsed entry as
    label|dotted.key|kind|value
"""

import subprocess
import tomllib

import pytest

SCENARIOS = ["hop_open_loop.toml", "free_fall_constant_g.toml"]


def _flatten(d: dict, prefix: str = "") -> dict:
    out = {}
    for k, v in d.items():
        key = f"{prefix}.{k}" if prefix else k
        if isinstance(v, dict):
            out.update(_flatten(v, key))
        else:
            out[key] = v
    return out


@pytest.mark.parametrize("name", SCENARIOS)
def test_cpp_reader_matches_tomllib(name, sim_exe, repo_root):
    scenario = repo_root / "config" / "scenarios" / name
    out = subprocess.run([str(sim_exe), str(scenario), "--print-config"], check=True, capture_output=True,
                         text=True).stdout
    cpp = {"scenario": {}, "vehicle": {}}
    for line in out.splitlines():
        label, key, kind, value = line.split("|", 3)
        if kind in ("int", "float"):
            cpp[label][key] = float(value)
        elif kind == "bool":
            cpp[label][key] = value == "true"
        elif kind == "array":
            cpp[label][key] = [float(x) for x in value.split(",")] if value else []
        else:
            cpp[label][key] = value

    sc = tomllib.loads(scenario.read_text())
    vehicle = scenario.parent / sc["vehicle_file"]
    for label, path in (("scenario", scenario), ("vehicle", vehicle)):
        py = _flatten(tomllib.loads(path.read_text()))
        assert set(py) == set(cpp[label]), (label, set(py) ^ set(cpp[label]))
        for key, v in py.items():
            got = cpp[label][key]
            if isinstance(v, bool) or isinstance(v, str):
                assert got == v, (label, key)
            elif isinstance(v, list):
                assert got == [float(x) for x in v], (label, key)
            else:
                assert got == float(v), (label, key)  # exact: same decimal text, same double
