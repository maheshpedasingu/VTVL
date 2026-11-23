"""Fault-injection campaign (Phase 8c; directive section 15; model M-18).

Flies `guided_landing.toml` (still air, realistic sensors) with one injected fault
per case, with the flight software's fault monitor on and off, over several seeds,
and records for each flight: detection, detection latency, classification,
responses, and the outcome. Usage (from python/):

    python -m vtvl.fault_campaign ../build/windows-msvc/Release/vtvl_sim.exe [seeds]

The mission timeline (nominal): ignition 1 s, liftoff 2.8 s, cutoff 10 s, apogee
18 s at 500 m, landing burn from 21 s, terminal descent from 37 s, touchdown 42.5 s.
"""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
BASE = REPO / "config/scenarios/guided_landing.toml"

# name -> [fault] table body. Directive section 15 list in comments.
CASES: dict[str, str] = {
    # sensor dropout
    "gnss dropout 10 s (landing burn)": 'type = "sensor_dropout"\nsensor = "gnss"\nstart_s = 22.0\nduration_s = 10.0',
    "gnss dropout permanent": 'type = "sensor_dropout"\nsensor = "gnss"\nstart_s = 15.0',
    "baro dropout permanent": 'type = "sensor_dropout"\nsensor = "baro"\nstart_s = 15.0',
    "altimeter dropout permanent": 'type = "sensor_dropout"\nsensor = "altimeter"\nstart_s = 30.0',
    "imu dropout 0.5 s": 'type = "sensor_dropout"\nsensor = "imu"\nstart_s = 25.0\nduration_s = 0.5',
    "imu dropout permanent": 'type = "sensor_dropout"\nsensor = "imu"\nstart_s = 25.0',
    # sensor bias (growth)
    "gnss bias 20 m horizontal": 'type = "sensor_bias"\nsensor = "gnss"\nstart_s = 25.0\nvector = [20.0, 0.0, 0.0]',
    "gnss bias 15 m vertical": 'type = "sensor_bias"\nsensor = "gnss"\nstart_s = 25.0\nvector = [0.0, 0.0, 15.0]',
    "baro bias ramp 50 Pa/s": 'type = "sensor_bias"\nsensor = "baro"\nstart_s = 20.0\nrate = 50.0',
    "altimeter bias +3 m": 'type = "sensor_bias"\nsensor = "altimeter"\nstart_s = 30.0\nmagnitude = 3.0',
    "accel bias step 0.2 m/s^2": 'type = "sensor_bias"\nsensor = "imu_accel"\nstart_s = 20.0\nvector = [0.2, 0.2, 0.0]',
    "gyro bias step 0.1 deg/s": 'type = "sensor_bias"\nsensor = "imu_gyro"\nstart_s = 20.0\nvector = [0.0, 0.00175, 0.0]',
    # numerical failures
    "imu NaN 0.2 s": 'type = "sensor_nan"\nsensor = "imu"\nstart_s = 25.0\nduration_s = 0.2',
    "baro NaN permanent": 'type = "sensor_nan"\nsensor = "baro"\nstart_s = 20.0',
    "propellant gauge NaN permanent": 'type = "sensor_nan"\nsensor = "propellant"\nstart_s = 20.0',
    # engine underperformance
    "engine 80 % from launch": 'type = "engine_underperformance"\nstart_s = 0.0\nmagnitude = 0.8',
    "engine 80 % in landing burn": 'type = "engine_underperformance"\nstart_s = 25.0\nmagnitude = 0.8',
    "engine 90 % from launch": 'type = "engine_underperformance"\nstart_s = 0.0\nmagnitude = 0.9',
    # actuator malfunction
    "gimbal pitch stuck (landing burn)": 'type = "gimbal_stuck"\naxis = "pitch"\nstart_s = 25.0',
    "gimbal pitch at 25 % rate": 'type = "gimbal_slow"\naxis = "pitch"\nstart_s = 5.0\nmagnitude = 0.25',
    # delayed commands
    "commands 50 ms late": 'type = "command_delay"\nstart_s = 0.0\nmagnitude = 0.05',
    "commands 200 ms late": 'type = "command_delay"\nstart_s = 0.0\nmagnitude = 0.2',
    # communication failure
    "sensor packets lost 0.2 s": 'type = "packet_loss"\nstart_s = 25.0\nduration_s = 0.2',
    "sensor packets lost 1 s": 'type = "packet_loss"\nstart_s = 25.0\nduration_s = 1.0',
    # software state error
    "leg switch closes in flight": 'type = "leg_switch_spurious"\nstart_s = 30.0',
    "leg switches fail open": 'type = "leg_switch_open"\nstart_s = 0.0',  # Phase 9c (FM-06)
    # estimator divergence
    "navigation corrupted 10 m (test command)": 'type = "nav_corruption"\nstart_s = 25.0\nvector = [10.0, 0.0, 10.0]',
}


@dataclass
class Flight:
    case: str
    monitor: bool
    seed: int
    outcome: str
    within_limits: bool
    miss_m: float
    detected: bool
    latency_s: float
    classification: str
    responses: list[str]
    false_alarms: int
    dispersion_detections: int = 0


def scenario_text(fault: str, monitor: bool, seed: int) -> str:
    text = BASE.read_text()
    text = text.replace('vehicle_file = "../vehicles/h1.toml"',
                        f'vehicle_file = "{(REPO / "config/vehicles/h1.toml").as_posix()}"')
    text = text.replace("seed = 1", f"seed = {seed}", 1) if "seed = 1" in text else text
    text += f"\n[fault]\n{fault}\n\n[fault_monitor]\nenabled = {'true' if monitor else 'false'}\n"
    if "nav_corruption" in fault:  # injected inside the flight software: needs test mode (FM-11)
        text += "\n[flight_software]\ntest_mode = true\n"
    return text


def fly(sim: Path, case: str, monitor: bool, seed: int, work: Path, fsw: Path | None = None) -> Flight:
    """One flight; with `fsw` (the vtvl_fsw program) the flight software runs as its own
    process (software in the loop, Phase 9b/9c)."""
    path = work / f"case_{abs(hash((case, monitor, seed)))}.toml"
    path.write_text(scenario_text(CASES[case], monitor, seed))
    out = work / f"run_{path.stem}"
    sil = ["--fsw-process", str(fsw)] if fsw is not None else []
    subprocess.run([str(sim), str(path), *sil, "--out", str(out)], check=True, capture_output=True, text=True)
    m = json.loads((out / "run.json").read_text())
    f, td = m["fault"], m["touchdown"]
    return Flight(case, monitor, seed, m["termination"], bool(td["within_limits"]),
                  float(td["miss_distance_m"]) if td["occurred"] else float("nan"), bool(f["detected"]),
                  float(f["detection_latency_s"]), f["classification"].split(":")[0], f["responses"],
                  int(f["false_alarms"]), int(f.get("dispersion_detections", 0)))


def campaign(sim: Path, seeds: range, cases: list[str] | None = None, fsw: Path | None = None) -> list[Flight]:
    flights = []
    with tempfile.TemporaryDirectory() as tmp:
        for case in cases or list(CASES):
            for monitor in (True, False):
                for seed in seeds:
                    flights.append(fly(sim, case, monitor, seed, Path(tmp), fsw))
    return flights


def table(flights: list[Flight]) -> str:
    rows = ["| Fault | Detected (latency) | Classification | Response | Landed within limits: monitor on | off |",
            "| --- | --- | --- | --- | --- | --- |"]
    for case in dict.fromkeys(f.case for f in flights):
        on = [f for f in flights if f.case == case and f.monitor]
        off = [f for f in flights if f.case == case and not f.monitor]
        det = [f for f in on if f.detected]
        lat = f"{len(det)}/{len(on)} ({min(f.latency_s for f in det):.2f}-{max(f.latency_s for f in det):.2f} s)" \
            if det else f"0/{len(on)}"
        cls = ", ".join(sorted({f.classification for f in det})) or "-"
        resp = "; ".join(sorted({r.split(' (')[0] for f in on for r in f.responses[:1]})) or "-"
        ok_on = sum(f.within_limits for f in on)
        ok_off = sum(f.within_limits for f in off)
        outcomes_on = ", ".join(sorted({f.outcome for f in on}))
        outcomes_off = ", ".join(sorted({f.outcome for f in off}))
        rows.append(f"| {case} | {lat} | {cls} | {resp} | {ok_on}/{len(on)} ({outcomes_on}) | "
                    f"{ok_off}/{len(off)} ({outcomes_off}) |")
    return "\n".join(rows)


if __name__ == "__main__":
    # python -m vtvl.fault_campaign <vtvl_sim> [seeds] [<vtvl_fsw>]   (third: SIL)
    exe = Path(sys.argv[1])
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 5
    fsw_exe = Path(sys.argv[3]) if len(sys.argv) > 3 else None
    result = campaign(exe, range(1, n + 1), fsw=fsw_exe)
    print(table(result))
    print(f"\nfalse alarms (detections before the fault): {sum(f.false_alarms for f in result)}")
    print(f"correct detections of a dispersed engine: {sum(f.dispersion_detections for f in result)}")
