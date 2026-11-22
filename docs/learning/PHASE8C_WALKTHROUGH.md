# Phase 8c walkthrough: when things go wrong

## 1. The problem

Real hardware fails. A GNSS receiver loses its signal, a barometer drifts, a sensor sends
garbage, the engine delivers less thrust than it should, a gimbal jams, a data bus drops
messages. The directive asks for configurable faults, and for each one a record of when it
started, when the flight software noticed, what it thought had happened, what it did about it,
and how the flight ended. It also warns: do not call something fault tolerant because an error
message appeared. Show it with repeatable tests.

## 2. Three separate jobs

- **Injection** (the test rig): makes a fault happen. It lives on the world side, so the flight
  software never knows a test is running. One exception, a corrupted navigation estimate, has to
  be injected inside the flight software; it is flagged as a test hook wherever it appears.
- **Detection and classification** (the flight software's fault monitor): notices that something
  is wrong, using only what the flight computer can see, and names it.
- **Response**: does something useful about it, if anything can be done.

## 3. The ideas behind the checks

- **Freshness:** every sensor has a known rate. If nothing arrives for three sample periods, it
  has dropped out.
- **Innovations:** the navigation filter predicts each measurement before using it. A measurement
  far outside the predicted spread (the 99.9 % gate) is rejected. One rejection is noise; several
  in a row mean either that sensor is wrong or the filter is. To tell which, ask another sensor.
  If the barometer agrees with the filter but GNSS does not, blame GNSS. If both disagree, blame
  the filter (it has diverged) and reset it from GNSS.
- **Position vs velocity:** a GNSS receiver that jumps 20 m is wrong in position but right in
  velocity. A filter drifting because of an accelerometer bias is wrong in both. Testing the
  velocity part separately tells these apart.
- **Engine:** Newton's second law. The accelerometer measures thrust per unit mass, so
  measured thrust = mass x specific force (minus the drag the model predicts). Compare it with what
  the commanded throttle should give, through a copy of the engine's start-up and lag behaviour.
- **Gimbal:** the actuator reports its position. Compare it with what it should be doing.
- **Plausibility:** leg switches cannot close 250 m above the ground.

## 4. What the campaign taught

- Two faults were found in older code. A NaN landing profile made guidance command an 85 deg tilt;
  `std::max(a, NaN)` quietly returns `a`. And the tilt slew limit could carry a command past the
  tilt limit (a Phase 7b bug).
- The first response to a weak engine made things **worse**: rescaling the engine model shrank the
  landing profile's design deceleration to zero. The right response re-plans the landing for the
  engine you have (a higher design throttle).
- The first divergence check blamed the barometer for a corrupted estimate, because the barometer
  samples faster and complained first. The fix: only blame a sensor if another one has agreed with
  the filter since the complaints began.
- Without the monitor, one NaN IMU sample poisons the filter, which then throws an exception: a
  crashed flight computer. The simulator now records that as an outcome.

## 5. Results

Every injected fault (26 cases, 10 flights each) is detected and classified; no false alarm in
110 fault-free flights. The responses save every flight in 8 cases that are lost without them. Some
faults are detected but cannot be survived by this vehicle: losing its only IMU, a jammed gimbal,
commands 200 ms late, and a 20 % weak engine from launch. Those are design questions (redundancy),
not software ones.

## 6. Try it

```powershell
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\guided_landing_engine_fault.toml --out runs\fault
cd python; python -m vtvl.fault_campaign ..\build\windows-msvc\Release\vtvl_sim.exe 3; cd ..
```

Change `[fault]` in a copy of a scenario (types and keys in `src/sim/faults.hpp`), and set
`[fault_monitor] enabled = false` to fly the same fault without detection or response.
