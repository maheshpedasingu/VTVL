# Phase 9c walkthrough: closing the gaps the review found

## 1. A switch that never closes

The landing ends when the leg touchdown switches close: guidance cuts the engine. The decision
review found what happens if they never close: the vehicle sits on its legs with the engine at
41 % thrust, burning propellant, and the old verdict still said "landed within limits".

Two fixes, one for the flight software and one for the judge:

- **Flight software.** Guidance already had a backup for switches known to be broken: if the
  estimated feet are within 0.5 m of the ground and the vertical speed stays below 0.25 m/s for
  0.1 s, the vehicle must be standing. That test now also runs when the switches simply stay open.
  It cannot fire too early in a normal landing: the switches close 13 ms after touchdown, long
  before 0.1 s has passed.
- **Judge.** A landing now counts only if the engine has been told to stop. A vehicle standing
  with its engine running is `landed_engine_running`, a failure.

Ask yourself why both are needed: without the second, a missing cutoff would never show up in the
results.

## 2. Limits that hide mistakes

Some guidance values are clamped to keep the numbers safe (a square root needs a positive number,
a division needs a non-zero cosine). A clamp that is active means the engine model or the attitude
is not what guidance assumed, so guidance now says so with a `guidance_limit` event. In every
normal scenario these events never appear; when one does, it is a clue.

## 3. Test commands

To test how the flight software copes with a corrupted navigation estimate, something has to
corrupt it from the inside. Before, a setting in the flight-software options did this. Now that the
flight software can be a separate program, the only way in is a message, so the corruption is a
**test command**. The flight software accepts it only in test mode, logs a refusal otherwise, and
in a **flight build** (`-DVTVL_FLIGHT_BUILD=ON`) the code that accepts it does not exist at all.
That is the usual rule for test features in flight software: they must be impossible to trigger by
accident in the real thing.

## 4. Checking against what really happened

The fault monitor compares how the engine and gimbal respond with what they were told. If commands
arrive late, comparing with the latest command looks like a broken engine. Since Phase 9a the
actuators report which command they applied, so the monitor now compares with that one, taken from
a list of the last 256 commands sent. With no delay this is exactly what it did before, so normal
flights are unchanged to the last bit.

## 5. The proof

The whole fault campaign (27 faults, monitor on and off, 5 seeds) was run twice: flight software
in the same program, and as its own program. All 270 flights came out identical. That is the exit
gate of Phase 9: the flight software works the same behind a real interface.

## 6. Try it

```powershell
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\guided_landing_nav_test.toml `
    --fsw-process .\build\windows-msvc\Release\vtvl_fsw.exe --out runs\nav_test
cd python; python -m vtvl.fault_campaign ..\build\windows-msvc\Release\vtvl_sim.exe 2 ..\build\windows-msvc\Release\vtvl_fsw.exe; cd ..
```

In `runs\nav_test\run.json` find the `fault_injection` event and the detection 0.5 s later. Then
edit the scenario to `test_mode = false` and run it again: the command is refused.
