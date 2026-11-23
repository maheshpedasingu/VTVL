# Phase 9b walkthrough: two programs, one flight

## 1. What changed

Until now the flight software was a C++ object inside the simulator. Now it can be its own
program, `vtvl_fsw`. The simulator starts it, sends it sensor packets, and reads back its commands.
The two programs share no memory: everything goes through the byte messages of Phase 9a. This is
called **software in the loop (SIL)**, the step before running the same code on a real flight
computer (hardware in the loop).

## 2. Pipes

Every program has a standard input and a standard output. When one program starts another, it can
connect them with **pipes**: what the parent writes into one pipe, the child reads as its input;
what the child prints, the parent reads. `src/sim/child_process.cpp` does this with the operating
system's own calls: `posix_spawn` on Linux, `CreateProcessW` on Windows.

One detail matters on Windows: text mode would turn byte 0x0A into 0x0D 0x0A, corrupting a binary
message, so `vtvl_fsw` switches its input and output to binary mode first.

## 3. The conversation

1. The simulator starts `vtvl_fsw <scenario.toml>`.
2. `vtvl_fsw` loads the scenario, builds the flight software exactly as the simulator would, and
   sends a **Hello** with the fingerprints (hashes) of the files it read. The simulator compares
   them with its own; if they differ, it refuses to fly.
3. Each cycle: the simulator sends a **sensor packet**; the flight computer answers with a
   **Reply** carrying the command and everything the simulator logs (navigation estimate,
   covariance, controller values, events).
4. At the end the simulator closes the pipe; `vtvl_fsw` sees end of input and exits.

## 4. What if the flight computer stops answering?

Reading from a pipe normally waits forever. That would hang the whole simulation, so a background
**thread** reads everything the child sends into a buffer, and the main thread waits for that
buffer with a time limit, the **command deadline** (2 s by default). If no reply arrives in time,
the simulator records `flight_software_failed`, kills the process, and the actuators keep the last
command, as a real vehicle's would if its computer froze. The tests make `vtvl_fsw` hang, exit, or
throw on purpose (`--test-hang-at`, `--test-exit-at`, `--test-throw-at`) to check each case.

Why 2 s and not 10 ms (one cycle)? The simulator waits for each reply before moving simulated time
on, so time in the simulation never runs ahead of the flight computer. The deadline only has to
catch a computer that has stopped, not a slow one.

## 5. The proof: bit for bit

The same scenario run both ways produces identical files, byte for byte. Any difference, even in
the last bit of one number in one of 4,500 cycles, would change the flight and show up. So the
separation adds nothing and loses nothing.

## 6. Try it

```powershell
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\guided_landing.toml --out runs\in_process
.\build\windows-msvc\Release\vtvl_sim.exe config\scenarios\guided_landing.toml `
    --fsw-process .\build\windows-msvc\Release\vtvl_fsw.exe --out runs\sil
fc.exe /b runs\in_process\telemetry.csv runs\sil\telemetry.csv
```

`fc` should report no differences. Open both `run.json` files: only `flight_computer` differs.

Next (9c): engine cutoff when the leg switches never close (FM-06), the remaining fault
requirements, and the whole fault campaign with the flight software in its own process.
