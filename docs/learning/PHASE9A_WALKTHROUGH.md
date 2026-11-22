# Phase 9a walkthrough: putting the flight computer's mail in envelopes

## 1. Why this phase exists

So far the flight software has been a C++ object that the simulator calls directly: it hands over
a `SensorPacket` struct and gets an `ActuatorCommand` struct back. A real flight computer is a
separate box. Everything it knows arrives as bytes over a wire, and its commands leave the same
way. Phase 9 makes our flight software a separate program (software in the loop, SIL). Phase 9a
does the groundwork while everything is still in one program, so that any difference we see later
can only come from the process split, not from the message format.

## 2. Turning a struct into bytes (serialisation)

`src/interfaces/wire.hpp` writes each field, in order, as bytes:

- integers least significant byte first ("little-endian"), on every computer;
- a `double` as its raw 64 IEEE-754 bits, copied with `std::memcpy` (the safe way in C++ to
  reinterpret bits). No rounding to text, so `0.1` arrives as exactly the same `0.1`, and even
  `-0.0` and NaN survive.

Exercise: in `CommandLayoutIsFixed`, the throttle 1.0 appears as bytes `00 00 00 00 00 00 F0 3F`.
Work out why: 1.0 is sign 0, exponent 1023 (0x3FF), mantissa 0, so its bits are 0x3FF0000000000000.

## 3. The envelope (frame) and the CRC

Bytes alone can be damaged or misread, so each message travels in a frame: a "magic" word
(`VTVL`) that says "this is one of ours", a version, a type, the length, the fields, and a
**CRC-32**, a 32-bit checksum computed from all the bytes. Flip any single bit and the CRC no
longer matches, so the receiver rejects the message instead of flying on a corrupted command.
(A CRC catches accidents, not deliberate tampering; that would need cryptography.)

The decoder is written so that it can never read past the end of the buffer: a short message
fails cleanly. The test `MalformedFramesAreRejected` tries every possible truncation.

## 4. Numbering the mail

Each sensor packet now has a number (`seq`), and so does each command. A lost packet still uses
up its number, so the flight software, receiving 5 after 2, knows 3 and 4 went missing
(`link_loss`). Receiving 2 again, or 1, means a duplicate or out-of-order delivery: that packet
is thrown away (`link_order`).

The actuator side also reports the number of the last command it applied. Normally that is the
command just sent. If it is behind for three cycles in a row, the commands are arriving late
(`command_latency`). Before this phase, late commands were only noticed indirectly, when the
gimbal lagged, and were misnamed "actuator degraded" after up to 22 s. Now they are named
correctly within 0.03 s of the first late command.

## 5. How do we know nothing changed?

The executive now encodes every message and decodes it again before use. We ran five reference
scenarios before and after: every output file is byte-for-byte the same. That is a strong test,
because any lost bit in any of the hundreds of thousands of messages would change the flight.

## 6. What to try

```powershell
ctest --preset windows-msvc-release -R Phase9a
cd python; python -m vtvl.fault_campaign ..\build\windows-msvc\Release\vtvl_sim.exe 3; cd ..
```

In the campaign table, look for `command_latency` and `link_loss` in the classification column.

Next (9b): the flight software becomes its own executable, and the two programs exchange exactly
these frames through pipes.
