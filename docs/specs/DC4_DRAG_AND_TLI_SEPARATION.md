# DC-4: drag with each craft's own mass, the spacecraft's coast in drag, and the separation during the TLI burn (specification)

**Status: APPROVED (2026-12-05; answer "Approve as drafted (Recommended)"). The tower model: "Keep the drawn tower".** These are the "smaller open items" of the owner's "make
it perfect" list. They follow `docs/reports/DC4_REFUELLING_LEFTOVERS.md`, section 6. Analysis of hypothetical vehicles
(E3); every value is an UNRESOLVED placeholder.

## 1. Fundamental issues (stated first)

1. **Drag stays a sensitivity.** The thermosphere's density at 170 to 200 km changes by a factor of about 10 with
   solar activity. The only density in the project is USSA-1976 (moderate activity), and nothing here sources a solar
   cycle. Adopting drag would need such a source; this spec does not adopt it.
2. **The spacecraft's own coast in drag changes the plan it feeds.** 3.7 days at 200 km lowers the orbit by about
   3.5 km, which moves the TLI state. A sensitivity shows by how much. Re-planning DC-4c around it is a separate
   decision.

## 2. Requirements

- **DRAG-04: each craft's own ballistic coefficient.** In the rendezvous, the spacecraft's coefficient is its own
  mass over Cd·A, separate from the tanker's (today one value serves both). Cd and A stay as DRAG-01 (2.2, 63.6 m²).
- **DRAG-05: the spacecraft's coast in drag, from insertion to the TLI.**
  - `vtvl_orbit propagate` gains `--drag` (as `rendezvous --drag`).
  - The DC-4c plan at 0°, 330° and 225° is flown with drag on:
    - both craft through the rendezvous (DRAG-04);
    - the spacecraft from insertion to contact and from separation to the TLI.
  - Reported: the change in the TLI state (position, velocity, and the timing and shape split of SEP-04), the
    rendezvous's dv, and whether the docking and transfer still meet DC4-04.
  - Not adopted: a sensitivity, as DRAG-03.
- **SEP-05: the separation during the TLI burn.** The finite TLI burn's states are sampled (`tliburn` gains the
  position and velocity in its CSV, appended). The tanker's coast is sampled at the same times. The distance between
  them during the burn is checked against SEP-02's 1 km at the TLI; it is expected to grow from the 9.6 to 44.7 km at
  ignition.
- **VER.**
  - C++: the per-craft coefficient (the target's drag uses its own mass); `propagate --drag` against the
    circular-orbit decay rate; the CSV's new columns equal the burn's end state.
  - Python: a SciPy replay of the spacecraft's drag coast. The SEP-05 distance is recomputed independently from the
    two sampled tracks.

## 3. Not in this spec

- **The tower model** (`mechazilla_t1.glb`). It is Draco-compressed and cannot be decoded here (no network for a
  decoder). It needs an export without Draco from the owner. Showing it is part of the preview work.

## 4. Not claimed

No real thermosphere or separation system is modelled. Every value is an UNRESOLVED placeholder.
