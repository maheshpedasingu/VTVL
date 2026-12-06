# DC-4: docking momentum, separation and drag at 170 km (report)

ANALYSIS, HYPOTHETICAL VEHICLES (E3): point masses, impulsive pushes, every value an UNRESOLVED placeholder. Spec:
`docs/specs/DC4_REFUELLING_LEFTOVERS.md` (approved 2026-12-05, amended by SEP-01-A1). Day 2 of the 4-day close-out.

## 1. Answer

- **Docking momentum (MOM-01), adopted.** At contact the spacecraft gains 0.0257 m/s at all three towers. Momentum is
  conserved to 1e-16.
- **Separation (SEP-01-A1), adopted.** The tanker gets a 0.20 m/s push straight back along the track.
  - The spacecraft's share is 0.0726 m/s.
  - The two are 114.8 m apart at 600 s.
  - At the TLI's ignition they are 41.5 km, 44.7 km and 9.6 km apart (0°, 330°, 225°).
  - Both SEP-02 checks pass at every tower.
  - The tanker drifts below and ahead, as the Clohessy-Wiltshire solution says (488 m below and 2.78 km ahead after
    1 h).
- **DC-4c with both:** the TLI state moves by 20.5 km, 22.0 km and 4.8 km at the fixed TLI epoch.
  - The return is designed again from the new state.
  - N stays 1, on the same day (2027-01-24), and every hand-over reaches the entry with +20 t.
  - The fill target changes by −1.7 to −3.0 kg.
- **DC-6e rerun in full (SEP-04): 581 of 600 captured end to end (195, 197 and 189), and the error-free run at
  each tower.** The baseline is 539. But the gain does not come from separating: see section 4. All 600 returns
  pass, as before.
- **Drag at 170 km (DRAG-01 to 03): a sensitivity, not adopted.**
  - The three short-wait tanker days still dock, at −1.0 to +2.6 m/s against drag-free G3.
  - The four long-wait days (waits of 5.9 to 7.7 days) are infeasible. The tanker's phasing orbit decays below 100
    km before the raise.

## 2. Fundamental issues met, and how

1. **My separation spec contradicted itself.** A 0.10 m/s push moves only about 60 m in 600 s, but SEP-02 asked for
   100 m by then. Every tower failed by design (57.4 m). The owner chose to double the push and keep the checks
   (SEP-01-A1).
2. **My expected TLI change was wrong.** The spec expected tens to hundreds of metres. At the fixed TLI epoch it is
   4.8 to 22 km.
   - Almost all of that is timing: the spacecraft arrives 0.4 to 2.9 s early along its orbit.
   - The orbit's shape moves by about 130 to 220 m (from the nearest point of the plain coast, on a 0.05 s grid, so
     ±200 m).
   - Under SEP-04's rule (1 % of DC-5c's dispersions), either measure triggers the full DC-6e rerun, so it was rerun.
3. **Drag makes long phasing waits impossible at 170 km.** The exponential thermosphere gives 3.3 km/day of decay at
   170 km, faster as the orbit sinks. From 170 km the orbit reaches 100 km in about 7 days, so waits of about 6 days
   or more do not survive.
   - The C++ now stops with "the orbit decayed below 100 km (drag)". Before, the integrator ran out of steps.
4. **Simplifications.**
   - The pushes are instantaneous, between point masses.
   - The drag uses one ballistic coefficient for both craft: the tanker's insertion mass over Cd·A, 1186 kg/m². DRAG-01
     asked for each craft's own mass. The spacecraft (155.5 t against 166.4 t) would have a 7 % lower coefficient,
     so about 7 % more drag. This is stated, not fixed; drag is not adopted.
   - The spacecraft's own 3.7-day coast at 200 km before the TLI has no drag (spec issue 3). At this density it would
     lose about 1 km of altitude per day.

## 3. Method

- **Momentum (MOM-01).**
  - The masses at contact come from the ledger: the spacecraft 155.2 t, the tanker 163.9 t.
  - The velocities come from the G3 rendezvous's end states.
  - The pair's velocity is the mass-weighted mean, taken at the spacecraft's position.
  - The pair then coasts in G3 to the transfer's end.
- **Separation (SEP-01-A1, SEP-02).**
  - At the transfer's end, the masses after the transfer come from the ledger.
  - The tanker is pushed −V-bar, and the spacecraft gets the opposite share.
  - Both craft are propagated separately in G3 to the TLI's ignition, sampled every 10 s.
  - The distance during the finite TLI burn is not checked: the burn's states are not returned to this campaign.
- **DC-4c (SEP-03).**
  - The spacecraft's state at the TLI epoch then includes both impulses.
  - The site-targeted return is solved again from it, and the fill target and ledger follow.
  - The separation time moves with the fill. One repetition settled it to −0.03 to −0.06 s; the impulses use the
    previous transfer end, and that is the difference.
- **Drag (DRAG-01, 02).**
  - `vtvl_orbit rendezvous --drag RHO_REF H_REF SCALE CD AREA`, with ρ = 2.076e-9 kg/m³ at 150 km and scale height
    23.8 km (through USSA-1976's 150 and 200 km values).
  - The air co-rotates, and the drag acts on both craft throughout the rendezvous.
  - DC-4b's seven days are flown with G3, the final approach and the targeted raise, against the drag-free G3 run.

## 4. Results

### DC-4c with momentum and separation

| Tower | Spacecraft dv: dock / separation (m/s) | Distance at 600 s | Distance at TLI | TLI change at fixed epoch | Fill change | Transfer ends before TLI |
| --- | --- | --- | --- | --- | --- | --- |
| 0° | 0.0257 / 0.0726 | 114.8 m | 41.5 km | 20.5 km, 24.4 m/s | −3.0 kg | 19.4 h |
| 330° | 0.0257 / 0.0726 | 114.8 m | 44.7 km | 22.0 km, 26.3 m/s | −2.4 kg | 20.9 h |
| 225° | 0.0257 / 0.0727 | 114.8 m | 9.6 km | 4.8 km, 5.8 m/s | −1.7 kg | 4.7 h |

The velocity change at the fixed epoch is mostly the timing too: 20 km of along-track shift turns the velocity vector
by about 24 m/s. The hand-over (error-free run to the entry) reaches the entry at −6.500° with 85,736 to 85,744 kg,
20.0 t more than the unrefuelled run, and 3,000 km downrange of the site within 1 m.

### DC-6e rerun

| Tower | Returns passed | At DC-1's gate | Captured end to end | Same code, no separation (control) |
| --- | --- | --- | --- | --- |
| 0° | 200 | 196 | 195 | 185 at the gate, 185 captured |
| 330° | 200 | 197 | 197 | 177, 176 |
| 225° | 200 | 189 | 189 | 179, 178 |
| Total | 600 | 582 | 581 | 541, 539 |

- **The control run** is today's code from DC-4c without separation. It reproduces DC-6e's official 539 (section
  0c) exactly, so the code did not change underneath.
- **What changed.** The 42 extra captures are runs that now reach DC-1's gate. The gate failures are all the settle
  segment's: "no feasible time to go", with the tilt at 1.95 to 2.16° against its 2° limit.
  - They fell from 59 to 18, and only 2 runs fail in both.
  - The descent's aim is calibrated by each tower's error-free run, and that calibration moved by 180 to 400 m
    (0°: −882, −504 → −639, −327 m east, north).
  - The returns themselves barely changed: the 99th-percentile correction total is within 0.5 m/s.
- **What this means.** The separation did not make the catch better. The gate's success rate is sensitive to
  where the error-free run puts the aim: a few hundred metres of calibration move it by about 7 %. Both numbers are
  honest results of the same method. The 581 is official, because SEP-03 adopted the separation, but it should not
  be read as a margin. This is recorded as an open item (section 6).
- The one capture failure left is 0° run 187, CAP-8 only ("the swing does not decay"). The least propellant left
  after a catch is 804 kg (control: 763 kg).

### Drag at 170 km (sensitivity)

| Tanker day | Drag-free G3: dv, propellant, wait | With drag | Difference |
| --- | --- | --- | --- |
| 2027-01-28 | 51.66 m/s, 2321 kg, 1.72 d | 53.14 m/s, 2387 kg, 1.57 d | +1.47 m/s, +66 kg |
| 2027-01-29 | 44.38 m/s, 1996 kg, 1.13 d | 46.97 m/s, 2112 kg, 1.06 d | +2.59 m/s, +116 kg |
| 2027-01-30 | 49.61 m/s, 2230 kg, 0.55 d | 48.58 m/s, 2184 kg, 0.53 d | −1.03 m/s, −46 kg |
| 2027-01-31 | 49.03 m/s, 2204 kg, 7.66 d | infeasible: decays below 100 km | – |
| 2027-02-01 | 48.43 m/s, 2177 kg, 7.08 d | infeasible: decays below 100 km | – |
| 2027-02-02 | 47.94 m/s, 2155 kg, 6.49 d | infeasible: decays below 100 km | – |
| 2027-02-03 | 50.83 m/s, 2284 kg, 5.91 d | infeasible: decays below 100 km | – |

- Drag can lower the dv as well as raise it: the decay speeds up the phasing, so the wait shortens.
- DC-4c's chosen tanker day (the day after the spacecraft's launch) waits 1.7 days. So DC-4c itself would still be
  feasible with drag, but the long-wait days DC-4b relies on as fallbacks are not.

## 5. Verification

- **C++** (3 new; 352 tests, all pass on Linux). Python fast suite: 436 passed, 2 skipped.
  - the drag acceleration against the formula at 200 km (the fit point), and zero when off;
  - one day's decay at 170 km against the circular-orbit decay rate (within 15 %);
  - the refusal below 100 km.
- **Python** (2 new):
  - a SciPy replay of a drag rendezvous with its own drag model, reaching the same contact (5 cm, 1 mm/s); without
    `--drag` the result is the drag-free one, and an invalid density is refused;
  - momentum and separation: momentum conserved to 1e-9, the docking share as m_tanker / (m_tanker + m_spacecraft)
    of the relative speed, and the separated tanker's 1 h drift against Clohessy-Wiltshire (within 5 %).
- **Options off:** with `SEPARATION = None` and no `--drag`, DC-4c and DC-4b are as before (the drag-free tests and
  the earlier DC-4c path are unchanged).

## 6. Open for the owner

- Drag stays a sensitivity. Adopting it would need a solar-activity case, each craft's own ballistic coefficient,
  and the spacecraft's coast with drag. It would also rule out DC-4b's long-wait days at 170 km; a higher phasing orbit
  would avoid that.
- The distance during the finite TLI burn is not checked.
- **DC-6e's catch rate depends on the descent's aim calibration** (539 to 581 of 600 from a 180 to 400 m shift).
  Settling 2° tilt cases are the whole difference. A study of the settle's tilt limit, or of calibrating the aim from
  more than the error-free run, would say which number to trust.

## 7. Not claimed

No real vehicle is shown to dock, separate, or survive the real thermosphere. Every value is an UNRESOLVED
placeholder.
