# DC-4c: the propellant transfer and the refuelling campaign (report)

**ANALYSIS, HYPOTHETICAL VEHICLES (E3).** Specification `docs/specs/DC4_ORBITAL_REFUELLING.md` (DC4-05, DC4-06,
DC4-07, DC4-08; amendments DC4-01-A1, DC4-06-A2, and three new ones of 2026-12-02: DC4-06-A3, DC4-06-A4, DC4-05-A1).
One tanker, DC-4b's rendezvous (J2, impulsive, point masses), transfer as mass at 50 kg/s with 1 % loss, boil-off
0.1 %/day on both vehicles, masses only. Settling thrust, fluid behaviour, docking and separation are not modelled.
Every value is an UNRESOLVED placeholder. Linux GCC 13, 2026-12-02; the Windows run is not yet recorded.

## 1. Answer

**One tanker (N = 1) fills the spacecraft to the +20 t target, and the transfer ends 19.6 h before the TLI.**

| | value |
| --- | --- |
| spacecraft launch | 2027-01-24 22:45:43 UTC (revolution 61 of DC-5a's search, node b) |
| tanker launch | 2027-01-25 22:39:56 UTC; insertion 22:47:44 |
| docking | 2027-01-27 20:43:34 UTC (DC-4b's rendezvous: 67.1 m/s, all DC4-04 criteria met) |
| transfer | 16.1 min; 48.22 t leaves the tanker, 47.74 t reaches the spacecraft, 0.48 t lost |
| TLI | 2027-01-28 16:32:51 UTC (21 min after DC-6a's design; the return designed again from this state) |
| spacecraft propellant before TLI | **149.03 t** (the target), against 101.71 t at insertion |
| boil-off | spacecraft 0.42 t (3.7 days); tanker 0.20 t before docking |
| tanker left after the transfer | 51.17 t (47.8 t above its 3.3 t reserve; it deorbits with it, not modelled) |
| at the entry interface (error-free) | **31.92 t** of propellant, against 11.92 t unrefuelled: **+20.00 t** |

- **The target (DC4-06-A3).** The mass before TLI whose error-free finite TLI burn ends 20 t heavier than the same burn
  from the unrefuelled insertion mass: 202.85 t (149.03 t of propellant). Its burn ends at 85.74 t, against 65.74 t.
  The study's +20 t case (DC-6d report, section 3: 46 of 61 caught at 0°) is reproduced: the error-free return flown at
  each mass to the entry interface (DC-5c's run 0, no correction needed) arrives with 31.92 t and 11.92 t.
- **One tanker could give much more.** Filled until it reaches its reserve, it would bring the spacecraft to 196.4 t
  before TLI (95.1 t delivered). The +20 t target uses about half of that.
- **Without a tanker** the spacecraft has 101.33 t at TLI (0.38 t of boil-off over the 3.7 days), 47.7 t short.
- **The independent reference** (`python/vtvl/refuel_ref.py`, SciPy integration with the transfer's end found by an
  event) agrees with the C++ ledger to 1e-10 kg on this campaign. The ledger's mass balance is zero to round-off.

## 2. Fundamental issues met, and how

1. **The tanker could not arrive before DC-6a's TLI.** DC-6a's design launches the spacecraft on 2027-01-27 and does
   its TLI 19 h later; DC-4b's earliest tanker docks on 01-30. The owner chose to keep the TLI date and launch the
   spacecraft earlier (DC4-06-A4: "Launch the spacecraft earlier"). DC-5a's launch-time search is run on earlier days
   for the revolution whose TLI is nearest DC-6a's (revolutions 13, 29, 45 and 61 on 01-27 to 01-24). The TLI then
   moves by 15 s to 21 min, and the site-targeted return is designed again from the new TLI state (3,165.6 m/s; the
   tower 3,000.000 km along the entry track and on it; entry -6.50°). The latest day on which the transfer ends before
   the TLI is chosen (least boil-off): 01-24. On 01-25 to 01-27 the tanker docks 3.7 h to 2.1 days after the TLI.
2. **"Only what is needed" was first offered as matching the study's +20 t case, which was wrong.** DC4-06-A2 as
   approved measures the 20 t from DC-4a's design (TLI plus the full 200 m/s allowance, arriving with the reserve):
   about 135 t before TLI, and about 27 to 28 t at entry in the error-free run. The study's +20 t case is DC-6's own
   arrival plus 20 t. The owner chose the study's case (DC4-06-A3: "Match the +20 t study"), about 149 t.
3. **The centre of mass cannot be computed.** DC4-05 asks for both vehicles' centre of mass through the transfer;
   there are no tank positions or docking geometry, and nothing uses the result. The owner chose masses only
   (DC4-05-A1: "Masses only, CoM deferred").
4. **The rendezvous and the spacecraft's coast use different gravity.** DC-4b flies the rendezvous in J2 (DC4-04);
   the spacecraft's coast to the TLI is G3 (Earth with J2, Moon and Sun; DC-5a). At the docking time the spacecraft's
   J2 and G3 positions differ by **49 m** (250 to 370 m on the other days tried). The tanker therefore docks with the J2
   spacecraft, not the G3 one; a real closing would correct this with relative navigation, which DC-4 does not model.
   The spacecraft's orbit and TLI are those of the G3 coast; docking does not change them (the tanker arrives at zero
   relative speed), and separation is not modelled.

## 3. Method

- **The launch.** `dc5a_timing.launch_for` (unchanged) on each candidate day, node b, seeded with DC-6a's TLI time;
  the revolution k is moved until the TLI time is nearest. The design: `freereturn --tli-state ... --site 28.5 0 3000
  --g3` (`dc6a_sweep.targeted`, unchanged).
- **The target.** A secant on the mass before TLI, each step `tliburn --site` (DC-6a's finite burn, through
  `dc6a_campaign.nominal_for`, unchanged), to 1e-7 kg.
- **The tanker.** `dc4b_rendezvous.tanker_day` (unchanged) on the day after the spacecraft's launch: the node match at
  insertion, then the secant on the launch time so the nodes agree on arrival. The tanker is DC-4b's: 166.41 t at
  insertion, of which 63.81 t is dry (the vehicle plus the payload tank's 10 t structure) and 102.60 t propellant.
- **The ledger** (`src/orbit/refuel.{hpp,cpp}`, `vtvl_orbit refuel`). Times from the spacecraft's insertion
  (2027-01-24 22:52:36 UTC). Boil-off dp/dt = -k p with k = -ln(1 - 0.001)/86400 on each vehicle from its insertion.
  Each rendezvous burn's propellant from the tanker's mass at that moment (Isp 375 s): 3.006 t, against DC-4b's
  3.008 t without boil-off. The transfer starts at docking. Donor and receiver follow
  p_d(T) = p_d0 e^(-kT) - r (1 - e^(-kT))/k and p_r(T) = p_r0 e^(-kT) + 0.99 r (1 - e^(-kT))/k, with r = 50 kg/s.
  It stops when the receiver, boiled off to the TLI time, holds the target (closed form for T), or when the donor
  reaches its reserve. Refused: a tanker docking after the TLI, a transfer that would end after it, a burn outside the
  rendezvous, invalid settings.
- **The handover.** `dc5c_campaign.one_run` run 0 (unchanged) at the target mass and at the insertion mass, to the
  entry interface.
- Driver `python/vtvl/dc4c_campaign.py`; output `dc4c_campaign.json` (outside the repository).

## 4. Verification (DC4-07)

| check | result |
| --- | --- |
| C++ ledger against the SciPy reference: one tanker, two tankers (the first stopped by its reserve, boil-off 2 %/day), no transfer needed | within 1e-5 kg and 1e-5 s (1e-10 kg on the campaign) |
| boil-off of one day | exactly the daily fraction |
| transfer closed form against 300,000 midpoint steps | within 1e-6 kg |
| mass conservation: start = end + boil-off + burns + losses | zero to round-off |
| refusals (short, late docking, transfer past the TLI, bad settings or options) | refused with the reason, no number |
| determinism | identical outputs |
| labels | "masses only", "not modelled", "UNRESOLVED" in every ledger output |

Tests: `tests/unit/test_dc4_refuel.cpp` (4), `python/tests/test_dc4c.py` (3). All C++ and Python tests pass
(Linux: 422 Python fast tests).

## 5. Open for the owner

- **DC-6e** (approved, not built): the mission flown at the refuelled mass, with the entry's ballistic coefficient
  scaled with the entry mass. Its start is this report's handover: TLI at 202.85 t on 2027-01-28 16:32:51 UTC, entry
  with 31.92 t.
- **Carried from DC-4b:** the final approach (the two-impulse closing brakes at contact), and the targeted raise.
- **New here:** the J2/G3 difference at docking (49 m), and no separation or time margin between the transfer's end and
  the TLI (19.6 h here, not a criterion). Pad turnaround between the two launches (23.9 h) is not considered.

## 6. Not claimed

No real vehicle is shown to refuel in orbit. Fluid transfer, settling, boil-off physics, docking mechanisms, attitude
control and separation are represented only by the labelled placeholders above.
