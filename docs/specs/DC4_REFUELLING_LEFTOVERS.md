# DC-4: separation, docking momentum and drag (specification)

**Status: APPROVED (2026-12-05)** with the owner's answers "Approve as proposed (Recommended)" (separation and
momentum) and "Sensitivity only, as proposed (Recommended)" (drag); **amended the same day by SEP-01-A1** (section 5).
- Owner's choice of 2026-12-05 (day 2 of the 4-day close-out): "Separation after the transfer", "Docking momentum"
  and "Drag at 170 km".
- Analysis of hypothetical vehicles (E3): point masses, impulsive burns. Every new value is an UNRESOLVED
  placeholder.

## 1. Fundamental issues stated first

1. **Docking momentum and separation both change the spacecraft's orbit, and so its TLI state.** DC-6e's returns
   start from that state. A full DC-6e rerun takes many hours here (600 returns). So the rule proposed is to rerun it
   only if the change at TLI is not small against what DC-5c's dispersions already cover (SEP-04).
2. **Drag above 86 km needs an atmosphere the project does not have.** The USSA-1976 model in `ascent.py` stops at
   86 km. A thermosphere placeholder is proposed: an exponential through the USSA-1976 tabulated densities at
   150 km (2.076e-9 kg/m³) and 200 km (2.541e-10 kg/m³), scale height about 23.8 km. The real density at 170 km
   varies with solar activity by a factor of several, so it is a sensitivity, not adopted (DRAG-03).
3. **Drag acts on the spacecraft's coast too.** It waits about 3.7 days at 200 km before TLI. Adding drag there
   changes the TLI state for everything downstream. This spec keeps drag a rendezvous sensitivity (both craft, during
   the rendezvous only) and states the coast's omission.

## 2. Proposed decisions

| ID | Proposal |
| --- | --- |
| MOM-01 | **Docking momentum.** At contact the two craft join with momentum conserved (perfectly inelastic, point masses). The spacecraft's velocity changes by m_tanker / (m_tanker + m_spacecraft) × the relative velocity: about +0.026 m/s along its track at 0.05 m/s. The joined pair coasts (G3) through the transfer. |
| SEP-01 | **Separation.** At the end of the transfer the tanker is pushed away with **0.10 m/s** relative (UNRESOLVED), straight **backward along the track (−V-bar)**, momentum conserved: the spacecraft gets the opposite share. A backward push lowers the tanker's orbit, so it drifts ahead of and below the spacecraft, away from the spacecraft's prograde TLI. |
| SEP-02 | **Safety checks:** the distance between the two stays **≥ 100 m after the first 600 s**, and is **≥ 1 km at the TLI's ignition** (UNRESOLVED), from separation to ignition, sampled every 10 s in G3. Also reported: the distance during the TLI burn, from the finite burn's states if DC-5b's model gives them, otherwise stated as not checked. |
| SEP-03 | Both are **adopted for DC-4c** (MOM-01, SEP-01): the spacecraft's state at TLI then includes both impulses. |
| SEP-04 | **DC-6e rule.** Report the change in the spacecraft's TLI state (position, velocity). Rerun DC-6e's error-free run at each tower, and the full campaign only if the change exceeds 1 % of DC-5c's TLI state dispersion (1σ). The report says which held. |
| DRAG-01 | **Drag, as a sensitivity.** Both craft in the rendezvous: drag acceleration ½ρ Cd A / m × v_air² on the air-relative velocity, with the air co-rotating. Cd 2.2, A 63.6 m² (the 9 m body's reference area), each craft's own mass (UNRESOLVED). ρ from issue 2's exponential. |
| DRAG-02 | **Option `vtvl_orbit rendezvous --drag RHO_REF H_REF SCALE CD AREA`**, off by default. DC-4b's seven days are flown with it, and the dv, propellant and docking reported against the drag-free run. |
| DRAG-03 | **Not adopted for DC-4c**, because of the atmosphere's uncertainty. The report gives the cost so the owner can decide later. |
| VER | Momentum: the combined momentum before and after, to 1e-9 relative. Separation: the HCW drift direction against the closed form. Drag: against an independent Python integration of the same drag. Options off: everything unchanged. Refusals for invalid values. |

## 3. Expected result, stated before running (to be checked, not assumed)

- **Momentum and separation:** spacecraft velocity changes of about 0.026 and 0.06 m/s. That moves the TLI state
  by tens to hundreds of metres after 5 to 21 h, well inside the TLI dispersions, so DC-6e should not need
  rerunning.
- **Separation:** the tanker drifts ahead and below about 1 km per hour.
- **Drag:** about 2 to 3 m/s of extra dv in the phasing orbit (1 to 2 days at 170 km), so tens of kg.

## 4. Not claimed

No real vehicle is shown to dock, separate or fly through the real thermosphere.

## 5. Amendment SEP-01-A1 (2026-12-05; answer "Push 0.20 m/s, keep checks (Recommended)")

**The error, stated:** SEP-01's 0.10 m/s push and SEP-02's "≥ 100 m after 600 s" contradict each other. A 0.10 m/s
push moves the tanker about 60 m in 600 s (57.4 m flown at all three towers), so the approved values failed by
design. **SEP-01-A1:** the push is **0.20 m/s** (UNRESOLVED); SEP-02's checks are unchanged. The spacecraft's share
is about 0.07 m/s.

## 6. Section 3's expectation, corrected after running

Section 3 expected the TLI state to move "by tens to hundreds of metres". That was wrong. At the fixed TLI epoch it
moves by 3 to 22 km. Almost all of this is timing: the spacecraft arrives about 0.4 to 2.9 s early along its own
orbit. The orbit's shape moves by about 130 to 220 m. Under SEP-04's 1 % rule, either measure is far above 1 % of
DC-5c's dispersions, so DC-6e was rerun in full (SEP-04). Results: `docs/reports/DC4_REFUELLING_LEFTOVERS.md`.

## 7. Amendment SEP-01-A2 (2026-12-05; answer "Push forward + fix the solver (Recommended)")

The new SEP-05 check (`docs/specs/DC4_DRAG_AND_TLI_SEPARATION.md`) samples the distance during the finite TLI burn. It
found that SEP-01-A1's backward push sends the tanker below and ahead of the spacecraft, into the burn's path: on the
official day the spacecraft passed it at 2.0, 2.4 and 0.46 km (0°, 330°, 225°).

**SEP-01-A2:** the tanker is pushed along **+V-bar** (forward), at the same 0.20 m/s. It then rises and falls behind,
out of the burn's path. SEP-02 and SEP-05 apply unchanged.

From that state the finite TLI design's site stage stalled at 225° (its line search found no descent with a 1e-5 m/s
difference step). The design now retries that stage with 1e-4, then 1e-6 m/s. A first attempt that converges is
unchanged.
