# Phase RA: booster recovery by re-sizing and re-staging (specification)

**Status: APPROVED as written (2026-11-28, Mahesh Pedasingu). No liftoff-mass cap until the owner has seen the map (RA-06).**
Direction approved by the owner on 2026-11-28: "Re-size, then 6-DoF". This document is Phase A of
that direction. Phase B (6-DoF grid-fin steering, closure report section 9, roadmap Phase 25) gets
its own specification after Phase A reports.

## 1. Why

The P19–P21 closure report found recovery infeasible **for the current vehicle**: the booster
separates at about 3 km/s; a return to the launch site needs about 4.4 km/s of ideal velocity
change; the sized reserve (S-05: 1,400 m/s boostback and entry + 400 m/s landing, 99.3 t) gives
about 1.84 km/s. The report lists what was not studied: a re-sized vehicle with its ascent re-flown,
and a different staging point (section 7). Phase A studies exactly those two levers, in the existing
3-DoF models, without changing any guidance, limit or acceptance criterion.

## 2. What stays fixed (not reopened by this phase)

- The mission requirement: 100 t payload, 200 km circular orbit, 28.5 deg (sizing assumptions).
- Engine, Isp and structural-fraction assumptions S-01 to S-04 (UNRESOLVED values, unchanged).
- The P19/P20 recovery guidance and constants, the P21 feasibility test (`GATE_REACHED` and the entry
  `COMPLETE` or `NOT_NEEDED`), the limits (q 60 kPa, 4 g, 1 MW/m^2, gate tolerances), the S-08
  geometry and the dispersion model and seed. **No criterion is weakened.**
- The validated Phase 18c baseline (`expansion_sized.toml`, `expansion_ascent.toml`) is kept
  unchanged; every candidate is written to new files.

## 3. Proposed decisions

| ID | Proposal | Status |
| --- | --- | --- |
| RA-01 | **Two free parameters.** (a) The booster return reserve, as ideal dv for boostback and entry (S-05 today 1,400 m/s; landing 400 m/s kept); (b) the staging split, the booster's share of the ascent ideal dv (`size_vehicle(a, booster_dv)`; today the liftoff-mass optimum). Everything else is derived by the existing sizing code. | Approved |
| RA-02 | **Grid.** Reserve 1,400 to 4,600 m/s in 400 m/s steps (9 values); booster ascent dv from the optimum down by 0 to 1,500 m/s in 250 m/s steps (7 values): 63 candidates. The ranges are a choice, not a physical value (UNRESOLVED); refined around any feasible band. | Approved |
| RA-03 | **Every candidate is re-flown**, not approximated: sizing, then the existing C++ ascent with its steering re-solved for insertion (the Phase 18 method), then the separation state passed to the existing recovery pipeline, both sites the closure report used (launch site and burned downrange site). | Approved |
| RA-04 | **Ascent acceptance per candidate**: the Phase 18c criteria unchanged (insertion within tolerance, spacecraft propellant margin >= 0, max-q within limit). A candidate failing them is reported as ASCENT_INFEASIBLE, never dropped. | Approved |
| RA-05 | **Recovery feasibility per candidate**: the P21 test unchanged, phase-gate aborts off, the same propellant-scan method (feasibility is not monotone). | Approved |
| RA-06 | **Cost is reported, not hidden**: liftoff mass, booster and spacecraft propellant, ratio to the baseline, for every candidate. A liftoff-mass cap is **UNRESOLVED**: the owner sets one after seeing the map, or none. | Approved |
| RA-07 | **Robustness of a chosen candidate**: the same 100-case dispersion study (seed 20261126). The candidate is chosen by the owner from the map; no automatic selection. | Approved |
| RA-08 | **Outputs**: a trade map (table and chart), a report `docs/reports/RA_RESIZE_RESTAGE.md` with every case and its reason, and the chosen candidate as new config files. Generated run outputs are archived outside the repository, as for P21. | Approved |
| RA-09 | **Exit.** If a feasible region exists: the owner chooses a candidate, which becomes a proposed new baseline (a separate approval). If none: the report says so with the reasons, and Phase B proceeds against the best candidate. Either way, the preview page shows whatever result is computed, never a fabricated catch. | Approved |
| RA-10 | **Verification**: the sizing change reproduces today's baseline exactly at today's parameters (regression); a Python reference re-checks the reserve dv of each candidate; the recovery cross-check (C++ against the Python replay) runs on the chosen candidate as in P19–P21. | Approved |

## 4. What this phase cannot show

It is still 3-DoF with no aerodynamic steering, so a feasible result means "the energy is enough and
the existing guidance reaches the gate", not "the booster can be caught". Capture (H3 to H5) stays
dependent on Phase B and on Phase 26. All vehicle values remain hypothetical (E3).

## 5. Open items for the owner

1. Approve, amend or reject RA-01 to RA-10.
2. The grid ranges in RA-02 (UNRESOLVED choice).
3. Whether to set a liftoff-mass cap now or after the map (RA-06).
4. The phase name: "RA" is used here so that no roadmap number (23 to 31) means two things.
