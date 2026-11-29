# DC-2: the booster landing-engine trade (specification)

**Status: APPROVED (2026-11-29), as written.** The owner accepted Phase B (RB-a to RB-c), as `DC_DUAL_CATCH.md`
requires, and approved this specification, DC2-01 to DC2-07 with the nine-engine placeholder (AskUserQuestion answers
"Accept Phase B (Recommended)", "Approve as written (Recommended)", "DC-2 first (Recommended)"; DECISIONS.md).
Programme `docs/specs/DC_DUAL_CATCH.md` (DC-2: "minimum throttle and landing engine count on the closest designs,
until the booster reaches the approach gate or the trade shows it cannot"). Hypothetical vehicles (E3); every
engine value studied here is an UNRESOLVED placeholder.

## 1. The question, and what it can and cannot answer

RB-c part 2 found two independent blockers. No case reached the approach gate in 105 guided 6-DoF runs
(`docs/reports/RB_c_GUIDED_PART2.md`):

1. **Entry load (q).** Under H2 (60 kPa), the entry burn reaches the protected landing reserve before the predicted
   peak q falls inside the limit. The closest case is R2200_S500 run 1 downrange, at 61.2 kPa.
2. **The landing engines.** At the approved landing fraction 0.10, the landing burn runs out of altitude before the
   gate time. At 0.20 or 0.30 the minimum throttle (0.40) gives about 2.4 times the dry weight, so every ignition
   ends low and falling.

**DC-2 changes only the landing engines.** It asks: is there a landing-engine arrangement with which the booster
reaches the gate under every approved limit? It does not relax H2. It can still move blocker 1 indirectly: the
landing reserve that stops the entry burn is computed from the landing engines, so a smaller or cheaper landing can
leave more propellant for the entry burn. That effect is measured, not assumed.

If no arrangement reaches the gate, DC-2 says so, names which blocker binds in each case, and stops. The remaining
levers (lift during entry, a different q limit, an optimised guidance, a different mission: RB-c section 5) are
owner decisions outside DC-2.

## 2. Proposed decisions

| ID | Proposal | Status |
| --- | --- | --- |
| DC2-01 | **Engine model.** The model has no engine count: the booster's thrust is one liftoff-rated value (39,659,531.56 N), and the landing burn uses a fraction of it (P19-13: 0.10). The nine engines exist only in the preview's illustrative drawing. DC-2 proposes a **new placeholder: nine identical engines** (UNRESOLVED), so that a landing on N engines is the fraction N/9 (one engine 0.111, near the approved 0.10). Each lit engine throttles over [throttle_min, 1], with Isp as now. Entry and boostback subsets are unchanged (0.30). | Approved |
| DC2-02 | **The grid.** N = 1, 2, 3 engines (fractions 1/9, 2/9, 3/9) × throttle_min = 0.40 (S-08), 0.30 (as DC1-D1 for the catch), 0.20. The four designs RB-c studied (baseline, R1800_S750, R1400_S1250, R2200_S500 run 1), at both sites (downrange, launch site): 72 runs. The current values (fraction 0.10, minimum 0.40) are run once per design and site as the reference, and must reproduce RB-c part 2. | Approved |
| DC2-03 | **Method unchanged.** The RB-c guided 6-DoF return (`fly_guided`: entry burn on the P19-02 objectives, predictor-corrector glide, landing ignition from the approved 3-DoF planner, ZEM/ZEV landing burn) with only the landing-engine values changed. The protected landing reserve is recomputed for each arrangement by the existing rule. No guidance tuning per case. | Approved |
| DC2-04 | **Success is unchanged.** Reaching the gate means the S-08 gate box (≤ 5 m horizontal, \|v_up\| ≤ 5 m/s, ≤ 2 m/s horizontal, at 200 m) with every approved limit: H2 60 kPa, 4 g, the turn-rate limit and the propellant reserve. Nothing is weakened. As in RB-c, runs at 80 and 100 kPa may be shown as a diagnostic of what a return would need, labelled outside H2, and never counted as success. | Approved |
| DC2-05 | **What is reported per run.** The outcome and the binding blocker (entry q, landing timing, propellant, or other). Flown peak q. The protected landing reserve and the propellant left for the entry burn. Thrust-to-weight at minimum throttle at the dry and the gate mass (hover possible or not). The landing ignition time and the miss at the gate. | Approved |
| DC2-06 | **Stop rule.** The grid of DC2-02 is run once. If a case reaches the gate, its arrangement is proposed to the owner as the new landing-engine placeholder (and DC1-D1 is reconciled with it). If none does, the report says so with the binding blocker per case. No cases are added beyond the grid without approval. | Approved |
| DC2-07 | **Tests.** Engine model: thrust = N/9 × liftoff thrust, minimum = throttle_min × that, rejected outside 1 ≤ N ≤ 9 and 0 < throttle_min ≤ 1. Reference regression: the current values reproduce RB-c part 2's outcomes and peak q. Determinism. The grid driver's labels. | Approved |

## 3. Expected result, stated before running (to be checked, not assumed)

At the launch site the entry arrives at 135 to 158 kPa, far beyond H2. A landing-engine change is unlikely to close
that, so those cases are expected to stay blocked by entry q. Downrange is the real test: R2200_S500 run 1 misses H2
by 1.2 kPa, and a cheaper landing may free enough propellant for the entry burn. If DC-2 finds nothing there, the
landing engines alone cannot rescue the return, and the next decision is the owner's (RB-c section 5).

## 4. Deliverables

A driver (`python -m vtvl.dc2_engine_trade`), its tests, a report `docs/reports/DC2_LANDING_ENGINE_TRADE.md` with
every run, and a DECISIONS entry. The C++ only gains the engine count if the existing landing-fraction input cannot
express N/9 (it can: the fraction is already an input), so no C++ change is expected.
