# P21: Booster recovery trade study ("what would it take")

Status: **Approved** (2026-11-26). Analysis only. Nothing here changes a model, a baseline or an
approved value. Every result is labelled ANALYSIS and HYPOTHETICAL.

## Purpose

Phases 19 and 20 found that no recovery profile reaches the approach gate for the sized vehicle.
In every case the binding limit was the predicted peak dynamic pressure on the way down, against
the 99.3 t reserve. This study measures how far off the recovery is, so that the next decision
(re-size, re-stage, revisit the limit, or close recovery) is made from numbers.

## Profile and success criterion

- Downrange profile (Phase 20), the nominal site, the approved P20 values unless swept.
- A case is **feasible** only if, with the phase-gate aborts OFF (`--no-abort`, to measure the
  guided flight itself), the entry burn ends COMPLETE and the landing burn reaches the approach gate
  (GATE_REACHED, every criterion with a positive margin). Anything else is infeasible, with its
  reason.

## Studies

| ID | Swept | Values | Held |
| --- | --- | --- | --- |
| T1 | Return propellant at separation | bisection between 99.3 t and 700 t, to 5 t | q limit x entry fraction grid below |
| T1 grid | q limit | 60, 80, 100, 120 kPa | |
| T1 grid | entry engine fraction | 0.30, 0.50, 0.70 | |
| T2 | Separation speed along the ground track | -100, -200, -300, -400, -500 m/s | 99.3 t reserve; q limit 60 kPa; fraction 0.30 |

## Limits of the method (stated in every result)

1. **The ascent is NOT re-flown.** Extra propellant is added to the separation mass, and slower
   separations are applied to the separation velocity, with the position unchanged. A heavier
   booster or a slower separation would change the ascent and the payload margin (9.27 t). The
   results bound what recovery needs; they are not a vehicle design.
2. The site stays the nominal one (P20-01 from the nominal separation state), so T2 cases start
   with a miss the entry burn must correct.
3. Bisection assumes feasibility is monotone in the propellant. Both bracket ends are evaluated, and
   two check points above the threshold found (a quarter and half way to 700 t), because bisection
   alone can never observe a violation; a non-monotone result is reported, not hidden. If no value
   up to 700 t is feasible, the result says so.
4. The guidance is the approved P19/P20 guidance, not an optimum. A "no" here means no with this
   guidance.

## Outputs

`python -m vtvl.recovery_trade --out DIR` (generated, not committed): every evaluated case with
its outcome and reason, the T1 table (required propellant per q limit and fraction, or "none up to
700 t"), and the T2 table. The findings go into MATHEMATICAL_MODEL section 40 and DECISIONS.

## Cost

About 12 x 7 + 5 = ~90 runs of about 1 minute: about 45 to 90 minutes on 2 cores.

## Change during the run (2026-11-26)

The first run used bisection between 99.3 t and 700 t and reported "none up to 700 t" for every
combination. That result was **invalid and was not reported as a finding**: feasibility is not
monotone in the propellant. At 700 t the entry burn completed (for 100 and 120 kPa) but the booster
was then too heavy for the 10 % landing thrust (T/W 0.78). The method was replaced by a scan of
99.3, 150, 200, 250, 300, 350, 400 and 500 t, with the lower edge of the lowest feasible band refined
to 5 t by bisection, and every band reported.
