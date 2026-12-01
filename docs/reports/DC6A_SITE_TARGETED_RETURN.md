# DC-6a: the site-targeted lunar return (report)

**ANALYSIS, HYPOTHETICAL VEHICLE (E3).** Specification `docs/specs/DC6_SPACECRAFT_ENTRY_TO_CATCH.md` (DC6-02 option
B, DC6-03 as amended by DC6-03-A1), approved 2026-11-30. True states, 3-DoF, G3. The tower is at the pad, 28.5° N,
at a placeholder longitude swept from 0° to 345°. The 3,000 km downrange target, every error value and the 50 m/s
allowance are UNRESOLVED placeholders. Linux GCC 13 and Windows MSVC, 2026-11-30.

## 1. Answer

**Amendment DC4-06-A1 (2026-12-01).** The owner raised the mid-course allowance from 50 to 200 m/s at 375 s
(UNRESOLVED). Under it, the official campaigns pass **200 of 200** at each longitude: the allowance is a
criterion only, every correction is flown in full, and the re-count changes no flight. The runs that needed more than
50 m/s still end with the tower 1,500 to 7,400 km out of place along the track, beyond the entry guidance's reach;
DC-6b counts them as misses (end to end 186, 185 and 187 of 200; see the DC-6b report). The results below are the
first count, under 50 m/s.

1. **Error-free, every tower longitude is reachable.** For all 24 longitudes, a site-targeted return converges
   inside the entry corridor, with an unbound perilune of 129 to 273 km, and the tower exactly 3,000 km down the
   entry track (within 1 m, and within 5 cm sideways). It flies as a finite burn.
   - Timing: launch on 27 January 2027 (node b), injection revolution 1 to 15.
   - Injection: 3,167.8 to 3,169.3 m/s as a finite burn, 16 to 18 m/s more than DC-5's untargeted return.
2. **Dispersed, under the adopted strategy, 185, 184 and 187 of 200 runs** at 0°, 330° and 225° pass every DC-5
   criterion with the tower within the entry guidance's reach. The strategy (DC6-03-A1) has the corrections keep
   the tower on the entry track, the entry angle, and the nominal return's own perilune altitude; the along-track
   position is left to the guidance.
   - Every failure is over the 50 m/s allowance: corrections mean 30 to 32, 99th percentile 177 to 183, max 183 to
     187 m/s. Propellant at entry is at least 8.57 t, against the 3.3 t reserve.
   - Perilune 143 to 3,480 km (no lunar impacts). The tower stays within 2.6 km of the track, and the median run
     puts it 3,000 km down it.
   - 599 of 600 MCC-1 solves converged.
3. **First result, under DC6-03 as first approved** (every correction aimed at the full site): 170, 175 and 170 of
   200, including two runs through the Moon. Kept for the record (section 4).
4. **Still open for the owner:** the 50 m/s allowance (section 5).

## 2. Fundamental issues found and how DC-6a met them

- **The untargeted DC-5 return enters 17,269 km from the tower** (spec issue 1). A January map of 480 untargeted
  designs found 39 whose entry track crosses 28.5° N within the guidance's reach. All were node b, entering
  northbound at 15 to 22° N, around 1 to 2 and 27 to 29 January. The crossing longitude moves about 46° for each
  3 h of injection time, so every longitude is reachable.
- **Reach of the Phase 16 entry guidance at 11 km/s, measured** (`guided --cross`):
  - downrange: 1,500 to 5,000 km (misses of 0.5 to 31 km);
  - sideways: up to about 300 km (miss ≤ 1 km at 300 km off the track; 160 to 290 km misses at 500 km).

## 3. Method

- **Site-targeted design** (`freereturn ... --site LAT LON DOWNRANGE_KM`): a final stage replaces the perilune
  conditions with the entry angle, the along-track position and the cross-track position. The targets move by
  continuation, in steps of 200 km or less.
- **Finite burn** (`tliburn --site`), and **corrections** (`mcc --site --site-cross-only --perilune M`: the
  cross-track position, the entry angle and, before the perilune, the nominal perilune altitude).
- **Sweep** (`python -m vtvl.dc6a_sweep`): 48 real-state candidates (launch 27 to 29 January, node b, revolutions 1
  to 16, as DC-5a). For each longitude, the three nearest are site-targeted, and the lowest dv that passes is kept.
- **Campaign** (`python -m vtvl.dc6a_campaign`): DC-5c's run machinery with the adopted corrections. The errors,
  the MCC-1 + 6 h schedule, the skip threshold, the allowance and the criteria are DC-5c's.
- **DC-5c is unchanged:** its committed runs reproduce bit for bit (checked after every change). The corrector
  keeps its closed-form steps for one and two conditions, and uses Gaussian elimination only for three.

### The sweep (error-free)

| tower lon (deg) | liftoff UTC | rev | TLI UTC | dv impulsive (m/s) | dv finite (m/s) | perilune (km) | propellant at entry (t) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0 | 2027-01-27 21:01:23 | 13 | 2027-01-28 16:11:51 | 3167.66 | 3168.84 | 223 | 11.89 |
| 15 | 2027-01-27 20:58:45 | 12 | 2027-01-28 14:40:49 | 3167.66 | 3168.84 | 267 | 11.89 |
| 30 | 2027-01-27 20:58:45 | 12 | 2027-01-28 14:40:49 | 3167.36 | 3168.55 | 188 | 11.89 |
| 45 | 2027-01-27 20:56:09 | 11 | 2027-01-28 13:09:49 | 3167.32 | 3168.51 | 232 | 11.89 |
| 60 | 2027-01-27 20:56:09 | 11 | 2027-01-28 13:09:49 | 3167.19 | 3168.37 | 154 | 11.90 |
| 75 | 2027-01-27 20:53:36 | 10 | 2027-01-28 11:38:51 | 3167.11 | 3168.29 | 197 | 11.90 |
| 90 | 2027-01-27 20:51:04 | 9 | 2027-01-28 10:07:55 | 3167.05 | 3168.24 | 242 | 11.90 |
| 105 | 2027-01-27 20:51:04 | 9 | 2027-01-28 10:07:55 | 3167.00 | 3168.19 | 164 | 11.90 |
| 120 | 2027-01-27 20:48:35 | 8 | 2027-01-28 08:37:01 | 3166.91 | 3168.09 | 207 | 11.90 |
| 135 | 2027-01-27 20:46:07 | 7 | 2027-01-28 07:06:08 | 3166.84 | 3168.03 | 252 | 11.90 |
| 150 | 2027-01-27 20:46:07 | 7 | 2027-01-28 07:06:08 | 3166.86 | 3168.05 | 173 | 11.90 |
| 165 | 2027-01-27 20:43:41 | 6 | 2027-01-28 05:35:17 | 3166.75 | 3167.94 | 217 | 11.90 |
| 180 | 2027-01-27 20:41:16 | 5 | 2027-01-28 04:04:27 | 3166.68 | 3167.86 | 262 | 11.90 |
| 195 | 2027-01-27 20:41:16 | 5 | 2027-01-28 04:04:27 | 3166.76 | 3167.95 | 184 | 11.90 |
| 210 | 2027-01-27 20:38:53 | 4 | 2027-01-28 02:33:38 | 3166.64 | 3167.83 | 228 | 11.91 |
| 225 | 2027-01-27 20:36:31 | 3 | 2027-01-28 01:02:51 | 3166.56 | 3167.75 | 273 | 11.91 |
| 240 | 2027-01-27 20:36:31 | 3 | 2027-01-28 01:02:51 | 3166.70 | 3167.89 | 194 | 11.90 |
| 255 | 2027-01-27 20:34:10 | 2 | 2027-01-27 23:32:05 | 3166.58 | 3167.78 | 239 | 11.91 |
| 270 | 2027-01-27 20:34:10 | 2 | 2027-01-27 23:32:05 | 3166.84 | 3168.03 | 161 | 11.90 |
| 285 | 2027-01-27 20:31:50 | 1 | 2027-01-27 22:01:20 | 3166.69 | 3167.89 | 205 | 11.90 |
| 300 | 2027-01-27 20:31:50 | 1 | 2027-01-27 22:01:20 | 3167.06 | 3168.26 | 129 | 11.90 |
| 315 | 2027-01-27 21:06:46 | 15 | 2027-01-28 19:14:04 | 3168.07 | 3169.25 | 214 | 11.88 |
| 330 | 2027-01-27 21:04:03 | 14 | 2027-01-28 17:42:56 | 3168.10 | 3169.28 | 258 | 11.88 |
| 345 | 2027-01-27 21:04:03 | 14 | 2027-01-28 17:42:56 | 3167.68 | 3168.86 | 179 | 11.89 |


## 4. Correction strategies at 0° (same 200 error draws)

Row A is the result under DC6-03 as first approved. The others were run as SENSITIVITIES for the owner's
decision, labelled in their outputs. Row D was run with the perilune held at the 250 km default (see the defect
below).

| strategy | DC-5 criteria pass | tower within guidance reach | both | corrections: mean / 99th percentile / max (m/s) |
| --- | --- | --- | --- | --- |
| **A: every correction aimed at the site (DC6-03, approved)** | 170 | 200 | **170** | 33.3 / 175.8 / 245.5 |
| B: MCC-1 as DC-5c, MCC-2 and MCC-3 at the site | 68 | — | ≤ 68 | 60.9 / 126.1 / 128.3 |
| C: no correction aimed at the site (DC-5c's) | 200 | 77 | **77** | 15.8 / 41.7 / 45.3 |
| D: cross-track only, perilune altitude kept before the perilune (250 km) | 185 | 186 | **185** | 31.0 / 179.8 / 183.6 |

- **C:** the tower always ends within the downrange reach (2,548 to 4,820 km), but up to 1,367 km to the side
  (median 340 km), beyond the 300 km the guidance reaches in 123 runs.
- **A:** pays for exact timing, and lets the perilune drift (it went through the Moon twice).
- **D:** frees the timing, keeps the perilune safe, and leaves the tower within 2.6 km of the track.

**Adopted (2026-11-30, DC6-03-A1): D, with each nominal return's own perilune.** The official campaigns:

| tower longitude | pass both | failures (all over the allowance) | corrections: mean / 99th percentile / max (m/s) | lowest propellant at entry |
| --- | --- | --- | --- | --- |
| 0° | 185 of 200 | 15 | 31.1 / 181.5 / 185.9 | 8.60 t |
| 330° | 184 of 200 | 16 | 31.9 / 182.8 / 187.1 | 8.57 t |
| 225° | 187 of 200 | 13 | 30.3 / 177.0 / 183.3 | 8.66 t |

**Defect found by the first official run and fixed.** D's MCC-1 first held the perilune at the design's 250 km
default instead of each return's own nominal value (223 km at 0°, 258 km at 330°, 273 km at 225°). At 225° that
cost 145 non-converged MCC-1 solves and only 157 of 200. Each nominal perilune is now passed to the corrections
(`mcc --perilune`). The table above is after the fix.

**Report defect, fixed.** The first version of this report sent on 2026-11-30 lost its sections 1 to 3 to a shell
redirection error. It was rewritten whole with the adopted result.

In every strategy the failures are over the allowance. The propellant would cover them: at least 8.6 t at entry
in D, against the 3.3 t reserve. But DC-6c's landing burn still has to be budgeted from what is left.

## 5. Owner decisions

1. The correction strategy: **D adopted** (2026-11-30, DC6-03-A1).
2. The allowance (DC4-06): **raised to 200 m/s** (DC4-06-A1, 2026-12-01). DC-6a: 200 of 200 at each longitude.

## 6. Verification

- **C++:** `test_dc6_site.cpp`:
  - the site geometry against known cases;
  - given a site where the design already puts it, the site stage leaves the dv unchanged (measured |ddv| below
    1e-6 m/s);
  - a site-aimed correction meets the three conditions.
- **Python:** `test_dc6a.py`:
  - the track crossing against two constructed cases;
  - constants and labels;
  - one longitude from launch to the site.
- **Windows MSVC (2026-11-30, owner's first run):** the C++ library and tests built, and all 20 DC-4 to DC-6 C++
  tests passed. The command-line program failed to compile: `vtvl_orbit.cpp` used `std::numbers::pi` without
  `#include <numbers>` (GCC had included it through another header). The include was added; the Python
  cross-checks had been refused by the stale-program guard until the rebuild.
- **Windows MSVC (2026-11-30, owner's run after the fix):** the build was clean and the tests passed; the owner
  committed DC-6a as `8fa45bf`.
- **Linux GCC 13 (2026-11-30):**
  - pytest fast: 402 passed, 2 skipped;
  - ctest: 3/3.
- **Campaign time:** about 9 minutes per 200 runs on 2 cores.
