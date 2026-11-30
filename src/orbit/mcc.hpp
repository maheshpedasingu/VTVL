// mcc.hpp - mid-course corrections of the lunar free return (DC-5c; docs/specs/DC5_LUNAR_MISSION_FLOWN.md,
// DC5-04 to DC5-06).
//
// ANALYSIS, HYPOTHETICAL VEHICLE (E3): impulsive corrections on true states, 3-DoF, gravity as given (G3).
//
// evaluate(): the outcome of a coasting state at an epoch. Before the perilune it is freereturn::analyse (the same
// sampling, events and entry search). After the perilune (analyse would wait for a perilune that has passed) the
// same return branch is used on its own: the vacuum perigee of the return and the first downward crossing of the
// entry interface, located by the same root finder.
//
// solve(): the smallest dv (minimum norm, Gauss-Newton with central differences) that meets the REQUIREMENTS from
// a given (estimated) state:
//   before the perilune: perilune altitude and entry angle (2 conditions);
//   after the perilune:  entry angle (1 condition).
// The design's third condition, the perilune in the Moon's plane, is a convention of the design and not a
// requirement; it is not targeted (DC-5c report, section 2).
// With spec.site_given (DC-6a), before or after the perilune: the entry angle and the site's along- and
// cross-track position (3 conditions: the step is then exact); the perilune altitude becomes an outcome. While the trajectory misses the entry interface, the
// entry angle is replaced by the vacuum perigee radius that gives it (freereturn stage 2), then refined.
#pragma once

#include <string>

#include "orbit/freereturn.hpp"
#include "orbit/propagator.hpp"

namespace vtvl::orbit::mcc {

struct Outcome {
    bool ok{false};
    std::string error;
    bool perilune_found{false};
    double perilune_t{0}, perilune_altitude{0}, perilune_out_of_plane{0}, perilune_energy{0};
    double return_perigee_radius{0};
    double entry_tdb_s{0};   // epoch + entry_t
    bool entry_reached{false};
    double entry_t{0}, entry_speed{0}, entry_fpa_deg{0};
    State entry_state{};
};

// `spec` supplies the gravity (its ephemerides), the targets and the entry altitude; `epoch_tdb_s` is the time of s.
[[nodiscard]] Outcome evaluate(const State& s, double epoch_tdb_s, const freereturn::Spec& spec, bool before_perilune);

struct Correction {
    bool converged{false};
    std::string message;
    int iterations{0};
    bool used_aim{false};
    core::Vec3 dv{};
    Outcome predicted;   // from the given state with dv applied
};

struct Tolerances {        // numerical, far below the effect of the navigation errors (DC-5c report)
    double altitude_m{1.0};
    double fpa_deg{1e-5};
    double site_m{10.0};   // along- and cross-track (DC-6a)
    double fd_mps{1e-4};   // central-difference step
};

// A first guess for when the uncorrected trajectory cannot be evaluated (for example it hits the Moon or does not
// return): the dv that brings the spacecraft to the position `r` of the nominal trajectory at `t_tdb_s` (Newton on
// the three position components, propagation only, so always evaluable). The requirements are then targeted from
// there. Not used when the uncorrected trajectory can be evaluated, so the minimum-norm correction is kept.
struct Aim {
    bool given{false};
    double t_tdb_s{0};
    core::Vec3 r{};
};

[[nodiscard]] Correction solve(const State& s, double epoch_tdb_s, const freereturn::Spec& spec, bool before_perilune,
                               const Tolerances& tol = {}, const Aim& aim = {});

}  // namespace vtvl::orbit::mcc
