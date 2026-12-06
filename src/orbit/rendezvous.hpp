// rendezvous.hpp - DC-4b: the tanker's rendezvous with the waiting spacecraft (docs/specs/DC4_ORBITAL_REFUELLING.md,
// DC4-04; approved 2026-11-29; placeholders chosen by the owner 2026-12-02: "170 km, half-orbit steps").
// ANALYSIS, HYPOTHETICAL VEHICLES (E3). Point masses, impulsive burns, J2 gravity (the existing propagator), no drag,
// no navigation or execution errors; the spacecraft (the target) is passive. Every value is UNRESOLVED.
//
// The sequence, from the tanker's insertion (both states at t = 0, ECI):
//   1. lower:   a Hohmann transfer down to the phasing orbit (burn "lower 1" along -v at the current radius; a half
//               transfer period later "lower 2" sets the local circular velocity in the orbit plane: horizontal, with
//               v^2 / r equal to the local radial gravity, J2 included);
//   2. phase:   coast in the phasing orbit; the wait is solved (Newton on the propagated states, with the drift rate
//               measured over one day) so that, after
//   3. raise:   a Hohmann transfer back up to the target's radius ("raise 1", then "raise 2" to the local circular
//               velocity), the tanker arrives at the hold point's angle: hold_distance behind the target;
//   4. to hold: an HCW two-impulse transfer of transfer_orbits target periods to the hold point (0, -hold_distance, 0)
//               in the target's LVLH frame (x radial out, y along the velocity, z along the orbit normal), the first
//               impulse corrected by Newton on the propagated states, the second stopping the relative motion;
//   5. hold:    hold_orbits target periods (the relative motion drifts under J2). The relative orbit-plane offset left
//               by the phasing (the two altitudes regress at different J2 rates) is removed in the hold by an out-of-
//               plane impulse ("plane") at the first relative node; the hold then ends at the next zero of the residual
//               cross-track offset at or after hold_orbits (within half an orbit);
//   6. close:   an HCW two-impulse closing of closing_orbits periods to contact (relative position 0), corrected the
//               same way; the second impulse stops the relative motion at contact. As point masses, the braking impulse
//               is applied at the moment of contact (an idealisation of DC4-04's two-impulse closing): the speed just
//               before it is reported as approach_speed.
//   6'. with Plan::standoff > 0 (FA, docs/specs/DC4B_FINAL_APPROACH.md): the closing ends at rest at the standoff, then
//       the pulsed straight-line approach reaches contact at approach_speed, not braked.
// Half-orbit legs cannot move the cross-track position (z(T) = -z0 whatever the impulse): their first impulse stops
// the cross-track drift instead, which is why the hold removes the plane offset and the closing starts at a node.
// Propellant: each burn m1 = m0 exp(-|dv| / (g0 isp)).
// Docking criteria (DC4-04, UNRESOLVED): at contact, relative speed <= 0.10 m/s, lateral offset (the relative position
// across the approach direction) <= 0.20 m, misalignment <= 2 deg (attitude assumed held: reported as 0, not computed).
#pragma once

#include <string>
#include <vector>

#include "core/vec3.hpp"
#include "orbit/elements.hpp"
#include "orbit/propagator.hpp"

namespace vtvl::orbit::rendezvous {

struct Plan {
    double phasing_altitude{170e3};    // m above the equatorial radius (UNRESOLVED; owner 2026-12-02)
    double hold_distance{1000.0};      // m behind the target (DC4-04)
    double transfer_orbits{0.5};       // HCW transfer to the hold point, target periods (owner 2026-12-02)
    double hold_orbits{1.0};
    double closing_orbits{0.5};
    double isp{375.0};                 // s (the spacecraft engines' vacuum Isp; the tanker is the same vehicle)
    double max_wait_days{20.0};        // the phasing wait searched up to this
    double min_wait_s{0.0};            // the wait is the first solution at or after this (selects the branch: one lap later)
    double tol_position{1e-3};         // m, the Newton targeting tolerance on the propagated relative position
    int max_newton{20};
    // DC-4b final approach (docs/specs/DC4B_FINAL_APPROACH.md, FA-01/02; UNRESOLVED; standoff 0 = off, as DC-4b):
    // the closing ends at rest at (0, -standoff, 0); then a pulsed straight-line approach along +V-bar at
    // approach_speed, a pulse every pulse_s, each aiming at the next waypoint on the line; contact at speed.
    double standoff{0.0};              // m
    double approach_speed{0.05};       // m/s
    double pulse_s{10.0};              // s
    // DC-4b targeted raise (docs/specs/DC4B_TARGETED_RAISE.md, TR-A1; off by default): the phasing wait and the
    // raise-1 magnitude solved together so the tanker's apsis after the raise is on the hold point (arrival time
    // free); raise 2 the local circular speed; the transfer to the hold point kept as the clean-up.
    bool targeted_raise{false};
    double target_drag_bc{0.0};        // DRAG-04 (sensitivity): the target's own ballistic coefficient [kg/m^2] when
                                       // the model has drag; 0: the model's (the tanker's) for both, as DRAG-01
    void validate() const;
};

struct Docking {                       // DC4-04 (UNRESOLVED)
    double max_speed{0.10};
    double max_lateral{0.20};
    double max_misalignment_deg{2.0};
};

struct Burn {
    std::string name;
    double t{0.0};                     // s from the tanker's insertion
    core::Vec3 dv;                     // ECI
    double mass_before{0.0};
    double mass_after{0.0};
};

struct Result {
    bool ok{false};
    std::string reason;
    std::vector<Burn> burns;
    double wait_s{0.0};                // the phasing coast
    double t_hold{0.0};                // arrival at the hold point
    double hold_s{0.0};                // the hold as flown: hold_orbits, then to the next relative node (cross-track 0)
    double t_contact{0.0};
    core::Vec3 arrival_lvlh;           // relative position after "raise 2" (target LVLH), before the HCW transfer
    double arrival_node_difference_deg{0.0};   // the tanker's ascending node minus the target's, after "raise 2"
    double arrival_inclination_difference_deg{0.0};
    core::Vec3 hold_error_lvlh;        // relative position at the hold arrival minus the hold point
    core::Vec3 contact_position_lvlh;  // relative position at contact (target LVLH)
    core::Vec3 contact_velocity_lvlh;  // relative velocity after the last impulse (target LVLH, rotating)
    double contact_speed{0.0};         // after the last impulse (DC4-04's criterion, point masses)
    double approach_speed{0.0};        // just before it: the two-impulse closing brakes AT contact (an idealisation);
                                       // with the final approach, the speed at contact (not braked)
    bool final_approach{false};        // FA: the pulsed approach was flown
    double approach_s{0.0};            // its duration, the standoff to contact
    double approach_dv{0.0};           // its pulses' dv
    int approach_pulses{0};
    double approach_max_lateral{0.0};  // the largest radial / cross-track offset at the pulses and between them
    double lateral_offset{0.0};
    double misalignment_deg{0.0};      // not modelled (attitude held)
    bool docking_ok{false};
    double dv_total{0.0};
    double propellant{0.0};
    double mass_end{0.0};
    State tanker_end{}, target_end{};
    long newton_iterations{0};
    bool targeted_raise{false};        // TR: flown
    double raise_correction{0.0};      // |raise 1 - the Hohmann impulse at the solved wait| [m/s]
    double raise_wait_change_s{0.0};   // the wait's change from the Hohmann solve [s]
    int raise_iterations{0};
};

// LVLH frame of the target (x radial, y along-track completing the triad, z orbit normal): relative position and
// rotating-frame relative velocity of `chaser` with respect to `target`.
void relative_lvlh(const State& target, const State& chaser, core::Vec3& pos, core::Vec3& vel);

// The HCW two-impulse first impulse (in LVLH) that takes relative state (p0, v0) to p1 in time T at mean motion n.
[[nodiscard]] core::Vec3 hcw_first_impulse(const core::Vec3& p0, const core::Vec3& v0, const core::Vec3& p1, double n, double T);

[[nodiscard]] Result fly(const State& target0, const State& tanker0, double tanker_mass, const Plan& plan, const Docking& dock,
                         const GravityModel& g, const IntegrationOptions& opt);

}  // namespace vtvl::orbit::rendezvous
