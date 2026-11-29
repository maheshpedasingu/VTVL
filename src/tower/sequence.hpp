// sequence.hpp - DC-1 increment 3: the tower state machine and the reset between two catches (DC1-10;
// docs/specs/DC1_TOWER_CAPTURE.md, approved 2026-11-29). Every value is an UNRESOLVED placeholder
// (config/tower/sequence.toml).
//
// States, one vehicle at a time:
//   ready -> arms_closing -> contact -> secured -> safed -> reset -> ready (for the next vehicle)
//   ready:        arms open (each within angle_tol of the open angle), both shock absorbers at rest
//                 (|z| <= stroke_tol, |z'| <= stroke_rate_tol), carriage at the catch height, no vehicle held;
//   arms_closing: from the first arm command of the capture;
//   contact:      from the first hardpoint contact;
//   secured:      the capture outcome is "captured" (CAP-1..CAP-8), at cut-off + settle_s;
//   safed:        the carriage lowers the vehicle onto the mount (carriage travel = the height of the vehicle's
//                 base above the mount, at lower_rate) and the vehicle is released (load transferred, release_s);
//   reset:        the arms open (the arm dynamics of tower.hpp, no vehicle, until the ready checks hold or
//                 reset_timeout_s), then the carriage returns to the catch height at raise_rate.
// Any capture outcome other than "captured" leaves the tower "not_ready" (a held, damaged or departed vehicle
// is not handled here): the sequence stops and the next vehicle is refused.
// The next vehicle arrives at the gate arrival_s after the first vehicle's run started; if the tower is not
// ready then it is refused (outcome "refused", the vehicle is not flown into the tower); otherwise its capture
// starts from the tower's state after the reset (arm angles and shock absorbers).
// Carriage lowering, release and raising are a kinematic timeline (no dynamics): placeholders, stated.
#pragma once

#include <string>
#include <vector>

#include "tower/capture.hpp"
#include "tower/tower.hpp"

namespace vtvl::tower {

struct SequenceValues {
    double mount_height_m{0.0};          // top of the launch mount the vehicle is lowered onto
    double lower_rate_m_s{1.0}, raise_rate_m_s{1.0};
    double release_s{30.0};
    double angle_tol_deg{0.1}, stroke_tol_m{0.001}, stroke_rate_tol_m_s{0.001};
    double reset_timeout_s{120.0};
    double arrival_s{3600.0};            // the second vehicle at its gate, from the start of the first run
};

struct VehicleCase {
    Interface v;
    Approach ap;
    Sensing se;
    ArmLogic arms;
    CaptureLimits lim;
    S gate{};                            // arm entries (TH0, Z0, ZD0, TH1, Z1, ZD1) are replaced by the tower's
    double duration_s{80.0};
};

struct StateEvent {
    std::string state;
    double t_s;                          // sequence time
};

struct SequenceRun {
    std::vector<StateEvent> events;      // every state entered, in order
    CaptureRun first, second;
    bool second_flown{false};
    std::string first_outcome, second_outcome;   // second: a capture outcome, or "refused" / "not_flown"
    double ready_again_s{-1.0};          // when the tower was ready for the second vehicle (-1: never)
    std::array<double, 2> reset_angle_err_deg{0.0, 0.0}, reset_stroke_m{0.0, 0.0};
    std::string summary;                 // "both_captured" or the first failure
};

[[nodiscard]] SequenceRun run_sequence(const Tower& tw, const VehicleCase& first, const VehicleCase& second, const SequenceValues& q,
                                       double dt_s);

}  // namespace vtvl::tower
