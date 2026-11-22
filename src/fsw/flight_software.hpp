// flight_software.hpp - the flight computer's top level (FSW-01).
//
// Inputs: a sensor packet and the clock, once per cycle. Outputs: the actuator
// command, a navigation telemetry frame and a control telemetry frame (both sent
// down for logging only; the simulation never feeds them back into the physics).
// With realistic sensors the navigation filter runs every cycle; with the ideal
// truth-copying sensor (test mode, FSW-02) it does not, and control uses the
// packet's truth fields instead.
//
// Programs:
//   OpenLoopHop       timed burn with optional gimbal/RCS test pulses (Phases 2-6a);
//                     uses only time and the propellant gauge.
//   AttitudeHoldHop   (Phase 6b) the same throttle schedule, with the attitude
//                     controller holding the vehicle upright, or at an optional
//                     attitude step (to measure the closed-loop response). This is
//                     a stand-in for guidance: it produces the set-point (CTL-04)
//                     that the controller follows.
//   GuidedHop         (Phase 6c) the hop guidance state machine (fsw/guidance.hpp):
//                     liftoff detection, vertical rise, pitch program, cutoff on the
//                     predicted apogee. Its transitions are returned as events.
#pragma once

#include <cmath>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include "fsw/attitude_control.hpp"
#include "fsw/guidance.hpp"
#include "fsw/navigation.hpp"
#include "fsw/open_loop_hop.hpp"
#include "interfaces/packets.hpp"

namespace vtvl::fsw {

enum class ProgramType { OpenLoopHop, AttitudeHoldHop, GuidedHop };

// Optional attitude step for AttitudeHoldHop: rotate the reference by angle_rad
// about the body axis `axis` (0 roll, 1 pitch, 2 yaw) while start <= t < end.
struct AttitudeStepParams {
    int axis{1};
    double angle_rad{0.0};
    double start_s{0.0};
    double end_s{0.0};
};

struct FlightSoftwareOptions {
    ProgramType type{ProgramType::OpenLoopHop};
    AttitudeStepParams step{};
    AttitudeControlConfig control{};
    GuidanceConfig guidance{};
};

struct FswOutput {
    interfaces::ActuatorCommand command;
    interfaces::NavTelemetry nav;
    ControlTelemetry control;
    AttitudeSetpoint setpoint;
    double predicted_apogee_m{-1.0};   // guided hop: < 0 when not computed this cycle
    std::vector<std::string> events;   // guided hop: transitions with their guards
};

class FlightSoftware {
public:
    FlightSoftware(const OpenLoopHopParams& program, const NavConfig& nav, FlightSoftwareOptions options = {})
        : program_(without_test_pulses(program, options.type)), nav_(nav), options_(options),
          controller_(options.control), guidance_(options.guidance) {}

    [[nodiscard]] FswOutput step(const interfaces::SensorPacket& packet) {
        FswOutput out;
        if (!packet.from_truth) {
            nav_.step(packet);
            out.nav = nav_.telemetry();
        }
        if (options_.type != ProgramType::GuidedHop) {
            out.command = program_.step(packet);
        }
        if (options_.type == ProgramType::OpenLoopHop) {
            return out;
        }

        AttitudeSetpoint sp;
        bool flying = false;
        if (options_.type == ProgramType::AttitudeHoldHop) {
            // Guidance stand-in: the set-point (CTL-04).
            sp.throttle = out.command.throttle;
            sp.q_LB_ref = fsw_upright_attitude();
            const auto& st = options_.step;
            if (packet.t_s >= st.start_s && packet.t_s < st.end_s && st.angle_rad != 0.0) {
                core::Vec3 axis{};
                (st.axis == 0 ? axis.x : st.axis == 1 ? axis.y : axis.z) = 1.0;
                sp.q_LB_ref = sp.q_LB_ref * core::from_axis_angle(axis, st.angle_rad);
            }
            flying = out.command.phase == interfaces::FlightPhase::Burn ||
                     out.command.phase == interfaces::FlightPhase::Coast;
        } else {
            // Guided hop: guidance sees the estimate (or truth in flagged test mode).
            GuidanceInput gi;
            gi.t_s = packet.t_s;
            gi.usable_propellant_kg = packet.propellant_kg;
            gi.leg_contact = packet.leg_contact;
            if (packet.from_truth) {
                gi.valid = packet.valid;
                gi.r_L = packet.r_L;
                gi.v_L = packet.v_L;
                gi.q_LB = packet.q_LB;
            } else {
                gi.valid = packet.valid && out.nav.valid;
                gi.r_L = out.nav.r_L;
                gi.v_L = out.nav.v_L;
                gi.q_LB = out.nav.q_LB;
            }
            GuidanceOutput g = guidance_.step(gi);
            out.command = {};
            out.command.phase = g.phase;
            out.command.throttle = g.throttle;
            sp.throttle = g.throttle;
            sp.q_LB_ref = g.q_LB_ref;
            sp.w_B_ref = g.w_B_ref;
            flying = g.attitude_control;
            out.predicted_apogee_m = g.predicted_apogee_m;
            out.events = std::move(g.events);
        }

        // What control needs, from navigation (or from truth in test mode).
        AttitudeEstimate est;
        bool have_estimate = false;
        if (packet.from_truth) {
            est.q_LB = packet.q_LB;
            est.w_B = packet.w_B;
            est.specific_force_x_m_s2 = packet.specific_force_B.x;
            have_estimate = packet.valid;
        } else if (out.nav.valid && packet.imu.dt_s > 0.0) {
            const double dt = packet.imu.dt_s;
            const double f_raw = packet.imu.delta_v_B.x / dt;
            est.q_LB = out.nav.q_LB;
            est.w_B = (1.0 / dt) * packet.imu.delta_theta_B - out.nav.gyro_bias_B;
            est.specific_force_x_m_s2 =
                f_raw - out.nav.accel_bias_B.x - out.nav.accel_axial_coupling.x * f_raw;
            have_estimate = true;
        }
        est.usable_propellant_kg = packet.propellant_kg;
        sp.engaged = flying && have_estimate;
        // Thrust is expected while commanded, and through the tail-off after a cutoff
        // (the throttle slews down at a known rate, then decays with the lag).
        if (sp.throttle > 0.0) {
            last_throttle_ = sp.throttle;
            cutoff_t_ = -1.0;
        } else if (last_throttle_ > 0.0 && cutoff_t_ < 0.0) {
            cutoff_t_ = packet.t_s;
        }
        const auto& cc = options_.control;
        const double tailoff = cc.throttle_slew_rate_per_s > 0.0
                                   ? last_throttle_ / cc.throttle_slew_rate_per_s + 5.0 * cc.throttle_time_constant_s
                                   : 0.0;
        sp.thrust_expected = sp.throttle > 0.0 || (cutoff_t_ >= 0.0 && packet.t_s - cutoff_t_ < tailoff);
        out.setpoint = sp;

        const AllocationOutput a = controller_.step(sp, est);
        out.command.gimbal_pitch_rad = a.gimbal_pitch_rad;
        out.command.gimbal_yaw_rad = a.gimbal_yaw_rad;
        out.command.rcs_roll_on_time_s = a.rcs_roll_on_time_s;
        out.control = controller_.telemetry();
        return out;
    }

private:
    // In closed loop the controller owns the gimbal and RCS: the open-loop
    // program supplies only the throttle schedule and the phase.
    static OpenLoopHopParams without_test_pulses(OpenLoopHopParams p, ProgramType type) {
        if (type == ProgramType::AttitudeHoldHop) {
            p.gimbal_pitch_rad = p.gimbal_yaw_rad = 0.0;
            p.rcs_on_time_s = 0.0;
        }
        return p;
    }

    OpenLoopHop program_;
    Navigator nav_;
    FlightSoftwareOptions options_;
    AttitudeController controller_;
    HopGuidance guidance_;
    double last_throttle_{0.0};
    double cutoff_t_{-1.0};
};

}  // namespace vtvl::fsw
