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
//                     a stand-in for guidance until Phase 6c: it produces the
//                     set-point (CTL-04) that the controller follows.
#pragma once

#include <cmath>
#include <numbers>

#include "fsw/attitude_control.hpp"
#include "fsw/navigation.hpp"
#include "fsw/open_loop_hop.hpp"
#include "interfaces/packets.hpp"

namespace vtvl::fsw {

enum class ProgramType { OpenLoopHop, AttitudeHoldHop };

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
};

struct FswOutput {
    interfaces::ActuatorCommand command;
    interfaces::NavTelemetry nav;
    ControlTelemetry control;
    AttitudeSetpoint setpoint;
};

// Upright: body x along local up (z). Same convention as world::upright_attitude(),
// restated here because the flight software does not include world code.
[[nodiscard]] inline core::Quaternion fsw_upright_attitude() {
    return core::from_axis_angle(core::Vec3{0.0, 1.0, 0.0}, -std::numbers::pi / 2.0);
}

class FlightSoftware {
public:
    FlightSoftware(const OpenLoopHopParams& program, const NavConfig& nav, FlightSoftwareOptions options = {})
        : program_(without_test_pulses(program, options.type)), nav_(nav), options_(options),
          controller_(options.control) {}

    [[nodiscard]] FswOutput step(const interfaces::SensorPacket& packet) {
        FswOutput out;
        if (!packet.from_truth) {
            nav_.step(packet);
            out.nav = nav_.telemetry();
        }
        out.command = program_.step(packet);
        if (options_.type == ProgramType::OpenLoopHop) {
            return out;
        }

        // Guidance stand-in: the set-point (CTL-04).
        AttitudeSetpoint sp;
        sp.throttle = out.command.throttle;
        sp.q_LB_ref = fsw_upright_attitude();
        const auto& st = options_.step;
        if (packet.t_s >= st.start_s && packet.t_s < st.end_s && st.angle_rad != 0.0) {
            core::Vec3 axis{};
            (st.axis == 0 ? axis.x : st.axis == 1 ? axis.y : axis.z) = 1.0;
            sp.q_LB_ref = sp.q_LB_ref * core::from_axis_angle(axis, st.angle_rad);
        }
        const bool flying = out.command.phase == interfaces::FlightPhase::Burn ||
                            out.command.phase == interfaces::FlightPhase::Coast;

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
};

}  // namespace vtvl::fsw
