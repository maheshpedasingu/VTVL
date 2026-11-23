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

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iterator>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

#include "fsw/attitude_control.hpp"
#include "fsw/fault_monitor.hpp"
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
    FaultMonitorConfig monitor{};  // Phase 8c (guided hop only)
    // Phase 9c (FM-11): accept test commands (fault injection inside the flight
    // software). Off unless the scenario turns it on; compiled out of a flight build.
    bool test_mode{false};
    double gnss_sigma_h_m{1.0}, gnss_sigma_v_m{2.0}, gnss_sigma_vel_m_s{0.1};  // reset after divergence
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
          controller_(options.control), guidance_(options.guidance), monitor_(options.monitor) {
        monitoring_ = options_.type == ProgramType::GuidedHop && monitor_.enabled();
        nav_.set_bridge_imu_gaps(monitoring_);
    }

    // A test command (FM-11): applied only in test mode, never in a flight build;
    // returns the events it caused (accepted or refused, always logged).
    [[nodiscard]] std::vector<std::string> test_command(const interfaces::TestCommand& c) {
#ifdef VTVL_FLIGHT_BUILD
        (void)c;
        return {"test_command_refused: flight build (test commands are compiled out)"};
#else
        if (!options_.test_mode) {
            return {"test_command_refused: test mode is off"};
        }
        if (c.kind != interfaces::TestCommandKind::CorruptNavigation) {
            return {"test_command_refused: unknown test command"};
        }
        if (!nav_.initialised()) {
            return {"test_command_refused: navigation not initialised"};
        }
        nav_.corrupt_for_test(c.dr, c.dv);
        return {"fault_injection: navigation estimate corrupted (test command)"};
#endif
    }

    // One cycle. Link checks first (Phase 9a, FM-07), then the programs; every
    // command leaves numbered and tagged with the packet it answers.
    [[nodiscard]] FswOutput step(const interfaces::SensorPacket& packet_in) {
        FswOutput out;
        if (!check_link(packet_in, out.events)) {
            // Duplicate or out-of-order packet: discarded, nothing runs; the last command
            // is repeated (same sequence number), so the actuators simply hold it.
            out.command = last_command_;
            return out;
        }
        FswOutput inner = run(packet_in);
        out.events.insert(out.events.end(), std::make_move_iterator(inner.events.begin()),
                          std::make_move_iterator(inner.events.end()));
        inner.events = std::move(out.events);
        inner.command.seq = ++command_seq_;
        inner.command.sensor_seq = packet_in.seq;
        last_command_ = inner.command;
        history_[command_seq_ % kCommandHistory] = inner.command;
        return inner;
    }

private:
    // Link checks (FM-07). A packet without link data (seq 0, e.g. a unit test calling
    // step directly) is accepted as it is. Returns false for a packet to discard.
    bool check_link(const interfaces::SensorPacket& p, std::vector<std::string>& events) {
        char buf[160];
        if (p.seq != 0) {
            if (last_sensor_seq_ != 0 && p.seq <= last_sensor_seq_) {
                if (monitoring_) {
                    std::snprintf(buf, sizeof buf,
                                  "fault_detected: link_order: sensor packet %llu after %llu (duplicate or out of "
                                  "order)",
                                  static_cast<unsigned long long>(p.seq),
                                  static_cast<unsigned long long>(last_sensor_seq_));
                    events.emplace_back(buf);
                    events.emplace_back("fault_response: packet discarded, last command held");
                }
                return false;
            }
            if (last_sensor_seq_ != 0 && p.seq > last_sensor_seq_ + 1 && monitoring_) {
                std::snprintf(buf, sizeof buf, "fault_detected: link_loss: %llu sensor packets lost before %llu",
                              static_cast<unsigned long long>(p.seq - last_sensor_seq_ - 1),
                              static_cast<unsigned long long>(p.seq));
                events.emplace_back(buf);
                link_gap_reported_ = true;  // the IMU gap that follows is explained already
            }
            last_sensor_seq_ = p.seq;
        }
        // Command latency: the actuators report the last command they applied. Applied
        // at once, it is the last one sent; behind for several cycles, commands are late.
        if (monitoring_ && command_seq_ > 0 && p.applied_command_seq != 0) {
            const std::uint64_t lag = command_seq_ > p.applied_command_seq ? command_seq_ - p.applied_command_seq : 0;
            command_lag_ = lag;
            latency_streak_ = lag >= 1 ? latency_streak_ + 1 : 0;
            if (latency_streak_ >= options_.monitor.command_latency_cycles && !latency_reported_) {
                latency_reported_ = true;
                std::snprintf(buf, sizeof buf,
                              "fault_detected: command_latency: actuators %llu command(s) behind (about %.3f s) for %d "
                              "cycles",
                              static_cast<unsigned long long>(lag),
                              static_cast<double>(lag) * options_.monitor.fsw_period_s, latency_streak_);
                events.emplace_back(buf);
                events.emplace_back("fault_response: none available (the delay is in the command path)");
            } else if (latency_reported_ && lag == 0) {
                latency_reported_ = false;
                events.emplace_back("fault_cleared: command_latency: actuators up to date");
            }
        }
        return true;
    }

    // The programs, on a packet that passed the link checks.
    [[nodiscard]] FswOutput run(const interfaces::SensorPacket& packet_in) {
        FswOutput out;
        interfaces::SensorPacket packet = packet_in;
        if (monitoring_) {
            monitor_.screen_packet(packet, out.events);
        }
        if (!packet.from_truth) {
            nav_.step(packet);
            if (monitoring_ && nav_.initialised()) {
                respond_navigation(packet, out.events);
            }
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
            if (monitoring_) {
                MonitorInputs li;
                li.nav_valid = packet.from_truth ? packet.valid : out.nav.valid;
                const double z = packet.from_truth ? packet.r_L.z : out.nav.r_L.z;
                li.foot_height_m = guidance_.foot_height(z, packet.propellant_kg);
                if (monitor_.check_leg_switch(packet.leg_contact, li, out.events)) {
                    if (!leg_response_logged_) {
                        leg_response_logged_ = true;
                        out.events.emplace_back(
                            "fault_response: leg switches ignored; touchdown from the arrested descent");
                    }
                    gi.leg_contact = false;
                    gi.leg_switch_failed = true;
                }
                gi.arrested_backup = true;  // FM-06: switches that never close
            }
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
            if (g.landed_switches_open) {
                // FM-06: on the ground with the engine running and no switch closed: the
                // switches have failed open. Guidance has cut the engine off.
                out.events.emplace_back(
                    "fault_detected: leg_switch_failed_open: descent arrested near the ground, switches still open");
                out.events.emplace_back("fault_response: engine cut off at the arrested descent");
            }
            out.events.insert(out.events.end(), std::make_move_iterator(g.events.begin()),
                              std::make_move_iterator(g.events.end()));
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

        if (monitoring_) {
            using interfaces::FlightPhase;
            const FlightPhase ph = out.command.phase;
            MonitorInputs mi;
            mi.t_s = packet.t_s;
            mi.airborne = ph == FlightPhase::VerticalRise || ph == FlightPhase::PitchOver ||
                          ph == FlightPhase::PoweredAscent || ph == FlightPhase::Coast || ph == FlightPhase::Descent ||
                          ph == FlightPhase::LandingBurn || ph == FlightPhase::TerminalDescent;
            mi.nav_valid = packet.from_truth ? packet.valid : out.nav.valid;
            mi.v_L = packet.from_truth ? packet.v_L : out.nav.v_L;
            mi.q_LB = est.q_LB;
            mi.altitude_m = packet.from_truth ? packet.r_L.z : out.nav.r_L.z;
            mi.specific_force_x = est.specific_force_x_m_s2;
            mi.have_specific_force = have_estimate;
            mi.mass_kg = options_.guidance.table.at(packet.propellant_kg).mass_kg;
            mi.throttle_cmd = out.command.throttle;
            mi.gimbal_pitch_cmd_prev = last_gimbal_pitch_cmd_;
            mi.gimbal_yaw_cmd_prev = last_gimbal_yaw_cmd_;
            // Phase 9c (P9-04 alternative): the engine and gimbal checks compare the
            // response with the commands the actuators actually applied. With the
            // actuators `lag` commands behind (measured from their report, FM-07), the
            // command acting over the coming period is the one sent lag cycles before
            // this one, and over the past period the one sent lag cycles before the last.
            if (command_lag_ > 0 && command_lag_ < kCommandHistory) {
                const auto& next = history_[(command_seq_ + 1 - command_lag_) % kCommandHistory];
                const auto& past = history_[(command_seq_ - command_lag_) % kCommandHistory];
                mi.throttle_cmd = next.throttle;
                mi.gimbal_pitch_cmd_prev = past.gimbal_pitch_rad;
                mi.gimbal_yaw_cmd_prev = past.gimbal_yaw_rad;
            }
            if (command_lag_ < kCommandHistory && monitor_.check_engine(mi, out.events) == MonitorAction::ScaleThrust) {
                const double k = std::clamp(monitor_.thrust_ratio(), 0.5, 1.0);
                guidance_.set_thrust_scale(k);
                if (!engine_response_logged_) {
                    engine_response_logged_ = true;
                    char buf[128];
                    std::snprintf(buf, sizeof buf, "fault_response: guidance engine model scaled to %.3f", k);
                    out.events.emplace_back(buf);
                }
            }
            // (Beyond the history, about 2.5 s behind, both checks wait.)
            if (command_lag_ < kCommandHistory &&
                monitor_.check_gimbal(packet, mi, out.events) == MonitorAction::GimbalFault) {
                out.events.emplace_back("fault_response: none available (no redundant gimbal actuator)");
            }
        }
        last_gimbal_pitch_cmd_ = out.command.gimbal_pitch_rad;
        last_gimbal_yaw_cmd_ = out.command.gimbal_yaw_rad;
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

    // Navigation-side fault responses (Phase 8c).
    void respond_navigation(const interfaces::SensorPacket& packet, std::vector<std::string>& events) {
        if (nav_.last_gap_s() > 0.0) {
            char buf[128];
            if (nav_.last_gap_s() > 1.5 * options_.monitor.imu_period_s) {
                // Normally the dropout check has reported it already; a gap the flight
                // computer could not see while it happened (it did not run) is reported now.
                if (!monitor_.imu_lost_reported() && !link_gap_reported_) {
                    std::snprintf(buf, sizeof buf, "fault_detected: data_gap: no imu data for %.3f s",
                                  nav_.last_gap_s());
                    events.emplace_back(buf);
                }
                monitor_.clear_imu_lost_reported();
            }
            link_gap_reported_ = false;
            std::snprintf(buf, sizeof buf, "fault_response: imu gap of %.3f s bridged with the last sample",
                          nav_.last_gap_s());
            events.emplace_back(buf);
        }
        if (monitor_.imu_lost() && !imu_response_logged_) {
            imu_response_logged_ = true;
            events.emplace_back(
                "fault_response: navigation holds its last estimate until imu samples return (single IMU; the gap "
                "is bridged on return)");
        }
        if (monitor_.imu_lost()) {
            return;
        }
        imu_response_logged_ = false;  // the IMU is back: a later loss is logged again
        const auto nis = nav_.telemetry().nis;
        switch (monitor_.check_consistency(nis, packet.t_s, events)) {
            case MonitorAction::IsolateGnss:
                nav_.isolate(Navigator::Sensor::Gnss);
                events.emplace_back("fault_response: gnss isolated (no longer used by navigation)");
                break;
            case MonitorAction::IsolateBaro:
                nav_.isolate(Navigator::Sensor::Baro);
                events.emplace_back("fault_response: barometer isolated (no longer used by navigation)");
                break;
            case MonitorAction::IsolateAltimeter:
                nav_.isolate(Navigator::Sensor::Altimeter);
                events.emplace_back("fault_response: altimeter isolated (no longer used by navigation)");
                break;
            case MonitorAction::ResetNavToGnss:
                nav_.reset_position_velocity(packet.gnss.r_L, packet.gnss.v_L, options_.gnss_sigma_h_m,
                                             options_.gnss_sigma_v_m, options_.gnss_sigma_vel_m_s);
                events.emplace_back("fault_response: navigation position and velocity reset to the latest gnss fix");
                break;
            default:
                break;
        }
    }

    OpenLoopHop program_;
    Navigator nav_;
    FlightSoftwareOptions options_;
    AttitudeController controller_;
    HopGuidance guidance_;
    FaultMonitor monitor_;
    bool monitoring_{false};
    bool leg_response_logged_{false}, engine_response_logged_{false}, imu_response_logged_{false};
    double last_gimbal_pitch_cmd_{0.0}, last_gimbal_yaw_cmd_{0.0};
    double last_throttle_{0.0};
    double cutoff_t_{-1.0};
    // Link state (Phase 9a).
    std::uint64_t last_sensor_seq_{0};
    std::uint64_t command_seq_{0};
    interfaces::ActuatorCommand last_command_{};
    int latency_streak_{0};
    bool latency_reported_{false};
    bool link_gap_reported_{false};
    // Phase 9c: the commands sent, by sequence number, so the monitor can compare the
    // response with the command the actuators applied.
    static constexpr std::uint64_t kCommandHistory = 256;
    std::array<interfaces::ActuatorCommand, kCommandHistory> history_{};
    std::uint64_t command_lag_{0};
};

}  // namespace vtvl::fsw
