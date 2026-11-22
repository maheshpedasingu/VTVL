// fault_monitor.hpp - fault detection and classification in the flight software
// (Phase 8c; directive section 15; model M-18 in MATHEMATICAL_MODEL.md).
//
// The monitor sees only what the flight computer sees: sensor packets, its own
// navigation filter's innovations, its own commands and design data. It never
// reads truth. Each check latches one classified fault and reports it once as an
// event "fault_detected: <class>: <detail>"; the flight software then applies the
// response and reports it as "fault_response: ...". Checks:
//
//   numerical      a sample with a non-finite value is discarded (marked not fresh)
//   dropout        no fresh sample for stale_factor sample periods (+ one FSW period);
//                  cleared ("fault_cleared") when samples return
//   inconsistency  a sensor's measurements rejected by the innovation gate N times
//                  in a row while another sensor has accepted since the streak began
//                  -> sensor fault, isolate it (GNSS: only if its velocity part still
//                  passes the gate, so a position step in the receiver). GNSS and
//                  barometer both rejected, or GNSS velocity rejected -> estimator
//                  divergence: reset position/velocity to GNSS and re-open the
//                  attitude and IMU-bias uncertainty (at most 3 times)
//   engine         estimated thrust T^ = m f_x + 1/2 rho V S C_A u (drag removed, as
//                  modelled) against the expected thrust of the flight software's
//                  engine replica (ignition delay, slew, lag; T = eta mdot c - p A_e);
//                  low-pass ratio < ratio_threshold for persist_s -> underperformance;
//                  the response rescales guidance's engine model by the ratio
//   gimbal         readback against a replica of the actuator (rate limit, lag);
//                  |difference| > threshold for persist_s -> actuator fault
//                  (stuck if the readback does not move, otherwise degraded)
//   leg switch     closed while the estimated feet are more than plausible_height
//                  above the ground -> switch fault: ignored from then on
//
// Thresholds are PROPOSED values (decision P8-08), set against the fault-free
// campaigns (no false alarm in 110 realistic flights, MATHEMATICAL_MODEL.md section 19).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "fsw/std_atmosphere.hpp"
#include "interfaces/packets.hpp"

namespace vtvl::fsw {

struct FaultMonitorConfig {
    bool enabled{false};
    double fsw_period_s{0.01};
    // Sensor sample periods (design data) and the dropout criterion.
    double imu_period_s{0.01}, baro_period_s{0.05}, altimeter_period_s{0.05}, gnss_period_s{0.2};
    double stale_factor{3.0};
    // Innovation-gate rejections in a row that declare a sensor inconsistent.
    int gnss_reject_streak{3}, baro_reject_streak{5}, altimeter_reject_streak{5};
    // Link (Phase 9a, FM-07): cycles in a row with the actuators' applied command at
    // least one command behind before command latency is declared.
    int command_latency_cycles{3};
    // Engine.
    double mass_flow_max_kg_s{0.0}, isp_vacuum_s{0.0}, nozzle_exit_area_m2{0.0};
    double throttle_time_constant_s{0.0}, throttle_slew_rate_per_s{0.0}, ignition_delay_s{0.0};
    double reference_area_m2{0.0};
    std::vector<double> mach, cd;
    double earth_radius_m{6356766.0};
    double engine_ratio_threshold{0.92};
    double engine_filter_s{0.5};
    double engine_persist_s{0.5};
    double engine_settle_s{1.0};    // after ignition and after leaving the ground
    double engine_min_throttle{0.3};
    // Gimbal actuator.
    double gimbal_rate_limit_rad_s{0.0}, gimbal_time_constant_s{0.0};
    double gimbal_threshold_rad{0.5 * 3.14159265358979323846 / 180.0};
    double gimbal_persist_s{0.2};
    // Leg switches.
    double leg_plausible_height_m{1.0};
};

enum class MonitorAction { None, IsolateBaro, IsolateAltimeter, IsolateGnss, ResetNavToGnss, ScaleThrust,
                           IgnoreLegSwitch, GimbalFault, ImuLost };

struct MonitorInputs {
    double t_s{0.0};
    bool airborne{false};          // past liftoff, not landed (guidance phase)
    bool nav_valid{false};
    core::Vec3 v_L{};              // estimate
    core::Quaternion q_LB{};
    double altitude_m{0.0};
    double specific_force_x{0.0};  // estimate, m/s^2
    bool have_specific_force{false};
    double mass_kg{0.0};
    double throttle_cmd{0.0};      // this cycle's command (after the previous cycle's response)
    double gimbal_pitch_cmd_prev{0.0};  // commands issued last cycle (what the actuator was asked)
    double gimbal_yaw_cmd_prev{0.0};
    double foot_height_m{0.0};
};

class FaultMonitor {
public:
    explicit FaultMonitor(const FaultMonitorConfig& c) : c_(c), atm_(c.earth_radius_m) {}

    [[nodiscard]] bool enabled() const { return c_.enabled; }
    [[nodiscard]] double thrust_ratio() const { return ratio_f_; }

    // Before navigation: discard non-finite samples; track freshness.
    void screen_packet(interfaces::SensorPacket& p, std::vector<std::string>& events) {
        if (p.from_truth) {
            return;
        }
        const auto bad3 = [](const core::Vec3& v) {
            return !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z);
        };
        screen(num_[0], p.imu.fresh && (bad3(p.imu.delta_v_B) || bad3(p.imu.delta_theta_B) || !std::isfinite(p.imu.dt_s)),
               p.imu.fresh, "imu", events);
        screen(num_[1], p.baro.fresh && !std::isfinite(p.baro.value), p.baro.fresh, "baro", events);
        screen(num_[2], p.altimeter.fresh && !std::isfinite(p.altimeter.value), p.altimeter.fresh, "altimeter", events);
        screen(num_[3], p.gnss.fresh && (bad3(p.gnss.r_L) || bad3(p.gnss.v_L)), p.gnss.fresh, "gnss", events);
        screen(num_[4], p.propellant.fresh && !std::isfinite(p.propellant.value), p.propellant.fresh, "propellant", events);
        // Discarded samples are replaced by the last good one, marked not fresh, so
        // nothing downstream (control reads the latest IMU sample) sees the bad values.
        if (num_[0].active) { p.imu = good_imu_; p.imu.fresh = false; } else if (p.imu.fresh) { good_imu_ = p.imu; }
        if (num_[1].active) { p.baro = good_baro_; p.baro.fresh = false; } else if (p.baro.fresh) { good_baro_ = p.baro; }
        if (num_[2].active) { p.altimeter = good_alt_; p.altimeter.fresh = false; } else if (p.altimeter.fresh) { good_alt_ = p.altimeter; }
        if (num_[3].active) { p.gnss = good_gnss_; p.gnss.fresh = false; } else if (p.gnss.fresh) { good_gnss_ = p.gnss; }
        if (num_[4].active) {
            p.propellant = good_prop_;
            p.propellant.fresh = false;
            p.propellant_kg = good_prop_.value;
        } else if (p.propellant.fresh) {
            good_prop_ = p.propellant;
        }

        const double t = p.t_s;
        stale(fresh_[0], p.imu.fresh, t, c_.imu_period_s, "imu", events);
        stale(fresh_[1], p.baro.fresh, t, c_.baro_period_s, "baro", events);
        stale(fresh_[2], p.altimeter.fresh, t, c_.altimeter_period_s, "altimeter", events);
        stale(fresh_[3], p.gnss.fresh, t, c_.gnss_period_s, "gnss", events);
    }

    [[nodiscard]] bool imu_lost() const { return fresh_[0].lost; }
    // Whether an IMU dropout was reported since the last bridged gap.
    [[nodiscard]] bool imu_lost_reported() const { return imu_dropout_reported_; }
    void clear_imu_lost_reported() { imu_dropout_reported_ = false; }

    // After navigation: innovation consistency. Returns the action to take, if any.
    [[nodiscard]] MonitorAction check_consistency(const std::vector<interfaces::NisRecord>& nis, double t,
                                                  std::vector<std::string>& events) {
        for (const auto& r : nis) {
            Streak* s = nullptr;
            const std::string name = r.sensor;
            if (name == "gnss") { s = &gnss_; }
            if (name == "baro") { s = &baro_; }
            if (name == "altimeter") { s = &alt_; }
            if (s == nullptr) { continue; }
            if (r.accepted) {
                s->run = 0;
                s->last_accept_t = t;
            } else {
                if (s->run == 0) { s->streak_start_t = t; }
                ++s->run;
            }
            if (s == &gnss_ && r.nis_velocity >= 0.0) {
                // Velocity consistent through the WHOLE rejection streak.
                if (r.accepted) {
                    gnss_velocity_ok_ = true;
                } else {
                    gnss_velocity_ok_ = (gnss_.run == 1 || gnss_velocity_ok_) && r.nis_velocity <= kGate3Dof;
                }
            }
        }
        const bool gnss_bad = !gnss_.isolated && gnss_.run >= c_.gnss_reject_streak;
        const bool baro_bad = !baro_.isolated && baro_.run >= c_.baro_reject_streak;
        const bool alt_bad = !alt_.isolated && alt_.run >= c_.altimeter_reject_streak;
        // "Another sensor still agrees": accepted AFTER this sensor's streak began.
        const auto agrees_since = [&](const Streak& other, const Streak& self) {
            return !other.isolated && other.run == 0 && other.last_accept_t > self.streak_start_t;
        };
        if ((gnss_bad && baro_bad) || (gnss_bad && !gnss_velocity_ok_)) {
            // GNSS and barometer both reject the estimate, or GNSS velocity does: the
            // estimate is wrong, not one sensor (a step bias in GNSS position leaves
            // its velocity consistent).
            ++resets_;
            events.push_back(fmt(baro_bad ? "fault_detected: estimator_divergence: gnss rejected %d and barometer %d "
                                            "times in a row"
                                          : "fault_detected: estimator_divergence: gnss rejected %d times in a row, "
                                            "its velocity too (%d)",
                                 gnss_.run, baro_bad ? baro_.run : 0));
            gnss_.run = baro_.run = alt_.run = 0;
            gnss_velocity_ok_ = true;
            return resets_ <= kMaxResets ? MonitorAction::ResetNavToGnss : MonitorAction::None;
        }
        if (gnss_bad && agrees_since(baro_, gnss_)) {
            gnss_.isolated = true;
            events.push_back(fmt("fault_detected: sensor_inconsistent: gnss position rejected %d times in a row, its "
                                 "velocity and the barometer consistent",
                                 gnss_.run));
            return MonitorAction::IsolateGnss;
        }
        if (baro_bad && agrees_since(gnss_, baro_)) {
            baro_.isolated = true;
            events.push_back(fmt("fault_detected: sensor_inconsistent: barometer rejected %d times in a row, gnss "
                                 "consistent",
                                 baro_.run));
            return MonitorAction::IsolateBaro;
        }
        if (alt_bad && (agrees_since(gnss_, alt_) || agrees_since(baro_, alt_))) {
            alt_.isolated = true;
            events.push_back(fmt("fault_detected: sensor_inconsistent: altimeter rejected %d times in a row",
                                 alt_.run));
            return MonitorAction::IsolateAltimeter;
        }
        return MonitorAction::None;
    }

    // Engine thrust check; also advances the engine replica (call every cycle).
    [[nodiscard]] MonitorAction check_engine(const MonitorInputs& in, std::vector<std::string>& events) {
        const double dt = c_.fsw_period_s;
        // Replica of the engine sequencer and throttle dynamics (design data).
        if (in.throttle_cmd > 0.0) {
            if (cmd_on_t_ < 0.0) { cmd_on_t_ = in.t_s; }
            const bool lit = in.t_s - cmd_on_t_ >= c_.ignition_delay_s - 1e-9;
            const double target = lit ? in.throttle_cmd : 0.0;
            if (lit && lit_t_ < 0.0) { lit_t_ = in.t_s; }
            eta_ = c_.throttle_time_constant_s > 0.0
                       ? eta_ + std::clamp((target - eta_) / c_.throttle_time_constant_s,
                                           -c_.throttle_slew_rate_per_s, c_.throttle_slew_rate_per_s) * dt
                       : target;
        } else {
            cmd_on_t_ = -1.0;
            lit_t_ = -1.0;
            eta_ = c_.throttle_time_constant_s > 0.0
                       ? eta_ + std::clamp(-eta_ / c_.throttle_time_constant_s, -c_.throttle_slew_rate_per_s,
                                           c_.throttle_slew_rate_per_s) * dt
                       : 0.0;
        }
        if (in.airborne && airborne_t_ < 0.0) { airborne_t_ = in.t_s; }
        if (!in.airborne) { airborne_t_ = -1.0; }
        const bool usable = in.airborne && in.have_specific_force && in.nav_valid && lit_t_ >= 0.0 &&
                            in.t_s - lit_t_ >= c_.engine_settle_s && airborne_t_ >= 0.0 &&
                            in.t_s - airborne_t_ >= c_.engine_settle_s && eta_ >= c_.engine_min_throttle;
        if (!usable) {
            low_s_ = 0.0;
            return MonitorAction::None;
        }
        const auto a = atm_.at(std::max(0.0, in.altitude_m));
        const double c_vac = c_.isp_vacuum_s * 9.80665;
        const double expected = eta_ * c_.mass_flow_max_kg_s * c_vac - a.pressure_pa * c_.nozzle_exit_area_m2;
        const core::Vec3 v_B = core::inverse_rotate(in.q_LB, in.v_L);  // still air assumed
        const double speed = core::norm(v_B);
        const double mach = speed / a.speed_of_sound_m_s;
        const double drag_x = -0.5 * a.density_kg_m3 * speed * c_.reference_area_m2 * cd_at(mach) * v_B.x;
        const double thrust_est = in.mass_kg * in.specific_force_x - drag_x;
        const double ratio = thrust_est / expected;
        if (!have_ratio_) {
            ratio_f_ = ratio;
            have_ratio_ = true;
        } else {
            ratio_f_ += (ratio - ratio_f_) * dt / c_.engine_filter_s;
        }
        low_s_ = ratio_f_ < c_.engine_ratio_threshold ? low_s_ + dt : 0.0;
        if (!engine_declared_ && low_s_ >= c_.engine_persist_s - 1e-9) {
            engine_declared_ = true;
            events.push_back(fmt("fault_detected: engine_underperformance: thrust %.3f of the engine model for %.2f s",
                                 ratio_f_, low_s_));
            return MonitorAction::ScaleThrust;
        }
        return engine_declared_ ? MonitorAction::ScaleThrust : MonitorAction::None;
    }

    // Gimbal readback vs the actuator replica. Call every cycle with last cycle's commands.
    [[nodiscard]] MonitorAction check_gimbal(const interfaces::SensorPacket& p, const MonitorInputs& in,
                                             std::vector<std::string>& events) {
        if (c_.gimbal_time_constant_s <= 0.0) {
            return MonitorAction::None;  // ideal (instant) actuator: nothing to compare
        }
        const double dt = c_.fsw_period_s;
        const auto advance = [&](double& x, double cmd) {
            // Exact first-order step, limited by the rate limit.
            const double lag_step = (cmd - x) * (1.0 - std::exp(-dt / c_.gimbal_time_constant_s));
            const double lim = c_.gimbal_rate_limit_rad_s * dt;
            x += std::clamp(lag_step, -lim, lim);
        };
        const double meas[2] = {p.gimbal_pitch_meas_rad, p.gimbal_yaw_meas_rad};
        const char* axis[2] = {"pitch", "yaw"};
        MonitorAction act = MonitorAction::None;
        for (int i = 0; i < 2; ++i) {
            auto& g = gimbal_[i];
            if (!g.started) {
                g.replica = meas[i];
                g.started = true;
            } else {
                advance(g.replica, i == 0 ? in.gimbal_pitch_cmd_prev : in.gimbal_yaw_cmd_prev);
            }
            const double moved = std::abs(meas[i] - g.last_meas);
            g.last_meas = meas[i];
            const bool off = std::abs(meas[i] - g.replica) > c_.gimbal_threshold_rad;
            g.off_s = off ? g.off_s + dt : 0.0;
            g.moved_while_off = off ? g.moved_while_off + moved : 0.0;
            if (!g.declared && g.off_s >= c_.gimbal_persist_s - 1e-9) {
                g.declared = true;
                const bool stuck = g.moved_while_off < 0.1 * c_.gimbal_threshold_rad;
                events.push_back(fmt("fault_detected: actuator_%s: gimbal %s readback %.2f deg, expected %.2f deg",
                                     stuck ? "stuck" : "degraded", axis[i], meas[i] * 57.29577951308232,
                                     g.replica * 57.29577951308232));
                act = MonitorAction::GimbalFault;
            }
            if (!g.declared) {
                // Re-synchronise slowly with the readback (removes the replica's own drift).
                g.replica += 0.02 * (meas[i] - g.replica);
            }
        }
        return act;
    }

    // Leg touchdown switches: closed far above the ground is impossible.
    [[nodiscard]] bool check_leg_switch(bool contact, const MonitorInputs& in, std::vector<std::string>& events) {
        if (!leg_failed_ && contact && in.nav_valid && in.foot_height_m > c_.leg_plausible_height_m) {
            leg_failed_ = true;
            events.push_back(fmt("fault_detected: leg_switch_implausible: closed with the feet estimated %.2f m "
                                 "above the ground",
                                 in.foot_height_m));
        }
        return leg_failed_;
    }

private:
    struct Episode {
        bool active{false};
    };
    struct Fresh {
        double last_t{-1.0};
        bool lost{false};
    };
    struct Streak {
        int run{0};
        double last_accept_t{0.0};
        double streak_start_t{0.0};
        bool isolated{false};
    };
    struct Gimbal {
        bool started{false};
        double replica{0.0};
        double last_meas{0.0};
        double off_s{0.0};
        double moved_while_off{0.0};
        bool declared{false};
    };

    static std::string fmt(const char* f, double a = 0.0, double b = 0.0) {
        char buf[256];
        std::snprintf(buf, sizeof buf, f, a, b);
        return buf;
    }
    static std::string fmt(const char* f, int a, int b = 0) {
        char buf[256];
        std::snprintf(buf, sizeof buf, f, a, b);
        return buf;
    }
    static std::string fmt(const char* f, const char* a, const char* b, double c, double d) {
        char buf[256];
        std::snprintf(buf, sizeof buf, f, a, b, c, d);
        return buf;
    }

    void screen(Episode& e, bool bad, bool fresh, const char* name, std::vector<std::string>& events) {
        if (bad && !e.active) {
            e.active = true;
            events.push_back(std::string("fault_detected: numerical: ") + name + " sample not finite (discarded)");
        } else if (fresh && !bad && e.active) {
            e.active = false;
            events.push_back(std::string("fault_cleared: numerical: ") + name + " samples finite again");
        }
    }

    void stale(Fresh& f, bool fresh, double t, double period, const char* name, std::vector<std::string>& events) {
        if (fresh) {
            if (f.lost) {
                f.lost = false;
                events.push_back(std::string("fault_cleared: dropout: ") + name + " samples resumed");
            }
            f.last_t = t;
            return;
        }
        if (f.last_t < 0.0 || f.lost) {
            return;  // never seen yet, or already declared
        }
        if (t - f.last_t > c_.stale_factor * period + c_.fsw_period_s + 1e-9) {
            f.lost = true;
            if (&f == &fresh_[0]) {
                imu_dropout_reported_ = true;
            }
            char buf[160];
            std::snprintf(buf, sizeof buf, "fault_detected: dropout: no %s sample for %.3f s", name, t - f.last_t);
            events.emplace_back(buf);
        }
    }

    [[nodiscard]] double cd_at(double mach) const {
        if (c_.mach.empty()) { return 0.0; }
        if (mach <= c_.mach.front()) { return c_.cd.front(); }
        if (mach >= c_.mach.back()) { return c_.cd.back(); }
        for (std::size_t i = 1; i < c_.mach.size(); ++i) {
            if (mach <= c_.mach[i]) {
                const double f = (mach - c_.mach[i - 1]) / (c_.mach[i] - c_.mach[i - 1]);
                return c_.cd[i - 1] + f * (c_.cd[i] - c_.cd[i - 1]);
            }
        }
        return c_.cd.back();
    }

    FaultMonitorConfig c_;
    StdAtmosphere atm_;
    Episode num_[5];
    interfaces::ImuSample good_imu_{};
    interfaces::ScalarSample good_baro_{}, good_alt_{}, good_prop_{};
    interfaces::GnssSample good_gnss_{};
    Fresh fresh_[4];
    Streak gnss_, baro_, alt_;
    static constexpr double kGate3Dof = 16.266;  // chi-square 99.9 %, 3 dof
    static constexpr int kMaxResets = 3;          // then stop resetting (it is not helping)
    int resets_{0};
    bool gnss_velocity_ok_{true};
    double eta_{0.0}, cmd_on_t_{-1.0}, lit_t_{-1.0}, airborne_t_{-1.0};
    double ratio_f_{1.0}, low_s_{0.0};
    bool have_ratio_{false}, engine_declared_{false};
    Gimbal gimbal_[2];
    bool leg_failed_{false};
    bool imu_dropout_reported_{false};
};

}  // namespace vtvl::fsw
