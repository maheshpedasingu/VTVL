#include "sim/telemetry.hpp"

#include <algorithm>

#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <string>

#include "core/frames.hpp"
#include "sim/build_info.hpp"

namespace vtvl::sim {
namespace {

// Full-precision text: %.17g round-trips every double exactly.
std::string num(double v) {
    char buf[40];
    std::snprintf(buf, sizeof buf, "%.17g", v);
    return buf;
}

std::string json_escape(const std::string& s) {
    std::string o;
    for (const char c : s) {
        switch (c) {
            case '"': o += "\\\""; break;
            case '\\': o += "\\\\"; break;  // Windows paths contain backslashes
            case '\n': o += "\\n"; break;
            case '\t': o += "\\t"; break;
            default: o += c;
        }
    }
    return o;
}

std::string model_fidelity(const Scenario& sc) {
    std::string f = (sc.sensor_mode == SensorMode::Realistic)
                        ? "sensors: realistic (IMU, barometer, altimeter, GNSS-like, propellant gauge; M-10, M-11); "
                        : "sensors: IDEAL truth copy (test mode); ";
    f += "6-DOF rigid body, variable mass (M-7 mass properties, jet damping); flat non-rotating Earth; "
                    "gimbal actuator lag and rate limit with the first_order engine model (ideal with instant); "
                    "RCS roll thrusters with minimum on-time; ";
    f += (sc.atmosphere.model == world::AtmosphereModel::Ussa1976) ? "USSA-1976 atmosphere 0-86 km; "
                                                                    : "no atmosphere; ";
    f += (sc.engine_dynamics == world::EngineDynamics::FirstOrder)
             ? "engine: first-order throttle lag, slew limit, ignition delay, pressure thrust; "
             : "engine: instant throttle, pressure thrust; ";
    f += "aero: axial C_A(Mach) table, constant C_N_alpha and centre of pressure, all PLACEHOLDERS; no aero damping; "
         "no wind; ground = CoM reaches z = 0 (no legs or contact yet)";
    return f;
}

std::string hex64(std::uint64_t v) {
    char buf[20];
    std::snprintf(buf, sizeof buf, "%016" PRIx64, v);
    return buf;
}

}  // namespace

CsvTelemetry::CsvTelemetry(std::ostream& out) : out_(out) {
    out_ << "t_s,tick,phase,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,mass_kg,usable_propellant_kg,"
            "throttle_cmd,throttle_target,throttle_actual,engine_mode,thrust_n,mass_flow_kg_s,"
            "pressure_pa,density_kg_m3,mach,dynamic_pressure_pa,aero_force_n,"
            "qw,qx,qy,qz,wx_rad_s,wy_rad_s,wz_rad_s,tilt_deg,alpha_deg,gimbal_pitch_deg,gimbal_yaw_deg,"
            "x_cm_m,j_roll_kg_m2,j_transverse_kg_m2,mx_n_m,my_n_m,mz_n_m,"
            "gimbal_pitch_actual_deg,gimbal_yaw_actual_deg,rcs_torque_n_m,rcs_gas_kg,legs_in_contact,contact_normal_n,"
            "max_leg_compression_m,wind_x_m_s,wind_y_m_s,wind_z_m_s,on_pad,final,"
            "leg1_compression_m,leg2_compression_m,leg3_compression_m,leg4_compression_m\n";
}

void CsvTelemetry::row(const TelemetryRow& r) {
    const auto& s = r.state;
    out_ << num(r.t_s) << ',' << r.tick << ',' << static_cast<int>(r.phase) << ',' << num(s.r_L.x) << ','
         << num(s.r_L.y) << ',' << num(s.r_L.z) << ',' << num(s.v_L.x) << ',' << num(s.v_L.y) << ',' << num(s.v_L.z)
         << ',' << num(s.m_kg) << ',' << num(r.usable_propellant_kg) << ',' << num(r.throttle_cmd) << ','
         << num(r.throttle_target) << ',' << num(s.eta) << ',' << static_cast<int>(r.engine_mode) << ','
         << num(r.forces.engine.thrust_n) << ',' << num(r.forces.engine.mass_flow_kg_s) << ','
         << num(r.forces.atmosphere.pressure_pa) << ',' << num(r.forces.atmosphere.density_kg_m3) << ','
         << num(r.forces.aero.mach) << ',' << num(r.forces.aero.dynamic_pressure_pa) << ','
         << num(vtvl::core::norm(r.forces.aero.force_B)) << ',';
    constexpr double kDeg = 180.0 / std::numbers::pi;
    out_ << num(s.q_LB.w) << ',' << num(s.q_LB.x) << ',' << num(s.q_LB.y) << ',' << num(s.q_LB.z) << ','
         << num(s.w_B.x) << ',' << num(s.w_B.y) << ',' << num(s.w_B.z) << ','
         << num(vtvl::core::tilt_from_vertical(s.q_LB) * kDeg) << ',' << num(r.forces.aero.alpha_total_rad * kDeg)
         << ',' << num(r.gimbal_pitch_rad * kDeg) << ',' << num(r.gimbal_yaw_rad * kDeg) << ','
         << num(r.forces.mass.x_cm_m) << ',' << num(r.forces.mass.j_roll) << ',' << num(r.forces.mass.j_transverse)
         << ',' << num(r.forces.moment_B.x) << ',' << num(r.forces.moment_B.y) << ',' << num(r.forces.moment_B.z)
         << ',' << num(s.gimbal_pitch * kDeg) << ',' << num(s.gimbal_yaw * kDeg) << ','
         << num(r.forces.rcs_torque_n_m) << ',' << num(s.rcs_gas_kg) << ',' << r.forces.contact.legs_in_contact << ','
         << num(r.forces.contact.normal_total_n) << ','
         << num(*std::max_element(r.forces.contact.compression_m.begin(), r.forces.contact.compression_m.end()))
         << ',' << num(r.forces.wind_L.x) << ',' << num(r.forces.wind_L.y) << ',' << num(r.forces.wind_L.z)
         << ',' << (r.on_pad ? 1 : 0) << ',' << (r.final_row ? 1 : 0);
    // Phase 10a (P10-03): the compression of each of the first four legs (VTVL-H1 has
    // four; zero for legs a vehicle does not have).
    for (std::size_t i = 0; i < 4; ++i) {
        out_ << ',' << num(r.forces.contact.compression_m[i]);
    }
    out_ << '\n';
}

CsvMeasurements::CsvMeasurements(std::ostream& out) : out_(out) {
    // v1..v6: imu = delta_v_B xyz [m/s], delta_theta_B xyz [rad]; gnss = r_L xyz [m],
    // v_L xyz [m/s]; baro = pressure [Pa]; altimeter = range [m]; propellant = [kg].
    out_ << "t_meas_s,sensor,v1,v2,v3,v4,v5,v6,valid\n";
}

void CsvMeasurements::record(const sensors::MeasurementRecord& m) {
    out_ << num(m.t_meas_s) << ',' << m.sensor;
    for (const double v : m.values) {
        out_ << ',' << num(v);
    }
    out_ << ',' << (m.valid ? 1 : 0) << '\n';
}

CsvNavigation::CsvNavigation(std::ostream* estimates, std::ostream* nis, std::ostream* errors, int run, int decimate)
    : est_(estimates), nis_(nis), err_(errors), run_(run), decimate_(decimate < 1 ? 1 : decimate) {
    const std::string prefix = run_ >= 0 ? "run," : "";
    if (est_ != nullptr) {
        *est_ << prefix
              << "t_s,x_m,y_m,z_m,vx_m_s,vy_m_s,vz_m_s,qw,qx,qy,qz,bax,bay,baz,bgx,bgy,bgz,b_baro_pa,"
                 "sig_x,sig_y,sig_z,sig_vx,sig_vy,sig_vz,sig_thx,sig_thy,sig_thz,sig_bax,sig_bay,sig_baz,"
                 "sig_bgx,sig_bgy,sig_bgz,sig_b_baro,sig_kax,sig_kay,sig_kaz\n";
    }
    if (nis_ != nullptr) {
        *nis_ << prefix << "t_meas_s,sensor,nis,dof,accepted\n";
    }
    if (err_ != nullptr) {
        *err_ << prefix
              << "t_s,ex,ey,ez,evx,evy,evz,ethx,ethy,ethz,ebax,ebay,ebaz,ebgx,ebgy,ebgz,eb_baro,ekax,ekay,ekaz,"
                 "nees,nees_pos,nees_vel,nees_att\n";
    }
}

void CsvNavigation::record(const NavRecord& r) {
    const std::string prefix = run_ >= 0 ? std::to_string(run_) + "," : "";
    if (nis_ != nullptr) {
        for (const auto& m : r.nav.nis) {
            *nis_ << prefix << num(m.t_meas_s) << ',' << m.sensor << ',' << num(m.nis) << ',' << m.dof << ','
                  << (m.accepted ? 1 : 0) << '\n';
        }
    }
    if (count_++ % decimate_ != 0) {
        return;
    }
    const auto& n = r.nav;
    if (est_ != nullptr) {
        *est_ << prefix << num(n.t_s) << ',' << num(n.r_L.x) << ',' << num(n.r_L.y) << ',' << num(n.r_L.z) << ','
              << num(n.v_L.x) << ',' << num(n.v_L.y) << ',' << num(n.v_L.z) << ',' << num(n.q_LB.w) << ','
              << num(n.q_LB.x) << ',' << num(n.q_LB.y) << ',' << num(n.q_LB.z) << ',' << num(n.accel_bias_B.x)
              << ',' << num(n.accel_bias_B.y) << ',' << num(n.accel_bias_B.z) << ',' << num(n.gyro_bias_B.x) << ','
              << num(n.gyro_bias_B.y) << ',' << num(n.gyro_bias_B.z) << ',' << num(n.baro_bias_pa);
        for (std::size_t i = 0; i < interfaces::kNavStates; ++i) {
            *est_ << ',' << num(std::sqrt(n.P(i, i)));
        }
        *est_ << '\n';
    }
    if (err_ != nullptr) {
        *err_ << prefix << num(n.t_s);
        for (const double e : r.error.a) {
            *err_ << ',' << num(e);
        }
        *err_ << ',' << num(r.nees) << ',' << num(r.nees_pos) << ',' << num(r.nees_vel) << ',' << num(r.nees_att)
              << '\n';
    }
}

void write_run_json(std::ostream& out, const Scenario& sc, const RunResult& res) {
    out << "{\n";
    out << "  \"schema\": \"vtvl.run\",\n";
    out << "  \"schema_version\": 1,\n";
    out << "  \"vtvl_version\": \"" << kVtvlVersion << "\",\n";
    out << "  \"git_commit\": \"" << kGitCommit << "\",\n";
    out << "  \"git_dirty_at_configure\": " << (kGitDirty ? "true" : "false") << ",\n";
    // Phase 9b: where the flight software ran ("in_process", or the program's file name).
    out << "  \"flight_computer\": \""
        << json_escape(sc.fsw_process.empty() ? std::string("in_process") : sc.fsw_process.filename().string())
        << "\",\n";
    out << "  \"scenario_name\": \"" << json_escape(sc.name) << "\",\n";
    out << "  \"scenario_file\": \"" << json_escape(sc.scenario_path.generic_string()) << "\",\n";
    out << "  \"scenario_fnv1a64\": \"" << hex64(sc.scenario_hash) << "\",\n";
    out << "  \"vehicle_name\": \"" << json_escape(sc.vehicle.name) << "\",\n";
    out << "  \"vehicle_fnv1a64\": \"" << hex64(sc.vehicle_hash) << "\",\n";
    out << "  \"seed\": " << sc.seed << ",\n";
    out << "  \"truth_access\": " << (sc.truth_access ? "true" : "false") << ",\n";
    out << "  \"sensor_mode\": \"" << (sc.sensor_mode == SensorMode::Realistic ? "realistic" : "ideal") << "\",\n";
    out << "  \"tick_us\": " << sc.tick_us << ",\n";
    out << "  \"model_fidelity\": \"" << model_fidelity(sc) << "\",\n";
    out << "  \"termination\": \"" << res.termination << "\",\n";
    out << "  \"t_end_s\": " << num(res.t_end_s) << ",\n";
    out << "  \"apogee_m\": " << num(res.apogee_m) << ",\n";
    out << "  \"final_velocity_m_s\": [" << num(res.final_state.v_L.x) << ", " << num(res.final_state.v_L.y) << ", "
        << num(res.final_state.v_L.z) << "],\n";
    out << "  \"final_tilt_deg\": " << num(vtvl::core::tilt_from_vertical(res.final_state.q_LB) * 180.0 / std::numbers::pi)
        << ",\n";
    out << "  \"rejected_commands\": " << res.rejected_commands << ",\n";
    {
        const auto& td = res.touchdown;
        const double deg = 180.0 / std::numbers::pi;
        out << "  \"touchdown\": {\"occurred\": " << (td.occurred ? "true" : "false") << ", \"t_s\": " << num(td.t_s)
            << ", \"vertical_speed_m_s\": " << num(td.vertical_speed_m_s)
            << ", \"horizontal_speed_m_s\": " << num(td.horizontal_speed_m_s) << ", \"tilt_deg\": "
            << num(td.tilt_rad * deg) << ", \"body_rate_deg_s\": " << num(td.body_rate_rad_s * deg)
            << ", \"position_m\": [" << num(td.position_L.x) << ", " << num(td.position_L.y) << ", "
            << num(td.position_L.z) << "], \"site_m\": [" << num(td.site_L.x) << ", " << num(td.site_L.y) << "], \"miss_distance_m\": " << num(td.miss_distance_m())
            << ", \"max_leg_compression_m\": " << num(td.max_compression_m)
            << ", \"bottomed_out\": " << (td.bottomed_out ? "true" : "false") << ", \"outcome\": \""
            << td.outcome << "\", \"within_limits\": " << (td.within_limits ? "true" : "false") << "},\n";
    }
    {
        const FaultSummary f = summarize_faults(sc, res.events);
        out << "  \"fault\": {\"injected\": " << (f.injected ? "true" : "false") << ", \"type\": \"" << json_escape(f.type)
            << "\", \"sensor\": \"" << json_escape(sc.fault.sensor) << "\", \"axis\": \"" << json_escape(sc.fault.axis)
            << "\", \"start_s\": " << num(f.start_s) << ", \"end_s\": " << num(f.end_s)
            << ", \"test_hook\": " << (sc.fault.type == FaultType::NavCorruption ? "true" : "false")
            << ", \"monitor_enabled\": " << (sc.monitor.enabled ? "true" : "false")
            << ", \"detected\": " << (f.detected ? "true" : "false") << ", \"detection_t_s\": " << num(f.detection_t_s)
            << ", \"detection_latency_s\": " << num(f.latency_s()) << ", \"classification\": \""
            << json_escape(f.classification) << "\", \"responses\": [";
        for (std::size_t i = 0; i < f.responses.size(); ++i) {
            out << (i == 0 ? "" : ", ") << '"' << json_escape(f.responses[i]) << '"';
        }
        out << "], \"false_alarms\": " << f.false_alarms
            << ", \"dispersion_detections\": " << f.dispersion_detections << ", \"outcome\": \"" << res.termination << "\"},\n";
    }
    out << "  \"events\": [";
    for (std::size_t i = 0; i < res.events.size(); ++i) {
        out << (i == 0 ? "\n" : ",\n") << "    {\"name\": \"" << json_escape(res.events[i].name)
            << "\", \"t_s\": " << num(res.events[i].t_s) << "}";
    }
    out << (res.events.empty() ? "]\n" : "\n  ]\n");
    out << "}\n";
}

// ---------------------------------------------------------------------------
// Replay file (Phase 10a) and live stream (Phase 10c): shared pieces

ReplaySample replay_sample(const TelemetryRow& r) {
    const auto& s = r.state;
    ReplaySample x{};
    x.t_s = r.t_s;
    x.x_cm_m = r.forces.mass.x_cm_m;
    x.eta = s.eta;
    x.thrust_n = r.forces.engine.thrust_n;
    x.gimbal_pitch_rad = s.gimbal_pitch;
    x.gimbal_yaw_rad = s.gimbal_yaw;
    x.propellant_kg = r.usable_propellant_kg;
    x.tilt_deg = vtvl::core::tilt_from_vertical(s.q_LB) * (180.0 / std::numbers::pi);  // as telemetry.csv
    x.phase = static_cast<int>(r.phase);
    x.engine_mode = static_cast<int>(r.engine_mode);
    x.legs_in_contact = r.forces.contact.legs_in_contact;
    x.r_L = s.r_L;
    x.v_L = s.v_L;
    x.wind_L = r.forces.wind_L;
    x.q_LB = s.q_LB;
    x.compression_m = r.forces.contact.compression_m;
    return x;
}

std::vector<std::string> replay_columns(int legs) {
    std::vector<std::string> c{"t_s",       "phase",         "x_m",          "y_m",
                               "z_m",       "vx_m_s",        "vy_m_s",       "vz_m_s",
                               "qw",        "qx",            "qy",           "qz",
                               "tilt_deg",  "x_cm_m",        "throttle_actual", "engine_mode",
                               "thrust_n",  "gimbal_pitch_actual_rad", "gimbal_yaw_actual_rad",
                               "usable_propellant_kg", "wind_x_m_s", "wind_y_m_s", "wind_z_m_s",
                               "legs_in_contact"};
    for (int k = 0; k < legs; ++k) {
        c.push_back("leg" + std::to_string(k + 1) + "_compression_m");
    }
    for (const char* n : {"est_x_m", "est_y_m", "est_z_m", "est_qw", "est_qx", "est_qy", "est_qz"}) {
        c.emplace_back(n);
    }
    return c;
}

void replay_values(const ReplaySample& s, const ReplayEstimate* e, int legs, std::vector<std::string>& out) {
    out.clear();
    for (double v : {s.t_s}) {
        out.push_back(num(v));
    }
    out.push_back(std::to_string(s.phase));
    for (double v : {s.r_L.x, s.r_L.y, s.r_L.z, s.v_L.x, s.v_L.y, s.v_L.z, s.q_LB.w, s.q_LB.x, s.q_LB.y, s.q_LB.z,
                     s.tilt_deg, s.x_cm_m, s.eta}) {
        out.push_back(num(v));
    }
    out.push_back(std::to_string(s.engine_mode));
    for (double v : {s.thrust_n, s.gimbal_pitch_rad, s.gimbal_yaw_rad, s.propellant_kg, s.wind_L.x, s.wind_L.y,
                     s.wind_L.z}) {
        out.push_back(num(v));
    }
    out.push_back(std::to_string(s.legs_in_contact));
    for (int k = 0; k < legs; ++k) {
        out.push_back(num(s.compression_m[static_cast<std::size_t>(k)]));
    }
    if (e == nullptr) {
        for (int k = 0; k < 7; ++k) {
            out.emplace_back("null");
        }
    } else {
        for (double v : {e->r_L.x, e->r_L.y, e->r_L.z, e->q_LB.w, e->q_LB.x, e->q_LB.y, e->q_LB.z}) {
            out.push_back(num(v));
        }
    }
}

namespace {

// The description of the run shared by replay.json and the stream header.
void write_description(std::ostream& out, const Scenario& sc) {
    const auto& legs = sc.vehicle.legs;
    out << "  \"scenario\": \"" << json_escape(sc.name) << "\",\n";
    out << "  \"vehicle\": \"" << json_escape(sc.vehicle.name) << "\",\n";
    out << "  \"frame\": \"L: x East, y North, z Up, origin at the pad centre; q_LB (w, x, y, z) rotates body "
           "vectors into L; body x along the vehicle axis, up when upright\",\n";
    out << "  \"geometry\": {\n";
    out << "    \"stations\": \"structural x along the body axis, origin at the engine gimbal pivot; a point at "
           "station s is at r_L + R_LB (s - x_cm, y, z)\",\n";
    out << "    \"segments\": [";
    for (int i = 0; i < legs.structure_count; ++i) {
        const auto& g = legs.structure[static_cast<std::size_t>(i)];
        out << (i == 0 ? "" : ", ") << "{\"x_a_m\": " << num(g.x_a_m) << ", \"r_a_m\": " << num(g.r_a_m)
            << ", \"x_b_m\": " << num(g.x_b_m) << ", \"r_b_m\": " << num(g.r_b_m) << "}";
    }
    out << "],\n";
    out << "    \"nozzle_exit_x_m\": " << num(sc.vehicle.engine.nozzle_exit_x_m) << ",\n";
    out << "    \"legs\": {\"count\": " << legs.count << ", \"footprint_radius_m\": " << num(legs.footprint_radius_m)
        << ", \"foot_x_m\": " << num(legs.foot_x_m) << ", \"stroke_m\": " << num(legs.stroke_m)
        << ", \"azimuth_deg\": [";
    for (int i = 0; i < legs.count; ++i) {
        // Foot i at theta = pi/4 + 2 pi i / count from body y toward body z (M-15).
        out << (i == 0 ? "" : ", ") << num(45.0 + 360.0 * i / legs.count);
    }
    out << "]}\n  },\n";
    out << "  \"site_L\": [" << num(sc.guidance.landing.site_x_m) << ", " << num(sc.guidance.landing.site_y_m)
        << ", 0],\n";
    out << "  \"flight_computer\": \""
        << json_escape(sc.fsw_process.empty() ? std::string("in_process") : sc.fsw_process.filename().string())
        << "\",\n";
    // Names by number, as interfaces::FlightPhase and world::EngineMode.
    out << "  \"phase_names\": [\"PadHold\", \"Burn\", \"Coast\", \"Ignition\", \"VerticalRise\", \"PitchOver\", "
           "\"PoweredAscent\", \"Descent\", \"Abort\", \"LandingBurn\", \"TerminalDescent\", \"Landed\"],\n";
    out << "  \"engine_mode_names\": [\"Off\", \"Starting\", \"Running\", \"ShuttingDown\", \"Failed\"],\n";
}

std::string touchdown_json(const TouchdownReport& td) {
    std::ostringstream o;
    o << "{\"occurred\": " << (td.occurred ? "true" : "false") << ", \"t_s\": " << num(td.t_s) << ", \"outcome\": \""
      << json_escape(td.outcome) << "\", \"within_limits\": " << (td.within_limits ? "true" : "false")
      << ", \"vertical_speed_m_s\": " << num(td.vertical_speed_m_s)
      << ", \"horizontal_speed_m_s\": " << num(td.horizontal_speed_m_s)
      << ", \"tilt_deg\": " << num(td.tilt_rad * 180.0 / std::numbers::pi)
      << ", \"max_compression_m\": " << num(td.max_compression_m) << "}";
    return o.str();
}

}  // namespace

void ReplayRecorder::row(const TelemetryRow& r) {
    rows_.push_back(replay_sample(r));
    if (telemetry_ != nullptr) {
        telemetry_->row(r);
    }
}

void ReplayRecorder::event(const SimEvent& e) {
    if (telemetry_ != nullptr) {
        telemetry_->event(e);
    }
}

void ReplayRecorder::record(const NavRecord& r) {
    if (r.nav.valid) {
        estimates_.push_back({r.nav.t_s, r.nav.r_L, r.nav.q_LB});
    }
    if (navigation_ != nullptr) {
        navigation_->record(r);
    }
}

void ReplayRecorder::write(std::ostream& out, const Scenario& sc, const RunResult& res) const {
    const int legs = sc.vehicle.legs.count;
    const std::size_t n = rows_.size();
    out << "{\n  \"schema\": \"vtvl-replay\",\n  \"version\": 1,\n";
    write_description(out, sc);
    out << "  \"termination\": \"" << json_escape(res.termination) << "\",\n";
    out << "  \"t_end_s\": " << num(res.t_end_s) << ",\n";
    out << "  \"events\": [";
    for (std::size_t i = 0; i < res.events.size(); ++i) {
        out << (i == 0 ? "\n    " : ",\n    ") << "{\"t_s\": " << num(res.events[i].t_s) << ", \"name\": \""
            << json_escape(res.events[i].name) << "\"}";
    }
    out << "\n  ],\n";
    out << "  \"touchdown\": " << touchdown_json(res.touchdown) << ",\n";
    out << "  \"samples\": " << n << ",\n";
    out << "  \"series\": {\n";
    // The navigation estimate at each sample: the latest valid estimate at or before
    // its time (absent before navigation is valid, and in ideal-sensor runs).
    const auto cols = replay_columns(legs);
    std::vector<std::vector<std::string>> table(n);
    std::size_t j = 0;
    for (std::size_t i = 0; i < n; ++i) {
        while (j < estimates_.size() && estimates_[j].t_s <= rows_[i].t_s + 1e-9) {
            ++j;
        }
        replay_values(rows_[i], j == 0 ? nullptr : &estimates_[j - 1], legs, table[i]);
    }
    for (std::size_t c = 0; c < cols.size(); ++c) {
        out << "    \"" << cols[c] << "\": [";
        for (std::size_t i = 0; i < n; ++i) {
            out << (i == 0 ? "" : ",") << table[i][c];
        }
        out << "]" << (c + 1 == cols.size() ? "\n" : ",\n");
    }
    out << "  }\n}\n";
}

// ---------------------------------------------------------------------------
// Live stream (Phase 10c)

StreamWriter::StreamWriter(std::FILE* out, const Scenario& sc, TelemetrySink* telemetry, NavigationSink* navigation)
    : out_(out), legs_(sc.vehicle.legs.count), telemetry_(telemetry), navigation_(navigation) {
    std::ostringstream h;
    h << "{\n  \"type\": \"header\",\n  \"schema\": \"vtvl-stream\",\n  \"version\": 1,\n";
    write_description(h, sc);
    const auto& e = sc.vehicle.engine;
    h << "  \"thrust_vacuum_max_n\": " << num(e.mass_flow_max_kg_s * e.isp_vacuum_s * 9.80665) << ",\n";
    h << "  \"sample_period_s\": " << num(static_cast<double>(sc.telemetry_period_ticks * sc.tick_us) * 1e-6) << ",\n";
    h << "  \"max_time_s\": " << num(sc.max_time_s) << ",\n";
    h << "  \"columns\": [";
    const auto cols = replay_columns(legs_);
    for (std::size_t c = 0; c < cols.size(); ++c) {
        h << (c == 0 ? "\"" : ", \"") << cols[c] << "\"";
    }
    h << "]\n}";
    std::string text = h.str();
    std::string one;  // one line: the newlines of the pretty form removed
    for (char ch : text) {
        if (ch != '\n') {
            one.push_back(ch);
        }
    }
    line(one);
}

void StreamWriter::line(const std::string& s) {
    std::fwrite(s.data(), 1, s.size(), out_);
    std::fputc('\n', out_);
    std::fflush(out_);
}

void StreamWriter::emit_pending() {
    if (!pending_) {
        return;
    }
    // The estimate for the pending sample: the latest at or before its time.
    std::size_t used = 0;
    while (used < queue_.size() && queue_[used].t_s <= pending_sample_.t_s + 1e-9) {
        estimate_ = queue_[used];
        have_estimate_ = true;
        ++used;
    }
    queue_.erase(queue_.begin(), queue_.begin() + static_cast<std::ptrdiff_t>(used));
    replay_values(pending_sample_, have_estimate_ ? &estimate_ : nullptr, legs_, values_);
    std::string s = "{\"type\": \"sample\", \"v\": [";
    for (std::size_t i = 0; i < values_.size(); ++i) {
        s += (i == 0 ? "" : ",") + values_[i];
    }
    s += "]}";
    line(s);
    pending_ = false;
}

void StreamWriter::row(const TelemetryRow& r) {
    emit_pending();  // every estimate up to the previous sample's time has arrived by now
    pending_sample_ = replay_sample(r);
    pending_ = true;
    if (telemetry_ != nullptr) {
        telemetry_->row(r);
    }
}

void StreamWriter::event(const SimEvent& e) {
    line("{\"type\": \"event\", \"t_s\": " + num(e.t_s) + ", \"name\": \"" + json_escape(e.name) + "\"}");
    if (telemetry_ != nullptr) {
        telemetry_->event(e);
    }
}

void StreamWriter::record(const NavRecord& r) {
    if (r.nav.valid) {
        queue_.push_back({r.nav.t_s, r.nav.r_L, r.nav.q_LB});
    }
    if (navigation_ != nullptr) {
        navigation_->record(r);
    }
}

void StreamWriter::finish(const RunResult& res) {
    emit_pending();
    line("{\"type\": \"end\", \"termination\": \"" + json_escape(res.termination) + "\", \"t_end_s\": " +
         num(res.t_end_s) + ", \"touchdown\": " + touchdown_json(res.touchdown) + "}");
}

}  // namespace vtvl::sim
