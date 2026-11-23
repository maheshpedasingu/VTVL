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
// Replay file (Phase 10a)

void ReplayRecorder::row(const TelemetryRow& r) {
    const auto& s = r.state;
    Sample x{};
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
    rows_.push_back(x);
    if (telemetry_ != nullptr) {
        telemetry_->row(r);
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

namespace {

template <class F>
void series(std::ostream& out, const char* name, std::size_t n, F value, bool last = false) {
    out << "    \"" << name << "\": [";
    for (std::size_t i = 0; i < n; ++i) {
        out << (i == 0 ? "" : ",") << value(i);
    }
    out << "]" << (last ? "\n" : ",\n");
}

}  // namespace

void ReplayRecorder::write(std::ostream& out, const Scenario& sc, const RunResult& res) const {
    const auto& legs = sc.vehicle.legs;
    const std::size_t n = rows_.size();
    out << "{\n  \"schema\": \"vtvl-replay\",\n  \"version\": 1,\n";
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
    out << "  \"site_L\": [" << num(res.touchdown.site_L.x) << ", " << num(res.touchdown.site_L.y) << ", "
        << num(res.touchdown.site_L.z) << "],\n";
    out << "  \"flight_computer\": \""
        << json_escape(sc.fsw_process.empty() ? std::string("in_process") : sc.fsw_process.filename().string())
        << "\",\n";
    out << "  \"termination\": \"" << json_escape(res.termination) << "\",\n";
    out << "  \"t_end_s\": " << num(res.t_end_s) << ",\n";
    // Names by number, as interfaces::FlightPhase and world::EngineMode.
    out << "  \"phase_names\": [\"PadHold\", \"Burn\", \"Coast\", \"Ignition\", \"VerticalRise\", \"PitchOver\", "
           "\"PoweredAscent\", \"Descent\", \"Abort\", \"LandingBurn\", \"TerminalDescent\", \"Landed\"],\n";
    out << "  \"engine_mode_names\": [\"Off\", \"Starting\", \"Running\", \"ShuttingDown\", \"Failed\"],\n";
    out << "  \"events\": [";
    for (std::size_t i = 0; i < res.events.size(); ++i) {
        out << (i == 0 ? "\n    " : ",\n    ") << "{\"t_s\": " << num(res.events[i].t_s) << ", \"name\": \""
            << json_escape(res.events[i].name) << "\"}";
    }
    out << "\n  ],\n";
    const auto& td = res.touchdown;
    out << "  \"touchdown\": {\"occurred\": " << (td.occurred ? "true" : "false") << ", \"t_s\": " << num(td.t_s)
        << ", \"outcome\": \"" << json_escape(td.outcome) << "\", \"within_limits\": "
        << (td.within_limits ? "true" : "false") << ", \"vertical_speed_m_s\": " << num(td.vertical_speed_m_s)
        << ", \"horizontal_speed_m_s\": " << num(td.horizontal_speed_m_s)
        << ", \"tilt_deg\": " << num(td.tilt_rad * 180.0 / std::numbers::pi)
        << ", \"max_compression_m\": " << num(td.max_compression_m) << "},\n";
    out << "  \"samples\": " << n << ",\n";
    out << "  \"series\": {\n";
    const auto& R = rows_;
    series(out, "t_s", n, [&](std::size_t i) { return num(R[i].t_s); });
    series(out, "phase", n, [&](std::size_t i) { return std::to_string(R[i].phase); });
    series(out, "x_m", n, [&](std::size_t i) { return num(R[i].r_L.x); });
    series(out, "y_m", n, [&](std::size_t i) { return num(R[i].r_L.y); });
    series(out, "z_m", n, [&](std::size_t i) { return num(R[i].r_L.z); });
    series(out, "vx_m_s", n, [&](std::size_t i) { return num(R[i].v_L.x); });
    series(out, "vy_m_s", n, [&](std::size_t i) { return num(R[i].v_L.y); });
    series(out, "vz_m_s", n, [&](std::size_t i) { return num(R[i].v_L.z); });
    series(out, "qw", n, [&](std::size_t i) { return num(R[i].q_LB.w); });
    series(out, "qx", n, [&](std::size_t i) { return num(R[i].q_LB.x); });
    series(out, "qy", n, [&](std::size_t i) { return num(R[i].q_LB.y); });
    series(out, "qz", n, [&](std::size_t i) { return num(R[i].q_LB.z); });
    series(out, "tilt_deg", n, [&](std::size_t i) { return num(R[i].tilt_deg); });
    series(out, "x_cm_m", n, [&](std::size_t i) { return num(R[i].x_cm_m); });
    series(out, "throttle_actual", n, [&](std::size_t i) { return num(R[i].eta); });
    series(out, "engine_mode", n, [&](std::size_t i) { return std::to_string(R[i].engine_mode); });
    series(out, "thrust_n", n, [&](std::size_t i) { return num(R[i].thrust_n); });
    series(out, "gimbal_pitch_actual_rad", n, [&](std::size_t i) { return num(R[i].gimbal_pitch_rad); });
    series(out, "gimbal_yaw_actual_rad", n, [&](std::size_t i) { return num(R[i].gimbal_yaw_rad); });
    series(out, "usable_propellant_kg", n, [&](std::size_t i) { return num(R[i].propellant_kg); });
    series(out, "wind_x_m_s", n, [&](std::size_t i) { return num(R[i].wind_L.x); });
    series(out, "wind_y_m_s", n, [&](std::size_t i) { return num(R[i].wind_L.y); });
    series(out, "wind_z_m_s", n, [&](std::size_t i) { return num(R[i].wind_L.z); });
    series(out, "legs_in_contact", n, [&](std::size_t i) { return std::to_string(R[i].legs_in_contact); });
    for (int k = 0; k < legs.count; ++k) {
        const std::string name = "leg" + std::to_string(k + 1) + "_compression_m";
        series(out, name.c_str(), n,
               [&](std::size_t i) { return num(R[i].compression_m[static_cast<std::size_t>(k)]); });
    }
    // The navigation estimate at each sample: the latest valid estimate at or before
    // its time (absent before navigation is valid, and in ideal-sensor runs).
    std::vector<std::ptrdiff_t> pick(n, -1);
    std::size_t j = 0;
    for (std::size_t i = 0; i < n; ++i) {
        while (j < estimates_.size() && estimates_[j].t_s <= R[i].t_s + 1e-9) {
            ++j;
        }
        pick[i] = j == 0 ? -1 : static_cast<std::ptrdiff_t>(j - 1);
    }
    const auto est = [&](std::size_t i, auto get) {
        return pick[i] < 0 ? std::string("null") : num(get(estimates_[static_cast<std::size_t>(pick[i])]));
    };
    series(out, "est_x_m", n, [&](std::size_t i) { return est(i, [](const Estimate& e) { return e.r_L.x; }); });
    series(out, "est_y_m", n, [&](std::size_t i) { return est(i, [](const Estimate& e) { return e.r_L.y; }); });
    series(out, "est_z_m", n, [&](std::size_t i) { return est(i, [](const Estimate& e) { return e.r_L.z; }); });
    series(out, "est_qw", n, [&](std::size_t i) { return est(i, [](const Estimate& e) { return e.q_LB.w; }); });
    series(out, "est_qx", n, [&](std::size_t i) { return est(i, [](const Estimate& e) { return e.q_LB.x; }); });
    series(out, "est_qy", n, [&](std::size_t i) { return est(i, [](const Estimate& e) { return e.q_LB.y; }); });
    series(
        out, "est_qz", n, [&](std::size_t i) { return est(i, [](const Estimate& e) { return e.q_LB.z; }); }, true);
    out << "  }\n}\n";
}

}  // namespace vtvl::sim
