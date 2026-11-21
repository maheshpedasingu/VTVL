#include "sim/telemetry.hpp"

#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <string>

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
    std::string f = "3-DOF point mass; flat Earth; ";
    f += (sc.atmosphere.model == world::AtmosphereModel::Ussa1976) ? "USSA-1976 atmosphere 0-86 km; "
                                                                    : "no atmosphere; ";
    f += (sc.engine_dynamics == world::EngineDynamics::FirstOrder)
             ? "engine: first-order throttle lag, slew limit, ignition delay, pressure thrust; "
             : "engine: instant throttle, pressure thrust; ";
    f += "drag: axial C_D(Mach) PLACEHOLDER table; no wind";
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
            "pressure_pa,density_kg_m3,mach,dynamic_pressure_pa,drag_n,on_pad,final\n";
}

void CsvTelemetry::row(const TelemetryRow& r) {
    const auto& s = r.state;
    out_ << num(r.t_s) << ',' << r.tick << ',' << static_cast<int>(r.phase) << ',' << num(s.r_L.x) << ','
         << num(s.r_L.y) << ',' << num(s.r_L.z) << ',' << num(s.v_L.x) << ',' << num(s.v_L.y) << ',' << num(s.v_L.z)
         << ',' << num(s.m_kg) << ',' << num(r.usable_propellant_kg) << ',' << num(r.throttle_cmd) << ','
         << num(r.throttle_target) << ',' << num(s.eta) << ',' << static_cast<int>(r.engine_mode) << ','
         << num(r.forces.engine.thrust_n) << ',' << num(r.forces.engine.mass_flow_kg_s) << ','
         << num(r.forces.atmosphere.pressure_pa) << ',' << num(r.forces.atmosphere.density_kg_m3) << ','
         << num(r.forces.drag.mach) << ',' << num(r.forces.drag.dynamic_pressure_pa) << ','
         << num(vtvl::core::norm(r.forces.drag.force_L)) << ',' << (r.on_pad ? 1 : 0) << ',' << (r.final_row ? 1 : 0)
         << '\n';
}

void write_run_json(std::ostream& out, const Scenario& sc, const RunResult& res) {
    out << "{\n";
    out << "  \"schema\": \"vtvl.run\",\n";
    out << "  \"schema_version\": 1,\n";
    out << "  \"vtvl_version\": \"" << kVtvlVersion << "\",\n";
    out << "  \"git_commit\": \"" << kGitCommit << "\",\n";
    out << "  \"git_dirty_at_configure\": " << (kGitDirty ? "true" : "false") << ",\n";
    out << "  \"scenario_name\": \"" << json_escape(sc.name) << "\",\n";
    out << "  \"scenario_file\": \"" << json_escape(sc.scenario_path.generic_string()) << "\",\n";
    out << "  \"scenario_fnv1a64\": \"" << hex64(sc.scenario_hash) << "\",\n";
    out << "  \"vehicle_name\": \"" << json_escape(sc.vehicle.name) << "\",\n";
    out << "  \"vehicle_fnv1a64\": \"" << hex64(sc.vehicle_hash) << "\",\n";
    out << "  \"seed\": " << sc.seed << ",\n";
    out << "  \"truth_access\": " << (sc.truth_access ? "true" : "false") << ",\n";
    out << "  \"tick_us\": " << sc.tick_us << ",\n";
    out << "  \"model_fidelity\": \"" << model_fidelity(sc) << "\",\n";
    out << "  \"termination\": \"" << res.termination << "\",\n";
    out << "  \"t_end_s\": " << num(res.t_end_s) << ",\n";
    out << "  \"apogee_m\": " << num(res.apogee_m) << ",\n";
    out << "  \"final_velocity_m_s\": [" << num(res.final_state.v_L.x) << ", " << num(res.final_state.v_L.y) << ", "
        << num(res.final_state.v_L.z) << "],\n";
    out << "  \"rejected_commands\": " << res.rejected_commands << ",\n";
    out << "  \"events\": [";
    for (std::size_t i = 0; i < res.events.size(); ++i) {
        out << (i == 0 ? "\n" : ",\n") << "    {\"name\": \"" << json_escape(res.events[i].name)
            << "\", \"t_s\": " << num(res.events[i].t_s) << "}";
    }
    out << (res.events.empty() ? "]\n" : "\n  ]\n");
    out << "}\n";
}

}  // namespace vtvl::sim
