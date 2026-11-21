#include "sim/scenario.hpp"

#include <cmath>
#include <cstdint>
#include <numbers>
#include <fstream>
#include <sstream>
#include <string>

#include "core/constants.hpp"
#include "sim/toml_subset.hpp"

namespace vtvl::sim {
namespace {

std::string read_file(const std::filesystem::path& p) {
    std::ifstream f(p, std::ios::binary);
    if (!f) {
        throw ConfigError("cannot open file '" + p.string() + "'");
    }
    std::ostringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

void check(bool ok, const TomlDocument& doc, const std::string& key, const std::string& rule) {
    if (!ok) {
        throw ConfigError(doc.source() + ": key '" + key + "' " + rule);
    }
}

core::Vec3 vec3(const TomlDocument& doc, const std::string& key) {
    const auto a = doc.number_array(key, 3);
    return {a[0], a[1], a[2]};
}

VehicleParams load_vehicle(const TomlDocument& v) {
    VehicleParams out;
    out.name = v.string("name");
    check(v.integer("schema_version") == 1, v, "schema_version", "must be 1");
    out.dry_mass_kg = v.number("mass.dry_structure_kg") + v.number("mass.engine_kg") + v.number("mass.legs_kg") +
                      v.number("mass.rcs_gas_kg");
    out.propellant_capacity_kg = v.number("propellant.total_kg");
    out.propellant_residual_kg = v.number("propellant.residual_kg");
    out.engine.isp_vacuum_s = v.number("engine.isp_vacuum_s");
    out.engine.mass_flow_max_kg_s = v.number("engine.mass_flow_max_kg_s");
    out.engine.throttle_min = v.number("engine.throttle_min");
    out.engine.throttle_max = v.number("engine.throttle_max");
    out.engine.nozzle_exit_area_m2 = v.number("engine.nozzle_exit_area_m2");
    out.engine.throttle_time_constant_s = v.number("engine.throttle_time_constant_s");
    out.engine.throttle_slew_rate_per_s = v.number("engine.throttle_slew_rate_per_s");
    out.engine.ignition_delay_s = v.number("engine.ignition_delay_s");
    out.engine.shutdown_complete_throttle = v.number("engine.shutdown_complete_throttle");
    // Reference area: the circular cross-section, computed, never typed twice.
    const double radius = v.number("geometry.outer_radius_m");
    out.drag.reference_area_m2 = std::numbers::pi * radius * radius;
    out.drag.mach = v.number_array("aero.cd_mach");
    out.drag.cd = v.number_array("aero.cd");
    // The vehicle file also records standard gravity for the Python tools; it
    // must equal the defined constant used by the C++ code.
    check(v.number("environment.standard_gravity_m_s2") == core::kStandardGravity, v,
          "environment.standard_gravity_m_s2", "must equal the defined value 9.80665");

    check(out.dry_mass_kg > 0.0, v, "mass.*", "dry mass must be positive");
    check(out.propellant_residual_kg >= 0.0 && out.propellant_residual_kg < out.propellant_capacity_kg, v,
          "propellant.residual_kg", "must be >= 0 and below propellant.total_kg");
    check(out.engine.isp_vacuum_s > 0.0, v, "engine.isp_vacuum_s", "must be positive");
    check(out.engine.mass_flow_max_kg_s > 0.0, v, "engine.mass_flow_max_kg_s", "must be positive");
    check(out.engine.throttle_min > 0.0 && out.engine.throttle_min <= out.engine.throttle_max &&
              out.engine.throttle_max <= 1.0,
          v, "engine.throttle_min/max", "must satisfy 0 < min <= max <= 1");
    check(out.engine.nozzle_exit_area_m2 >= 0.0, v, "engine.nozzle_exit_area_m2", "must be >= 0");
    check(out.engine.throttle_time_constant_s > 0.0, v, "engine.throttle_time_constant_s", "must be positive");
    check(out.engine.throttle_slew_rate_per_s > 0.0, v, "engine.throttle_slew_rate_per_s", "must be positive");
    check(out.engine.ignition_delay_s >= 0.0, v, "engine.ignition_delay_s", "must be >= 0");
    check(out.engine.shutdown_complete_throttle > 0.0 && out.engine.shutdown_complete_throttle < 0.01, v,
          "engine.shutdown_complete_throttle", "must be in (0, 0.01)");
    check(radius > 0.0, v, "geometry.outer_radius_m", "must be positive");
    check(out.drag.mach.size() == out.drag.cd.size(), v, "aero.cd", "must have one value per entry of aero.cd_mach");
    for (std::size_t i = 0; i < out.drag.mach.size(); ++i) {
        check(out.drag.cd[i] >= 0.0, v, "aero.cd", "values must be >= 0");
        check(i == 0 || out.drag.mach[i] > out.drag.mach[i - 1], v, "aero.cd_mach", "must be strictly increasing");
    }
    // The vehicle file holds data for later phases (legs, RCS, geometry), so
    // unread keys are expected there. Only the scenario file is strict.
    return out;
}

}  // namespace

std::uint64_t fnv1a64(const std::string& bytes) {
    std::uint64_t h = 14695981039346656037ULL;  // FNV offset basis (FNV specification)
    for (const char c : bytes) {
        h ^= static_cast<std::uint8_t>(c);
        h *= 1099511628211ULL;  // FNV 64-bit prime
    }
    return h;
}

Scenario load_scenario(const std::filesystem::path& scenario_file) {
    Scenario s;
    s.scenario_path = scenario_file;
    const std::string scenario_text = read_file(scenario_file);
    s.scenario_hash = fnv1a64(scenario_text);
    const TomlDocument doc = TomlDocument::parse(scenario_text, scenario_file.string());

    check(doc.integer("schema_version") == 1, doc, "schema_version", "must be 1");
    s.name = doc.string("name");
    s.seed = doc.integer("seed");

    // Vehicle file path is relative to the scenario file's folder.
    s.vehicle_path = scenario_file.parent_path() / doc.string("vehicle_file");
    const std::string vehicle_text = read_file(s.vehicle_path);
    s.vehicle_hash = fnv1a64(vehicle_text);
    s.vehicle = load_vehicle(TomlDocument::parse(vehicle_text, s.vehicle_path.string()));

    // [simulation]
    s.tick_us = doc.integer("simulation.tick_us");
    check(s.tick_us > 0, doc, "simulation.tick_us", "must be a positive integer (microseconds)");
    s.max_time_s = doc.number("simulation.max_time_s");
    check(s.max_time_s > 0.0, doc, "simulation.max_time_s", "must be positive");
    s.fsw_period_ticks = doc.integer("simulation.fsw_period_ticks");
    check(s.fsw_period_ticks >= 1, doc, "simulation.fsw_period_ticks", "must be >= 1");
    s.telemetry_period_ticks = doc.integer("simulation.telemetry_period_ticks");
    check(s.telemetry_period_ticks >= 1, doc, "simulation.telemetry_period_ticks", "must be >= 1");
    s.event_time_tolerance_s = doc.number("simulation.event_time_tolerance_s");
    check(s.event_time_tolerance_s > 0.0 && s.event_time_tolerance_s < 1e-3, doc,
          "simulation.event_time_tolerance_s", "must be in (0, 1e-3)");
    s.truth_access = doc.boolean("simulation.truth_access");

    // [environment]
    const std::string g = doc.string("environment.gravity_model");
    if (g == "none") {
        s.gravity.model = world::GravityModel::None;
    } else if (g == "constant") {
        s.gravity.model = world::GravityModel::Constant;
    } else if (g == "inverse_square") {
        s.gravity.model = world::GravityModel::InverseSquare;
    } else {
        check(false, doc, "environment.gravity_model", "must be \"none\", \"constant\" or \"inverse_square\"");
    }
    s.gravity.earth_radius_m = doc.number("environment.earth_radius_m");
    check(s.gravity.earth_radius_m > 6.0e6 && s.gravity.earth_radius_m < 6.5e6, doc, "environment.earth_radius_m",
          "must be an Earth radius in metres (6.0e6 to 6.5e6)");
    const std::string atm = doc.string("environment.atmosphere_model");
    if (atm == "none") {
        s.atmosphere.model = world::AtmosphereModel::None;
    } else if (atm == "ussa1976") {
        s.atmosphere.model = world::AtmosphereModel::Ussa1976;
    } else {
        check(false, doc, "environment.atmosphere_model", "must be \"none\" or \"ussa1976\"");
    }
    s.atmosphere.earth_radius_m = s.gravity.earth_radius_m;  // one r0 for gravity and atmosphere

    // [engine_model]
    const std::string dyn = doc.string("engine_model.dynamics");
    if (dyn == "instant") {
        s.engine_dynamics = world::EngineDynamics::Instant;
    } else if (dyn == "first_order") {
        s.engine_dynamics = world::EngineDynamics::FirstOrder;
        // Ignition happens on a tick boundary: the delay must be a whole number of ticks.
        const double delay_ticks = s.vehicle.engine.ignition_delay_s * 1.0e6 / static_cast<double>(s.tick_us);
        check(std::abs(delay_ticks - std::round(delay_ticks)) < 1e-9, doc, "simulation.tick_us",
              "must divide the vehicle's engine.ignition_delay_s exactly");
    } else {
        check(false, doc, "engine_model.dynamics", "must be \"instant\" or \"first_order\"");
    }

    // [initial_state]
    s.initial.r_L = vec3(doc, "initial_state.position_m");
    s.initial.v_L = vec3(doc, "initial_state.velocity_m_s");
    s.initial_propellant_kg = doc.number("initial_state.propellant_kg");
    check(s.initial_propellant_kg >= 0.0 && s.initial_propellant_kg <= s.vehicle.propellant_capacity_kg, doc,
          "initial_state.propellant_kg", "must be between 0 and the vehicle's propellant.total_kg");
    s.initial.m_kg = s.vehicle.dry_mass_kg + s.initial_propellant_kg;
    s.initial_on_pad = doc.boolean("initial_state.on_pad");
    check(!s.initial_on_pad || (s.initial.r_L.z == 0.0 && core::norm(s.initial.v_L) == 0.0), doc,
          "initial_state.on_pad", "requires position z = 0 and zero velocity");
    check(s.initial.r_L.z >= 0.0, doc, "initial_state.position_m", "z must not be below the ground (z >= 0)");

    // [flight_program]
    check(doc.string("flight_program.type") == "open_loop_hop", doc, "flight_program.type",
          "must be \"open_loop_hop\" (the only Phase 2 program)");
    s.program.ignition_time_s = doc.number("flight_program.ignition_time_s");
    s.program.burn_duration_s = doc.number("flight_program.burn_duration_s");
    s.program.throttle = doc.number("flight_program.throttle");
    s.program.thrust_dir_L = vec3(doc, "flight_program.thrust_direction");
    check(s.program.ignition_time_s >= 0.0, doc, "flight_program.ignition_time_s", "must be >= 0");
    check(s.program.burn_duration_s >= 0.0, doc, "flight_program.burn_duration_s", "must be >= 0");
    check(s.program.throttle >= s.vehicle.engine.throttle_min && s.program.throttle <= s.vehicle.engine.throttle_max,
          doc, "flight_program.throttle", "must be inside the vehicle's throttle range");
    check(std::abs(core::norm(s.program.thrust_dir_L) - 1.0) < 1e-9, doc, "flight_program.thrust_direction",
          "must be a unit vector");

    const auto unused = doc.unused_keys();
    if (!unused.empty()) {
        std::string list;
        for (const auto& k : unused) {
            list += (list.empty() ? "" : ", ") + k;
        }
        throw ConfigError(doc.source() + ": unknown key(s): " + list + " (check for typos)");
    }
    return s;
}

}  // namespace vtvl::sim
