#include "sim/scenario.hpp"

#include <cmath>
#include <cstdint>
#include <numbers>
#include <fstream>
#include <sstream>
#include <initializer_list>
#include <string>
#include <utility>

#include "core/constants.hpp"
#include "core/frames.hpp"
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
    // Mass model (M-7). Shapes as documented in h1.toml and python/vtvl/vehicle_h1.py.
    const double radius = v.number("geometry.outer_radius_m");
    {
        const double x0 = v.number("mass.dry_structure_x_start_m");
        const double x1 = v.number("mass.dry_structure_x_end_m");
        auto& f = out.mass_model.fixed;
        f[0] = world::thin_shell(v.number("mass.dry_structure_kg"), 0.5 * (x0 + x1), radius, x1 - x0);
        f[1] = world::solid_cylinder(v.number("mass.engine_kg"), v.number("mass.engine_x_m"),
                                     v.number("mass.engine_radius_m"), v.number("mass.engine_length_m"));
        f[2] = world::thin_shell(v.number("mass.legs_kg"), v.number("mass.legs_x_m"), radius,
                                 v.number("mass.legs_length_m"));
        f[3] = world::solid_cylinder(v.number("mass.rcs_gas_kg"), v.number("mass.rcs_gas_x_m"),
                                     v.number("mass.rcs_tank_radius_m"), v.number("mass.rcs_tank_length_m"));
        const double of = v.number("propellant.oxidiser_to_fuel_ratio");
        check(of > 0.0, v, "propellant.oxidiser_to_fuel_ratio", "must be positive");
        out.mass_model.tanks[0] = {of / (1.0 + of), v.number("propellant.oxidiser_density_kg_m3"),
                                   v.number("propellant.oxidiser_tank_bottom_x_m")};
        out.mass_model.tanks[1] = {1.0 / (1.0 + of), v.number("propellant.fuel_density_kg_m3"),
                                   v.number("propellant.fuel_tank_bottom_x_m")};
        out.mass_model.tank_inner_radius_m = v.number("propellant.tank_inner_radius_m");
        out.dry_mass_kg = 0.0;
        for (const auto& part : f) {
            check(part.mass_kg >= 0.0, v, "mass.*", "part masses must be >= 0");
            out.dry_mass_kg += part.mass_kg;
        }
        check(out.mass_model.tank_inner_radius_m > 0.0 && out.mass_model.tank_inner_radius_m < radius, v,
              "propellant.tank_inner_radius_m", "must be positive and below geometry.outer_radius_m");
        for (const auto& t : out.mass_model.tanks) {
            check(t.density_kg_m3 > 0.0, v, "propellant.*_density_kg_m3", "must be positive");
        }
    }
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
    out.engine.nozzle_exit_x_m = v.number("engine.nozzle_exit_x_m");
    out.engine.gimbal_limit_rad = v.number("engine.gimbal_limit_deg") * std::numbers::pi / 180.0;
    out.engine.gimbal_rate_limit_rad_s = v.number("engine.gimbal_rate_limit_deg_s") * std::numbers::pi / 180.0;
    out.engine.gimbal_time_constant_s = v.number("engine.gimbal_time_constant_s");
    check(out.engine.gimbal_rate_limit_rad_s > 0.0 && out.engine.gimbal_time_constant_s > 0.0, v,
          "engine.gimbal_*", "rate limit and time constant must be positive");
    // RCS (PRP-06). The model assumes two thrusters per roll direction.
    check(v.number("rcs.thrusters_per_roll_direction") == 2.0, v, "rcs.thrusters_per_roll_direction",
          "must be 2 (the model fires a pair per direction)");
    out.rcs.thrust_n = v.number("rcs.thruster_force_n");
    out.rcs.arm_m = v.number("rcs.moment_arm_m");
    out.rcs.isp_s = v.number("rcs.isp_s");
    out.rcs.min_on_time_s = v.number("rcs.min_on_time_s");
    out.rcs.nominal_gas_kg = v.number("mass.rcs_gas_kg");
    check(out.rcs.thrust_n > 0.0 && out.rcs.arm_m > 0.0 && out.rcs.isp_s > 0.0 && out.rcs.min_on_time_s >= 0.0, v,
          "rcs.*", "thrust, arm and Isp must be positive; min_on_time_s >= 0");
    // Reference area: the circular cross-section, computed, never typed twice.
    out.aero.reference_area_m2 = std::numbers::pi * radius * radius;
    out.aero.mach = v.number_array("aero.cd_mach");
    out.aero.cd = v.number_array("aero.cd");
    out.aero.normal_force_slope_per_rad = v.number("aero.normal_force_slope_per_rad");
    out.aero.center_of_pressure_x_m = v.number("aero.center_of_pressure_x_m");
    out.aero.crossflow_drag_coefficient = v.number("aero.crossflow_drag_coefficient");
    out.aero.planform_area_m2 = 2.0 * radius * v.number("geometry.length_m");
    check(out.aero.crossflow_drag_coefficient >= 0.0, v, "aero.crossflow_drag_coefficient", "must be >= 0");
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
    check(out.aero.mach.size() == out.aero.cd.size(), v, "aero.cd", "must have one value per entry of aero.cd_mach");
    for (std::size_t i = 0; i < out.aero.mach.size(); ++i) {
        check(out.aero.cd[i] >= 0.0, v, "aero.cd", "values must be >= 0");
        check(i == 0 || out.aero.mach[i] > out.aero.mach[i - 1], v, "aero.cd_mach", "must be strictly increasing");
    }
    check(out.aero.normal_force_slope_per_rad >= 0.0, v, "aero.normal_force_slope_per_rad", "must be >= 0");
    check(out.engine.gimbal_limit_rad > 0.0 && out.engine.gimbal_limit_rad < std::numbers::pi / 4.0, v,
          "engine.gimbal_limit_deg", "must be in (0, 45)");
    check(out.engine.nozzle_exit_x_m <= 0.0, v, "engine.nozzle_exit_x_m", "must be <= 0 (exit below the pivot)");
    // Sensors (Phase 5). Rates and delays are converted to ticks in load_scenario.
    {
        auto& sp = out.sensors;
        out.imu_rate_hz = v.number("imu.sample_rate_hz");
        out.imu_delay_s = v.number("imu.delay_s");
        sp.imu.accel = {v.number("imu.accel_vrw_m_s_sqrt_s"), v.number("imu.accel_bias_sigma_m_s2"),
                        v.number("imu.accel_bias_rw_m_s2_sqrt_s"), v.number("imu.accel_scale_factor_sigma"),
                        v.number("imu.accel_misalignment_sigma_rad")};
        sp.imu.gyro = {v.number("imu.gyro_arw_rad_sqrt_s"), v.number("imu.gyro_bias_sigma_rad_s"),
                       v.number("imu.gyro_bias_rw_rad_s_sqrt_s"), v.number("imu.gyro_scale_factor_sigma"),
                       v.number("imu.gyro_misalignment_sigma_rad")};
        out.baro_rate_hz = v.number("barometer.sample_rate_hz");
        out.baro_delay_s = v.number("barometer.delay_s");
        sp.baro.noise_sigma = v.number("barometer.noise_sigma_pa");
        sp.baro.bias_sigma = v.number("barometer.bias_sigma_pa");
        out.altimeter_rate_hz = v.number("altimeter.sample_rate_hz");
        out.altimeter_delay_s = v.number("altimeter.delay_s");
        sp.altimeter.noise_sigma = v.number("altimeter.noise_sigma_m");
        sp.altimeter.noise_per_metre = v.number("altimeter.noise_per_metre");
        sp.altimeter.max_range_m = v.number("altimeter.max_range_m");
        sp.altimeter.max_beam_angle_rad = v.number("altimeter.max_beam_angle_deg") * std::numbers::pi / 180.0;
        sp.altimeter.mount_x_m = v.number("altimeter.mount_x_m");
        out.gnss_rate_hz = v.number("gnss.sample_rate_hz");
        out.gnss_delay_s = v.number("gnss.delay_s");
        sp.gnss.horizontal_sigma_m = v.number("gnss.horizontal_sigma_m");
        sp.gnss.vertical_sigma_m = v.number("gnss.vertical_sigma_m");
        sp.gnss.velocity_sigma_m_s = v.number("gnss.velocity_sigma_m_s");
        sp.propellant.noise_sigma = v.number("propellant_gauge.noise_sigma_kg");
        for (const double x : {sp.imu.accel.white_noise, sp.imu.accel.bias_sigma, sp.imu.accel.bias_random_walk,
                               sp.imu.accel.scale_factor_sigma, sp.imu.accel.misalignment_sigma,
                               sp.imu.gyro.white_noise, sp.imu.gyro.bias_sigma, sp.imu.gyro.bias_random_walk,
                               sp.imu.gyro.scale_factor_sigma, sp.imu.gyro.misalignment_sigma, sp.baro.noise_sigma,
                               sp.baro.bias_sigma, sp.altimeter.noise_sigma, sp.altimeter.noise_per_metre,
                               sp.gnss.horizontal_sigma_m, sp.gnss.vertical_sigma_m, sp.gnss.velocity_sigma_m_s,
                               sp.propellant.noise_sigma}) {
            check(x >= 0.0 && std::isfinite(x), v, "sensor error parameters", "must be finite and >= 0");
        }
        check(sp.altimeter.max_range_m > 0.0, v, "altimeter.max_range_m", "must be positive");
        sp.alignment = {v.number("pad_alignment.position_sigma_m"), v.number("pad_alignment.velocity_sigma_m_s"),
                        v.number("pad_alignment.tilt_sigma_rad"), v.number("pad_alignment.heading_sigma_rad")};
    }
    // Navigation filter configuration (flight software).
    {
        auto& n = out.navigation;
        n.accel_vrw = v.number("navigation.accel_vrw_m_s_sqrt_s");
        n.accel_bias_sigma = v.number("navigation.accel_bias_sigma_m_s2");
        n.accel_bias_rw = v.number("navigation.accel_bias_rw_m_s2_sqrt_s");
        n.accel_scale_factor_sigma = v.number("navigation.accel_scale_factor_sigma");
        n.accel_misalignment_sigma = v.number("navigation.accel_misalignment_sigma_rad");
        n.gyro_arw = v.number("navigation.gyro_arw_rad_sqrt_s");
        n.gyro_bias_sigma = v.number("navigation.gyro_bias_sigma_rad_s");
        n.gyro_bias_rw = v.number("navigation.gyro_bias_rw_rad_s_sqrt_s");
        n.baro_noise_pa = v.number("navigation.baro_noise_pa");
        n.baro_bias_sigma_pa = v.number("navigation.baro_bias_sigma_pa");
        n.altimeter_noise_m = v.number("navigation.altimeter_noise_m");
        n.altimeter_noise_per_metre = v.number("navigation.altimeter_noise_per_metre");
        n.altimeter_mount_x_m = v.number("altimeter.mount_x_m");  // geometry, not a tuning value
        n.gnss_horizontal_sigma_m = v.number("navigation.gnss_horizontal_sigma_m");
        n.gnss_vertical_sigma_m = v.number("navigation.gnss_vertical_sigma_m");
        n.gnss_velocity_sigma_m_s = v.number("navigation.gnss_velocity_sigma_m_s");
        n.init_position_sigma_m = v.number("navigation.init_position_sigma_m");
        n.init_velocity_sigma_m_s = v.number("navigation.init_velocity_sigma_m_s");
        n.init_tilt_sigma_rad = v.number("navigation.init_tilt_sigma_rad");
        n.init_heading_sigma_rad = v.number("navigation.init_heading_sigma_rad");
        n.cm_table_usable_propellant_kg = v.number_array("navigation.cm_table_usable_propellant_kg");
        n.cm_table_x_m = v.number_array("navigation.cm_table_x_m");
        check(n.cm_table_usable_propellant_kg.size() == n.cm_table_x_m.size() && n.cm_table_x_m.size() >= 2, v,
              "navigation.cm_table_x_m", "must have one value per table entry (at least 2)");
        for (std::size_t i = 1; i < n.cm_table_x_m.size(); ++i) {
            check(n.cm_table_usable_propellant_kg[i] > n.cm_table_usable_propellant_kg[i - 1], v,
                  "navigation.cm_table_usable_propellant_kg", "must be strictly increasing");
        }
        for (const double x : {n.accel_vrw, n.gyro_arw, n.baro_noise_pa, n.altimeter_noise_m,
                               n.gnss_horizontal_sigma_m, n.gnss_vertical_sigma_m, n.gnss_velocity_sigma_m_s,
                               n.init_position_sigma_m, n.init_velocity_sigma_m_s, n.init_tilt_sigma_rad,
                               n.init_heading_sigma_rad, n.accel_bias_sigma, n.gyro_bias_sigma,
                               n.baro_bias_sigma_pa, n.accel_scale_factor_sigma, n.accel_misalignment_sigma}) {
            // Strictly positive: a zero variance would make the filter certain of something.
            check(x > 0.0 && std::isfinite(x), v, "navigation.*", "noise and initial sigmas must be > 0");
        }
    }
    // Attitude control (flight software, Phase 6b).
    {
        auto& c = out.control;
        c.pitch_yaw_natural_freq_rad_s = v.number("control.pitch_yaw_natural_freq_rad_s");
        c.pitch_yaw_damping = v.number("control.pitch_yaw_damping");
        c.roll_natural_freq_rad_s = v.number("control.roll_natural_freq_rad_s");
        c.roll_damping = v.number("control.roll_damping");
        c.thrust_filter_time_constant_s = v.number("control.thrust_filter_time_constant_s");
        c.min_thrust_for_gimbal_n = v.number("control.min_thrust_for_gimbal_n");
        for (const double x : {c.pitch_yaw_natural_freq_rad_s, c.pitch_yaw_damping, c.roll_natural_freq_rad_s,
                               c.roll_damping, c.thrust_filter_time_constant_s, c.min_thrust_for_gimbal_n}) {
            check(x > 0.0 && std::isfinite(x), v, "control.*", "gains, time constant and thrust floor must be > 0");
        }
        const auto u = v.number_array("control.table_usable_propellant_kg");
        const auto m = v.number_array("control.table_mass_kg");
        const auto x = v.number_array("control.table_x_cm_m");
        const auto jr = v.number_array("control.table_j_roll_kg_m2");
        const auto jt = v.number_array("control.table_j_transverse_kg_m2");
        check(m.size() == u.size() && x.size() == u.size() && jr.size() == u.size() && jt.size() == u.size(), v,
              "control.table_*", "all table columns must have the same length");
        c.table.usable_propellant_kg = u;
        for (std::size_t i = 0; i < u.size(); ++i) {
            check(m[i] > 0.0 && x[i] > 0.0 && jr[i] > 0.0 && jt[i] > 0.0, v, "control.table_*",
                  "mass, CoM and inertias must be positive");
            c.table.points.push_back({m[i], x[i], jr[i], jt[i]});
        }
        check(c.table.valid(), v, "control.table_usable_propellant_kg",
              "needs at least 2 entries, strictly increasing");
        c.gimbal_limit_rad = out.engine.gimbal_limit_rad;
        c.rcs_roll_moment_n_m = 2.0 * out.rcs.thrust_n * out.rcs.arm_m;
        c.rcs_min_on_time_s = out.rcs.min_on_time_s;
        c.throttle_slew_rate_per_s = out.engine.throttle_slew_rate_per_s;
        c.throttle_time_constant_s = out.engine.throttle_time_constant_s;
    }
    // Legs and ground contact (Phase 7a, M-15).
    {
        auto& l = out.legs;
        l.count = static_cast<int>(v.number("legs.count"));
        l.footprint_radius_m = v.number("legs.footprint_radius_m");
        l.foot_x_m = v.number("legs.foot_x_m");
        l.stroke_m = v.number("legs.stroke_m");
        l.stiffness_n_m = v.number("legs.stiffness_n_m");
        l.damping_n_s_m = v.number("legs.damping_n_s_m");
        l.damping_ramp_m = v.number("legs.damping_ramp_m");
        l.friction_coefficient = v.number("legs.friction_coefficient");
        l.friction_velocity_m_s = v.number("legs.friction_velocity_m_s");
        l.bump_stop_factor = v.number("legs.bump_stop_factor");
        // Collision geometry (C4.1): coaxial frusta, see M-15.
        const auto xa = v.number_array("collision.segment_x_start_m");
        const auto xb = v.number_array("collision.segment_x_end_m", xa.size());
        const auto ra = v.number_array("collision.segment_radius_start_m", xa.size());
        const auto rb = v.number_array("collision.segment_radius_end_m", xa.size());
        check(xa.size() <= static_cast<std::size_t>(world::kMaxSegments), v, "collision.segment_x_start_m",
              "at most 4 segments");
        l.structure_count = static_cast<int>(xa.size());
        for (std::size_t i = 0; i < xa.size(); ++i) {
            check(xb[i] > xa[i], v, "collision.segment_x_end_m", "each segment must end above its start");
            check(ra[i] >= 0.0 && rb[i] >= 0.0, v, "collision.segment_radius_*", "must be >= 0");
            l.structure[i] = {xa[i], ra[i], xb[i], rb[i]};
        }
        check(l.count >= 3 && l.count <= world::kMaxLegs && v.number("legs.count") == l.count, v, "legs.count",
              "must be a whole number from 3 to 8");
        for (const double x : {l.footprint_radius_m, l.stroke_m, l.stiffness_n_m, l.damping_n_s_m, l.damping_ramp_m,
                               l.friction_velocity_m_s, l.bump_stop_factor}) {
            check(x > 0.0 && std::isfinite(x), v, "legs.*", "radius, stroke, stiffness, damping, ramp, friction "
                                                             "velocity and bump-stop factor must be > 0");
        }
        check(l.friction_coefficient >= 0.0, v, "legs.friction_coefficient", "must be >= 0");
        out.leg_switch_threshold_m = v.number("leg_switches.threshold_m");
        out.leg_switch_delay_s = v.number("leg_switches.delay_s");
        check(out.leg_switch_threshold_m > 0.0 && out.leg_switch_threshold_m < l.stroke_m, v,
              "leg_switches.threshold_m", "must be > 0 and below the stroke");
        check(out.leg_switch_delay_s >= 0.0, v, "leg_switches.delay_s", "must be >= 0");
        const double deg = std::numbers::pi / 180.0;
        out.td_max_vertical_speed_m_s = v.number("touchdown_limits.max_vertical_speed_m_s");
        out.td_max_horizontal_speed_m_s = v.number("touchdown_limits.max_horizontal_speed_m_s");
        out.td_max_tilt_rad = v.number("touchdown_limits.max_tilt_deg") * deg;
        out.td_max_rate_rad_s = v.number("touchdown_limits.max_body_rate_deg_s") * deg;
    }
    // The vehicle file holds data for later phases (geometry), so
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

    // [sensors]
    const std::string sensor_mode = doc.string("sensors.mode");
    if (sensor_mode == "ideal") {
        s.sensor_mode = SensorMode::Ideal;
    } else if (sensor_mode == "realistic") {
        s.sensor_mode = SensorMode::Realistic;
    } else {
        check(false, doc, "sensors.mode", "must be \"ideal\" or \"realistic\"");
    }
    // Optional: switch off the GYRO scale-factor and misalignment errors, which the
    // 19-state filter does not estimate (used for the NEES/NIS consistency gate).
    // The accelerometer's are on: the filter estimates their axial part (P6-06).
    if (doc.has("sensors.gyro_scale_misalignment") && !doc.boolean("sensors.gyro_scale_misalignment")) {
        auto& imu = s.vehicle.sensors.imu;
        imu.gyro.scale_factor_sigma = imu.gyro.misalignment_sigma = 0.0;
    }
    // FSW-02: the ideal sensor copies ground truth, so it is allowed only with the
    // explicit flag, and the flag is not allowed without it (no hidden truth).
    check(s.truth_access == (s.sensor_mode == SensorMode::Ideal), doc, "simulation.truth_access",
          "must be true for sensors.mode = \"ideal\" and false for \"realistic\"");
    {
        const double tick_s = static_cast<double>(s.tick_us) / 1.0e6;
        const auto ticks = [&](double seconds, const char* key) {
            const double n = seconds / tick_s;
            check(seconds >= 0.0 && std::abs(n - std::round(n)) < 1e-6, doc, "simulation.tick_us",
                  std::string("must divide the vehicle's ") + key + " exactly");
            return static_cast<std::int64_t>(std::llround(n));
        };
        auto& sp = s.vehicle.sensors;
        const auto period = [&](double hz, const char* key) {
            check(hz > 0.0, doc, key, "rate must be positive");
            const std::int64_t n = ticks(1.0 / hz, key);
            check(n >= 1, doc, key, "rate must be at most the physics rate");
            return n;
        };
        sp.imu.period_ticks = period(s.vehicle.imu_rate_hz, "imu.sample_rate_hz");
        sp.imu.delay_ticks = ticks(s.vehicle.imu_delay_s, "imu.delay_s");
        sp.baro.period_ticks = period(s.vehicle.baro_rate_hz, "barometer.sample_rate_hz");
        sp.baro.delay_ticks = ticks(s.vehicle.baro_delay_s, "barometer.delay_s");
        sp.altimeter.period_ticks = period(s.vehicle.altimeter_rate_hz, "altimeter.sample_rate_hz");
        sp.altimeter.delay_ticks = ticks(s.vehicle.altimeter_delay_s, "altimeter.delay_s");
        sp.gnss.period_ticks = period(s.vehicle.gnss_rate_hz, "gnss.sample_rate_hz");
        sp.gnss.delay_ticks = ticks(s.vehicle.gnss_delay_s, "gnss.delay_s");
        sp.propellant.period_ticks = s.fsw_period_ticks;
        sp.propellant.delay_ticks = 0;
        check(sp.imu.period_ticks == s.fsw_period_ticks, doc, "simulation.fsw_period_ticks",
              "must equal the IMU sample period (one IMU sample per flight-software cycle)");
    }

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
    s.initial.rcs_gas_kg = s.vehicle.rcs.nominal_gas_kg;  // RCS gas starts full
    s.program.gimbal_step_per_cycle_rad = s.vehicle.engine.gimbal_rate_limit_rad_s *
                                          static_cast<double>(s.fsw_period_ticks) * static_cast<double>(s.tick_us) /
                                          1.0e6;
    {
        auto& c = s.vehicle.control;
        c.period_s = static_cast<double>(s.fsw_period_ticks) * static_cast<double>(s.tick_us) / 1.0e6;
        // A hair under one cycle of the rate limit, so rounding can never fail the rate check.
        c.gimbal_step_per_cycle_rad = s.program.gimbal_step_per_cycle_rad * (1.0 - 1e-9);
    }
    // Attitude and body rates are optional; the default is upright and at rest.
    s.initial.q_LB = world::upright_attitude();
    if (doc.has("initial_state.attitude_q_LB")) {
        const auto q = doc.number_array("initial_state.attitude_q_LB", 4);
        const core::Quaternion qq{q[0], q[1], q[2], q[3]};
        check(std::abs(core::norm(qq) - 1.0) < 1e-9, doc, "initial_state.attitude_q_LB",
              "must be a unit quaternion [w, x, y, z]");
        s.initial.q_LB = qq;
    }
    s.initial.w_B = {0.0, 0.0, 0.0};
    if (doc.has("initial_state.body_rates_rad_s")) {
        s.initial.w_B = vec3(doc, "initial_state.body_rates_rad_s");
    }
    s.initial_on_pad = doc.boolean("initial_state.on_pad");
    if (doc.has("simulation.landing_contact")) {
        s.landing_contact = doc.boolean("simulation.landing_contact");
    }
    s.vehicle.navigation.earth_radius_m = s.gravity.earth_radius_m;
    check(!s.initial_on_pad || (s.initial.r_L.z == 0.0 && core::norm(s.initial.v_L) == 0.0 &&
                                core::norm(s.initial.w_B) == 0.0 && core::tilt_from_vertical(s.initial.q_LB) < 1e-12),
          doc, "initial_state.on_pad", "requires position z = 0, zero velocity, zero body rates and upright attitude");
    check(s.initial.r_L.z >= 0.0, doc, "initial_state.position_m", "z must not be below the ground (z >= 0)");
    // P7-01: z = 0 is the pad surface. A vehicle on the pad stands on its feet, so
    // its CoM is at x_cm - x_foot above the ground (upright, legs unloaded: the pad
    // holds it rigidly until liftoff, P2-07). Otherwise position_m is the CoM.
    {
        const double prop = s.initial.m_kg - s.vehicle.dry_mass_kg;
        const double x_cm = world::mass_properties(s.vehicle.mass_model, prop).x_cm_m;
        if (s.initial_on_pad) {
            s.initial.r_L.z = x_cm - s.vehicle.legs.foot_x_m;
            if (s.landing_contact) {
                // P7-05: standing on its legs, compressed by its weight (static equilibrium).
                s.initial.r_L.z -= s.initial.m_kg * s.gravity.g0_m_s2 /
                                   (s.vehicle.legs.count * s.vehicle.legs.stiffness_n_m);
            }
        } else if (doc.has("initial_state.foot_height_m")) {
            // Drop tests: place the CoM so that the lowest foot is this high.
            const double hf = doc.number("initial_state.foot_height_m");
            check(hf >= 0.0 && s.initial.r_L.z == 0.0, doc, "initial_state.foot_height_m",
                  "must be >= 0, with position z = 0 (the CoM height is then computed)");
            s.initial.r_L.z = hf - world::lowest_foot_z(s.vehicle.legs, s.initial.r_L, s.initial.q_LB, x_cm);
        } else {
            check(world::lowest_foot_z(s.vehicle.legs, s.initial.r_L, s.initial.q_LB, x_cm) >= 0.0, doc,
                  "initial_state.position_m", "the feet must not start below the ground");
        }
    }

    // [flight_program]
    const std::string program_type = doc.string("flight_program.type");
    if (program_type == "guided_hop") {
        // Phase 6c (GDN-01, GDN-02). The throttle and ignition time are shared with the
        // open-loop keys below; burn_duration_s does not apply (cutoff is guided).
        s.program_type = fsw::ProgramType::GuidedHop;
        auto& gd = s.guidance;
        const double deg = std::numbers::pi / 180.0;
        gd.ignition_time_s = doc.number("flight_program.ignition_time_s");
        gd.throttle = doc.number("flight_program.throttle");
        gd.target_apogee_m = doc.number("flight_program.target_apogee_m");
        gd.pitch_start_altitude_m = doc.number("flight_program.pitch_start_altitude_m");
        gd.pitch_angle_rad = doc.number("flight_program.pitch_angle_deg") * deg;
        gd.pitch_rate_rad_s = doc.number("flight_program.pitch_rate_deg_s") * deg;
        gd.pitch_azimuth_rad = doc.number("flight_program.pitch_azimuth_deg") * deg;
        gd.liftoff_speed_m_s = doc.number("flight_program.liftoff_speed_m_s");
        gd.liftoff_timeout_s = doc.number("flight_program.liftoff_timeout_s");
        gd.propellant_reserve_kg = doc.number("flight_program.propellant_reserve_kg");
        check(gd.target_apogee_m > 0.0, doc, "flight_program.target_apogee_m", "must be > 0");
        check(gd.pitch_start_altitude_m >= 0.0, doc, "flight_program.pitch_start_altitude_m", "must be >= 0");
        check(gd.pitch_angle_rad >= 0.0 && gd.pitch_angle_rad <= 30.0 * deg, doc, "flight_program.pitch_angle_deg",
              "must be between 0 and 30 deg");
        check(gd.pitch_rate_rad_s > 0.0, doc, "flight_program.pitch_rate_deg_s", "must be > 0");
        check(gd.liftoff_speed_m_s > 0.0 && gd.liftoff_timeout_s > 0.0, doc, "flight_program.liftoff_*",
              "speed and timeout must be > 0");
        check(gd.propellant_reserve_kg >= 0.0, doc, "flight_program.propellant_reserve_kg", "must be >= 0");
        check(gd.ignition_time_s >= 0.0, doc, "flight_program.ignition_time_s", "must be >= 0");
        check(gd.throttle >= s.vehicle.engine.throttle_min && gd.throttle <= s.vehicle.engine.throttle_max, doc,
              "flight_program.throttle", "must be inside the vehicle's throttle range");
        // Vehicle design data the flight software carries (never the state).
        auto& m = gd.model;
        const auto& e = s.vehicle.engine;
        m.mass_flow_max_kg_s = e.mass_flow_max_kg_s;
        m.isp_vacuum_s = e.isp_vacuum_s;
        m.nozzle_exit_area_m2 = e.nozzle_exit_area_m2;
        m.throttle_time_constant_s = e.throttle_time_constant_s;
        m.throttle_slew_rate_per_s = e.throttle_slew_rate_per_s;
        m.shutdown_complete_throttle = e.shutdown_complete_throttle;
        m.reference_area_m2 = s.vehicle.aero.reference_area_m2;
        m.mach = s.vehicle.aero.mach;
        m.cd = s.vehicle.aero.cd;
        m.earth_radius_m = s.vehicle.navigation.earth_radius_m;
        m.gravity_m_s2 = s.vehicle.navigation.gravity_m_s2;
        gd.table = s.vehicle.control.table;
        gd.throttle_min = s.vehicle.engine.throttle_min;
        if (doc.has("flight_program.keep_engine_lit")) {
            gd.keep_engine_lit = doc.boolean("flight_program.keep_engine_lit");
        }
        // Fault monitor (Phase 8c): design data only, copied before any truth dispersion.
        auto& mc = s.monitor;
        mc.enabled = doc.has("fault_monitor.enabled") ? doc.boolean("fault_monitor.enabled") : true;
        const double tick_s = static_cast<double>(s.tick_us) / 1.0e6;
        const auto& sp = s.vehicle.sensors;
        mc.fsw_period_s = static_cast<double>(s.fsw_period_ticks) * tick_s;
        mc.imu_period_s = static_cast<double>(sp.imu.period_ticks) * tick_s;
        mc.baro_period_s = static_cast<double>(sp.baro.period_ticks) * tick_s;
        mc.altimeter_period_s = static_cast<double>(sp.altimeter.period_ticks) * tick_s;
        mc.gnss_period_s = static_cast<double>(sp.gnss.period_ticks) * tick_s;
        mc.mass_flow_max_kg_s = e.mass_flow_max_kg_s;
        mc.isp_vacuum_s = e.isp_vacuum_s;
        mc.nozzle_exit_area_m2 = e.nozzle_exit_area_m2;
        const bool lagged = s.engine_dynamics == world::EngineDynamics::FirstOrder;
        mc.throttle_time_constant_s = lagged ? e.throttle_time_constant_s : 0.0;
        mc.throttle_slew_rate_per_s = e.throttle_slew_rate_per_s;
        mc.ignition_delay_s = lagged ? e.ignition_delay_s : 0.0;
        mc.reference_area_m2 = s.vehicle.aero.reference_area_m2;
        mc.mach = s.vehicle.aero.mach;
        mc.cd = s.vehicle.aero.cd;
        mc.earth_radius_m = s.vehicle.navigation.earth_radius_m;
        mc.gimbal_rate_limit_rad_s = e.gimbal_rate_limit_rad_s;
        mc.gimbal_time_constant_s = lagged ? e.gimbal_time_constant_s : 0.0;
        // Landing (Phase 7b): enabled by landing_site_m.
        if (doc.has("flight_program.landing_site_m")) {
            auto& L = gd.landing;
            const auto site = doc.number_array("flight_program.landing_site_m", 2);
            L.enabled = true;
            L.site_x_m = site[0];
            L.site_y_m = site[1];
            L.design_throttle = doc.number("flight_program.landing_design_throttle");
            L.terminal_height_m = doc.number("flight_program.terminal_height_m");
            L.terminal_speed_m_s = doc.number("flight_program.terminal_speed_m_s");
            L.max_tilt_rad = doc.number("flight_program.landing_max_tilt_deg") * deg;
            L.terminal_max_tilt_rad = doc.number("flight_program.terminal_max_tilt_deg") * deg;
            check(L.design_throttle > e.throttle_min && L.design_throttle < e.throttle_max, doc,
                  "flight_program.landing_design_throttle", "must be inside the throttle range, leaving margin above");
            check(L.terminal_height_m > 0.0 && L.terminal_speed_m_s > 0.0, doc, "flight_program.terminal_*",
                  "height and speed must be > 0");
            check(L.max_tilt_rad > 0.0 && L.max_tilt_rad <= 30.0 * deg && L.terminal_max_tilt_rad > 0.0 &&
                      L.terminal_max_tilt_rad <= L.max_tilt_rad,
                  doc, "flight_program.*_max_tilt_deg", "need 0 < terminal <= burn tilt limit <= 30 deg");
            check(s.landing_contact, doc, "flight_program.landing_site_m",
                  "a landing needs [simulation] landing_contact = true");
            L.foot_x_m = s.vehicle.legs.foot_x_m;
            L.ignition_delay_s = e.ignition_delay_s;
            L.throttle_min = e.throttle_min;
            L.throttle_max = e.throttle_max;
        }
    } else if (program_type == "open_loop_hop") {
        s.program_type = fsw::ProgramType::OpenLoopHop;
    } else if (program_type == "attitude_hold_hop") {
        s.program_type = fsw::ProgramType::AttitudeHoldHop;
        check(!doc.has("flight_program.gimbal_pitch_deg") && !doc.has("flight_program.gimbal_yaw_deg") &&
                  !doc.has("flight_program.rcs_on_time_s"),
              doc, "flight_program.type", "attitude_hold_hop owns the gimbal and RCS: no test pulses");
        if (doc.has("flight_program.attitude_step_deg")) {
            const std::string axis = doc.string("flight_program.attitude_step_axis");
            check(axis == "roll" || axis == "pitch" || axis == "yaw", doc, "flight_program.attitude_step_axis",
                  "must be \"roll\", \"pitch\" or \"yaw\"");
            s.attitude_step.axis = axis == "roll" ? 0 : axis == "pitch" ? 1 : 2;
            s.attitude_step.angle_rad = doc.number("flight_program.attitude_step_deg") * std::numbers::pi / 180.0;
            s.attitude_step.start_s = doc.number("flight_program.attitude_step_start_s");
            s.attitude_step.end_s = doc.number("flight_program.attitude_step_end_s");
            check(s.attitude_step.end_s >= s.attitude_step.start_s, doc, "flight_program.attitude_step_end_s",
                  "must be >= attitude_step_start_s");
            check(std::abs(s.attitude_step.angle_rad) <= 0.5, doc, "flight_program.attitude_step_deg",
                  "must be within +/- 28.6 deg (0.5 rad): a test step, not a manoeuvre");
        }
    } else {
        check(false, doc, "flight_program.type",
              "must be \"open_loop_hop\", \"attitude_hold_hop\" or \"guided_hop\"");
    }
    if (s.program_type != fsw::ProgramType::GuidedHop) {
        s.program.ignition_time_s = doc.number("flight_program.ignition_time_s");
        s.program.burn_duration_s = doc.number("flight_program.burn_duration_s");
        s.program.throttle = doc.number("flight_program.throttle");
        if (doc.has("flight_program.gimbal_pitch_deg") || doc.has("flight_program.gimbal_yaw_deg")) {
            const double deg = std::numbers::pi / 180.0;
            s.program.gimbal_pitch_rad = doc.number("flight_program.gimbal_pitch_deg") * deg;
            s.program.gimbal_yaw_rad = doc.number("flight_program.gimbal_yaw_deg") * deg;
            s.program.gimbal_start_s = doc.number("flight_program.gimbal_start_s");
            s.program.gimbal_end_s = doc.number("flight_program.gimbal_end_s");
            check(std::abs(s.program.gimbal_pitch_rad) <= s.vehicle.engine.gimbal_limit_rad &&
                      std::abs(s.program.gimbal_yaw_rad) <= s.vehicle.engine.gimbal_limit_rad,
                  doc, "flight_program.gimbal_*_deg", "must be within the vehicle's gimbal limit");
            check(s.program.gimbal_end_s >= s.program.gimbal_start_s, doc, "flight_program.gimbal_end_s",
                  "must be >= gimbal_start_s");
        }
        check(s.program.ignition_time_s >= 0.0, doc, "flight_program.ignition_time_s", "must be >= 0");
        check(s.program.burn_duration_s >= 0.0, doc, "flight_program.burn_duration_s", "must be >= 0");
        check(s.program.throttle >= s.vehicle.engine.throttle_min && s.program.throttle <= s.vehicle.engine.throttle_max,
              doc, "flight_program.throttle", "must be inside the vehicle's throttle range");
    }

    // [wind] (optional, Phase 8a, M-17).
    if (doc.has("wind.reference_speed_m_s")) {
        auto& w = s.wind;
        const double deg = std::numbers::pi / 180.0;
        w.enabled = true;
        w.reference_speed_m_s = doc.number("wind.reference_speed_m_s");
        w.reference_height_m = doc.number("wind.reference_height_m");
        w.shear_exponent = doc.number("wind.shear_exponent");
        w.min_height_m = doc.number("wind.min_height_m");
        w.direction_rad = doc.number("wind.direction_deg") * deg;
        w.turbulence_sigma_horizontal_m_s = doc.number("wind.turbulence_sigma_horizontal_m_s");
        w.turbulence_sigma_vertical_m_s = doc.number("wind.turbulence_sigma_vertical_m_s");
        w.turbulence_time_s = doc.number("wind.turbulence_time_s");
        w.gust_amplitude_m_s = doc.number("wind.gust_amplitude_m_s");
        w.gust_start_s = doc.number("wind.gust_start_s");
        w.gust_duration_s = doc.number("wind.gust_duration_s");
        w.gust_direction_rad = doc.number("wind.gust_direction_deg") * deg;
        check(w.reference_speed_m_s >= 0.0 && w.reference_speed_m_s <= 40.0, doc, "wind.reference_speed_m_s",
              "must be from 0 to 40 m/s");
        check(w.reference_height_m > 0.0 && w.min_height_m > 0.0, doc, "wind.*_height_m", "must be > 0");
        check(w.shear_exponent >= 0.0 && w.shear_exponent <= 0.6, doc, "wind.shear_exponent", "must be from 0 to 0.6");
        check(w.turbulence_sigma_horizontal_m_s >= 0.0 && w.turbulence_sigma_vertical_m_s >= 0.0, doc,
              "wind.turbulence_sigma_*", "must be >= 0");
        check(w.turbulence_time_s > 0.0, doc, "wind.turbulence_time_s", "must be > 0");
        check(w.gust_duration_s > 0.0 || w.gust_amplitude_m_s == 0.0, doc, "wind.gust_duration_s",
              "must be > 0 when there is a gust");
    }

    // [truth_dispersion] (optional, Phase 6c): the TRUE vehicle differs from the design
    // data the flight software was given (copied above). Used to test how sensitive
    // guidance is to its own model errors. Recorded in the scenario hash like any key.
    if (doc.has("truth_dispersion.cd_scale")) {
        const double k = doc.number("truth_dispersion.cd_scale");
        check(k > 0.0 && k < 5.0, doc, "truth_dispersion.cd_scale", "must be in (0, 5)");
        for (double& c : s.vehicle.aero.cd) {
            c *= k;
        }
    }
    // [fault] (optional, Phase 8c): one injected fault, see sim/faults.hpp.
    s.fsw_test_mode = doc.has("flight_software.test_mode") && doc.boolean("flight_software.test_mode");
    if (doc.has("fault.type")) {
        auto& f = s.fault;
        f.type_name = doc.string("fault.type");
        static const std::pair<const char*, FaultType> kTypes[] = {
            {"sensor_dropout", FaultType::SensorDropout},
            {"sensor_bias", FaultType::SensorBias},
            {"sensor_nan", FaultType::SensorNan},
            {"engine_underperformance", FaultType::EngineUnderperformance},
            {"gimbal_stuck", FaultType::GimbalStuck},
            {"gimbal_slow", FaultType::GimbalSlow},
            {"command_delay", FaultType::CommandDelay},
            {"packet_loss", FaultType::PacketLoss},
            {"leg_switch_spurious", FaultType::LegSwitchSpurious},
            {"leg_switch_open", FaultType::LegSwitchOpen},
            {"nav_corruption", FaultType::NavCorruption},
        };
        for (const auto& [name, type] : kTypes) {
            if (f.type_name == name) {
                f.type = type;
            }
        }
        check(f.type != FaultType::None, doc, "fault.type", "unknown fault type (see src/sim/faults.hpp)");
        f.start_s = doc.number("fault.start_s");
        f.duration_s = doc.has("fault.duration_s") ? doc.number("fault.duration_s") : 0.0;
        check(f.start_s >= 0.0, doc, "fault.start_s", "must be >= 0");
        if (doc.has("fault.sensor")) { f.sensor = doc.string("fault.sensor"); }
        if (doc.has("fault.axis")) { f.axis = doc.string("fault.axis"); }
        if (doc.has("fault.magnitude")) { f.magnitude = doc.number("fault.magnitude"); }
        if (doc.has("fault.rate")) { f.rate = doc.number("fault.rate"); }
        if (doc.has("fault.vector")) {
            const auto v = doc.number_array("fault.vector", 3);
            f.vector = {v[0], v[1], v[2]};
        }
        if (doc.has("fault.rate_vector")) {
            const auto v = doc.number_array("fault.rate_vector", 3);
            f.rate_vector = {v[0], v[1], v[2]};
        }
        const auto one_of = [&](const std::string& v, std::initializer_list<const char*> ok) {
            for (const char* o : ok) {
                if (v == o) { return true; }
            }
            return false;
        };
        switch (f.type) {
            case FaultType::SensorDropout:
                check(one_of(f.sensor, {"imu", "baro", "altimeter", "gnss"}), doc, "fault.sensor",
                      "must be imu, baro, altimeter or gnss");
                break;
            case FaultType::SensorBias:
                check(one_of(f.sensor, {"gnss", "baro", "altimeter", "imu_accel", "imu_gyro"}), doc, "fault.sensor",
                      "must be gnss, baro, altimeter, imu_accel or imu_gyro");
                break;
            case FaultType::SensorNan:
                check(one_of(f.sensor, {"imu", "baro", "altimeter", "gnss", "propellant"}), doc, "fault.sensor",
                      "must be imu, baro, altimeter, gnss or propellant");
                break;
            case FaultType::EngineUnderperformance:
                check(f.magnitude > 0.3 && f.magnitude <= 1.0, doc, "fault.magnitude", "must be in (0.3, 1]");
                break;
            case FaultType::GimbalStuck:
            case FaultType::GimbalSlow:
                check(one_of(f.axis, {"pitch", "yaw"}), doc, "fault.axis", "must be pitch or yaw");
                check(f.type == FaultType::GimbalStuck || (f.magnitude > 0.0 && f.magnitude <= 1.0), doc,
                      "fault.magnitude", "rate-limit factor must be in (0, 1]");
                break;
            case FaultType::CommandDelay:
                check(f.magnitude > 0.0 && f.magnitude <= 1.0, doc, "fault.magnitude", "delay must be in (0, 1] s");
                break;
            case FaultType::NavCorruption:
                check(s.program_type == fsw::ProgramType::GuidedHop && !s.truth_access, doc, "fault.type",
                      "nav_corruption needs a guided hop with realistic sensors");
                break;
            default:
                break;
        }
    }

    if (doc.has("truth_dispersion.crossflow_scale")) {  // C_dc sensitivity (condition C1.3)
        const double k = doc.number("truth_dispersion.crossflow_scale");
        check(k >= 0.0 && k < 5.0, doc, "truth_dispersion.crossflow_scale", "must be in [0, 5)");
        s.vehicle.aero.crossflow_drag_coefficient *= k;
    }
    if (doc.has("truth_dispersion.isp_scale")) {
        const double k = doc.number("truth_dispersion.isp_scale");
        check(k > 0.5 && k < 1.5, doc, "truth_dispersion.isp_scale", "must be in (0.5, 1.5)");
        s.vehicle.engine.isp_vacuum_s *= k;
    }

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
