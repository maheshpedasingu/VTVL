// Builds Scenario objects directly in code for verification tests, so each test
// states its own exact conditions instead of depending on a file on disk.
#pragma once

#include <numbers>

#include "sim/scenario.hpp"

namespace vtvl::test {

// VTVL-H1 propulsion and masses (must match config/vehicles/h1.toml).
inline sim::Scenario h1_scenario() {
    sim::Scenario s;
    s.name = "test";
    s.vehicle.name = "VTVL-H1";
    // Same inputs as config/vehicles/h1.toml (mass model M-7).
    auto& f = s.vehicle.mass_model.fixed;
    f[0] = world::thin_shell(1230.0, 5.25, 0.6, 9.5);
    f[1] = world::solid_cylinder(150.0, 0.0, 0.2, 1.2);
    f[2] = world::thin_shell(120.0, 1.0, 0.6, 2.0);
    f[3] = world::solid_cylinder(20.0, 8.5, 0.2, 0.6);
    s.vehicle.mass_model.tanks[0] = {2.6 / 3.6, 1141.0, 1.2};
    s.vehicle.mass_model.tanks[1] = {1.0 / 3.6, 810.0, 4.0};
    s.vehicle.mass_model.tank_inner_radius_m = 0.55;
    s.vehicle.dry_mass_kg = 1230.0 + 150.0 + 120.0 + 20.0;
    // Navigation filter assumptions: same values as h1.toml [navigation].
    auto& n = s.vehicle.navigation;
    n.accel_vrw = 8.3e-4;
    n.accel_bias_sigma = 0.01;
    n.accel_bias_rw = 1.0e-4;
    n.accel_scale_factor_sigma = 3.0e-4;
    n.accel_misalignment_sigma = 5.0e-4;
    n.gyro_arw = 4.4e-5;
    n.gyro_bias_sigma = 2.4e-5;
    n.gyro_bias_rw = 2.0e-6;
    n.baro_noise_pa = 5.0;
    n.baro_bias_sigma_pa = 20.0;
    n.altimeter_noise_m = 0.05;
    n.altimeter_noise_per_metre = 0.005;
    n.altimeter_mount_x_m = -1.0;
    n.gnss_horizontal_sigma_m = 1.5;
    n.gnss_vertical_sigma_m = 3.0;
    n.gnss_velocity_sigma_m_s = 0.1;
    n.init_position_sigma_m = 0.5;
    n.init_velocity_sigma_m_s = 0.01;
    n.init_tilt_sigma_rad = 1.0e-3;
    n.init_heading_sigma_rad = 5.0e-3;
    n.cm_table_usable_propellant_kg = {0.0, 2400.0};
    n.cm_table_x_m = {4.2890, 3.3603};
    n.earth_radius_m = 6356766.0;
    s.vehicle.propellant_capacity_kg = 2500.0;
    s.vehicle.propellant_residual_kg = 100.0;
    s.vehicle.engine = {290.0, 22.0, 0.4, 1.0, 0.06, 0.15, 0.5, 0.5, 1e-6, -0.8, 6.0 * std::numbers::pi / 180.0,
                        20.0 * std::numbers::pi / 180.0, 0.05};
    s.vehicle.rcs = {50.0, 0.6, 70.0, 0.005, 20.0};
    s.vehicle.aero.reference_area_m2 = 3.141592653589793 * 0.6 * 0.6;
    s.vehicle.aero.mach = {0.0, 0.6, 0.9, 1.1, 1.5, 3.0, 5.0};
    s.vehicle.aero.cd = {0.75, 0.80, 1.00, 1.20, 1.05, 0.85, 0.80};
    s.vehicle.aero.normal_force_slope_per_rad = 2.0;
    s.vehicle.aero.center_of_pressure_x_m = 5.0;
    s.tick_us = 1000;
    s.max_time_s = 200.0;
    s.fsw_period_ticks = 10;
    s.telemetry_period_ticks = 20;
    s.event_time_tolerance_s = 1e-9;
    s.truth_access = true;
    s.gravity.model = world::GravityModel::InverseSquare;
    s.gravity.earth_radius_m = 6356766.0;
    // Defaults for the exact-solution tests: vacuum, ideal engine. Tests that need
    // the atmosphere or engine dynamics switch them on explicitly.
    s.atmosphere.model = world::AtmosphereModel::None;
    s.atmosphere.earth_radius_m = 6356766.0;
    s.engine_dynamics = world::EngineDynamics::Instant;
    s.initial_propellant_kg = 2500.0;
    s.initial.m_kg = s.vehicle.dry_mass_kg + s.initial_propellant_kg;
    s.initial.q_LB = world::upright_attitude();
    s.initial.rcs_gas_kg = 20.0;
    s.initial_on_pad = true;
    s.program = {1.0, 18.0, 1.0};
    s.program.gimbal_step_per_cycle_rad = 20.0 * std::numbers::pi / 180.0 * 0.01;
    return s;
}

}  // namespace vtvl::test
