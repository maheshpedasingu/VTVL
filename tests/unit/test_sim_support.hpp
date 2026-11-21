// Builds Scenario objects directly in code for verification tests, so each test
// states its own exact conditions instead of depending on a file on disk.
#pragma once

#include "sim/scenario.hpp"

namespace vtvl::test {

// VTVL-H1 propulsion and masses (must match config/vehicles/h1.toml).
inline sim::Scenario h1_scenario() {
    sim::Scenario s;
    s.name = "test";
    s.vehicle.name = "VTVL-H1";
    s.vehicle.dry_mass_kg = 1230.0 + 150.0 + 120.0 + 20.0;
    s.vehicle.propellant_capacity_kg = 2500.0;
    s.vehicle.propellant_residual_kg = 100.0;
    s.vehicle.engine = {290.0, 22.0, 0.4, 1.0, 0.06, 0.15, 0.5, 0.5, 1e-6};
    s.vehicle.drag.reference_area_m2 = 3.141592653589793 * 0.6 * 0.6;
    s.vehicle.drag.mach = {0.0, 0.6, 0.9, 1.1, 1.5, 3.0, 5.0};
    s.vehicle.drag.cd = {0.75, 0.80, 1.00, 1.20, 1.05, 0.85, 0.80};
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
    s.initial_on_pad = true;
    s.program = {1.0, 18.0, 1.0, {0.0, 0.0, 1.0}};
    return s;
}

}  // namespace vtvl::test
