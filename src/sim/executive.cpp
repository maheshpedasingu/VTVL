#include "sim/executive.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "core/rk4.hpp"
#include "fsw/command_validation.hpp"
#include "fsw/open_loop_hop.hpp"
#include "sensors/ideal_sensor.hpp"
#include "sim/toml_subset.hpp"
#include "world/engine.hpp"

namespace vtvl::sim {
namespace {

world::PointMassState rk4(const world::PointMassState& y, const world::StepInputs& in,
                          const world::GravityParams& g, double h) {
    const auto f = [&](double /*t*/, const world::PointMassState& s) { return world::point_mass_derivative(s, in, g); };
    return core::rk4_step(f, 0.0, y, h);
}

}  // namespace

RunResult run_simulation(const Scenario& sc, TelemetrySink* sink) {
    if (!sc.truth_access) {
        // Phase 2 has only the ideal (truth-copying) sensor. Running it without
        // the explicit flag would hide that fact (FSW-02).
        throw ConfigError(sc.scenario_path.string() +
                          ": simulation.truth_access must be true in Phase 2 (only the ideal test-mode sensor exists)");
    }

    const Clock clock(sc.tick_us);
    const double h = clock.dt();
    const std::int64_t max_ticks =
        static_cast<std::int64_t>(std::ceil(sc.max_time_s * 1.0e6 / static_cast<double>(sc.tick_us)));
    // Mass at which only unusable propellant remains: the engine stops here.
    const double m_empty = sc.vehicle.dry_mass_kg + sc.vehicle.propellant_residual_kg;

    world::PointMassState y = sc.initial;
    bool on_pad = sc.initial_on_pad;
    bool depleted = (y.m_kg - m_empty) <= 0.0;
    fsw::OpenLoopHop flight_software(sc.program);
    const fsw::CommandLimits limits{sc.vehicle.engine.throttle_min, sc.vehicle.engine.throttle_max};
    interfaces::ActuatorCommand cmd;  // engine off until the flight software says otherwise
    cmd.throttle = 0.0;

    RunResult res;
    res.apogee_m = y.r_L.z;

    const auto usable = [&](const world::PointMassState& s) { return std::max(0.0, s.m_kg - m_empty); };
    const auto make_row = [&](std::int64_t tick, double t, const world::PointMassState& s,
                              const world::EngineOutput& eo, bool final_row) {
        TelemetryRow r;
        r.t_s = t;
        r.tick = tick;
        r.phase = cmd.phase;
        r.state = s;
        r.usable_propellant_kg = usable(s);
        r.throttle_cmd = cmd.throttle;
        r.thrust_n = eo.thrust_n;
        r.mass_flow_kg_s = eo.mass_flow_kg_s;
        r.on_pad = on_pad;
        r.final_row = final_row;
        return r;
    };

    for (std::int64_t tick = 0;; ++tick) {
        const double t = clock.time(tick);

        if (tick >= max_ticks) {
            res.termination = "max_time";
            res.t_end_s = t;
            res.ticks = tick;
            res.final_state = y;
            if (sink != nullptr) {
                sink->row(make_row(tick, t, y, {}, true));
            }
            return res;
        }

        // 1. Flight software cycle: sensor packet in, validated command out.
        if (tick % sc.fsw_period_ticks == 0) {
            const interfaces::SensorPacket packet = sensors::measure_ideal(tick, t, y, usable(y));
            const fsw::ValidatedCommand v = fsw::validate_command(flight_software.step(packet), limits);
            if (v.rejected) {
                ++res.rejected_commands;
                res.events.push_back({"command_rejected: " + v.reason, t});
            }
            if (cmd.throttle <= 0.0 && v.command.throttle > 0.0 && !depleted) {
                res.events.push_back({"ignition_command", t});
            } else if (cmd.throttle > 0.0 && v.command.throttle <= 0.0) {
                res.events.push_back({"cutoff_command", t});
            }
            cmd = v.command;
        }

        // 2. Engine and pad constraint for this tick.
        world::EngineOutput eo = world::engine_output(sc.vehicle.engine, cmd.throttle, !depleted);
        world::StepInputs in{eo.thrust_n * cmd.thrust_dir_L, eo.mass_flow_kg_s, false};
        if (on_pad) {
            in.on_pad = true;
            if (!world::remains_on_pad(y, in, sc.gravity)) {
                on_pad = false;
                in.on_pad = false;
                res.events.push_back({"liftoff", t});
            }
        }

        // 3. Telemetry at the start of the tick.
        if (sink != nullptr && tick % sc.telemetry_period_ticks == 0) {
            sink->row(make_row(tick, t, y, eo, false));
        }

        // 4. Physics, split into sub-steps only where an event occurs.
        double remaining = h;
        double t_local = t;
        while (remaining > 0.0) {
            double h_sub = remaining;
            bool flameout_here = false;
            if (in.mass_flow_kg_s > 0.0) {
                const double avail = y.m_kg - m_empty;
                const double t_empty = avail / in.mass_flow_kg_s;  // exact: mass is linear in time
                if (t_empty < h_sub) {
                    h_sub = std::max(0.0, t_empty);
                    flameout_here = true;
                }
            }
            world::PointMassState y1 = (h_sub > 0.0) ? rk4(y, in, sc.gravity, h_sub) : y;
            if (flameout_here) {
                y1.m_kg = m_empty;  // remove round-off: the engine stops at exactly this mass
            }

            // Ground contact: z crosses below 0 while airborne. Locate by bisection.
            if (!in.on_pad && y1.r_L.z < 0.0) {
                double lo = 0.0;
                double hi = h_sub;
                while (hi - lo > sc.event_time_tolerance_s) {
                    const double mid = 0.5 * (lo + hi);
                    if (rk4(y, in, sc.gravity, mid).r_L.z < 0.0) {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                const world::PointMassState hit = rk4(y, in, sc.gravity, hi);
                res.termination = "ground_contact";
                res.t_end_s = t_local + hi;
                res.ticks = tick;
                res.final_state = hit;
                res.events.push_back({"ground_contact", res.t_end_s});
                if (sink != nullptr) {
                    sink->row(make_row(tick, res.t_end_s, hit, eo, true));
                }
                return res;
            }

            y = y1;
            t_local += h_sub;
            remaining -= h_sub;
            res.apogee_m = std::max(res.apogee_m, y.r_L.z);
            if (flameout_here) {
                depleted = true;
                res.events.push_back({"flameout", t_local});
                eo = {};
                in.thrust_L = {0.0, 0.0, 0.0};
                in.mass_flow_kg_s = 0.0;
            }
        }
    }
}

}  // namespace vtvl::sim
