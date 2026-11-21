#include "sim/executive.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "core/rk4.hpp"
#include "fsw/command_validation.hpp"
#include "fsw/open_loop_hop.hpp"
#include "sensors/ideal_sensor.hpp"
#include "sensors/sensor_suite.hpp"
#include "sim/toml_subset.hpp"

namespace vtvl::sim {
namespace {

using world::EngineMode;

// One RK4 step, then the attitude quaternion is renormalised. RK4 does not
// preserve |q| = 1 exactly; the drift per 1 ms step is ~1e-16 for the rates seen
// here, and renormalising removes it without changing the direction of q
// (the projection error is second order in the drift).
world::VehicleState rk4(const world::VehicleState& y, const world::DynamicsContext& ctx, double h) {
    const auto f = [&ctx](double /*t*/, const world::VehicleState& s) { return world::vehicle_derivative(s, ctx); };
    world::VehicleState out = core::rk4_step(f, 0.0, y, h);
    out.q_LB = core::normalized(out.q_LB);
    return out;
}

}  // namespace

RunResult run_simulation(const Scenario& sc, TelemetrySink* sink, sensors::MeasurementSink* measurements) {
    const bool realistic = sc.sensor_mode == SensorMode::Realistic;
    if (sc.truth_access == realistic) {
        // FSW-02: the ideal sensor copies ground truth, so it needs the explicit
        // flag; realistic sensors must run without it.
        throw ConfigError(sc.scenario_path.string() +
                          ": simulation.truth_access must be true with ideal sensors and false with realistic ones");
    }

    const Clock clock(sc.tick_us);
    const double h = clock.dt();
    const std::int64_t max_ticks =
        static_cast<std::int64_t>(std::ceil(sc.max_time_s * 1.0e6 / static_cast<double>(sc.tick_us)));
    const std::int64_t ignition_delay_ticks =
        std::llround(sc.vehicle.engine.ignition_delay_s * 1.0e6 / static_cast<double>(sc.tick_us));
    // Mass at which only unusable propellant remains: the engine stops here.
    const double m_empty = sc.vehicle.dry_mass_kg + sc.vehicle.propellant_residual_kg;

    world::VehicleState y = sc.initial;
    y.eta = 0.0;
    bool on_pad = sc.initial_on_pad;
    bool depleted = (y.m_kg - m_empty) <= 0.0;
    EngineMode mode = EngineMode::Off;
    std::int64_t start_tick = 0;
    double target = 0.0;

    fsw::OpenLoopHop flight_software(sc.program);
    const fsw::CommandLimits limits{sc.vehicle.engine.throttle_min, sc.vehicle.engine.throttle_max,
                                    sc.vehicle.engine.gimbal_limit_rad};
    interfaces::ActuatorCommand cmd;  // engine off until the flight software says otherwise
    cmd.throttle = 0.0;

    sensors::SensorSuite sensor_suite(sc.vehicle.sensors, static_cast<std::uint64_t>(sc.seed));
    constexpr double kGroundZ = 0.0;  // flat ground at the pad (D2)

    world::DynamicsContext ctx;
    ctx.gravity = &sc.gravity;
    ctx.atmosphere = &sc.atmosphere;
    ctx.aero = &sc.vehicle.aero;
    ctx.mass_model = &sc.vehicle.mass_model;
    ctx.dry_mass_kg = sc.vehicle.dry_mass_kg;
    ctx.engine = &sc.vehicle.engine;
    ctx.engine_dynamics = sc.engine_dynamics;

    RunResult res;
    res.apogee_m = y.r_L.z;
    const auto event = [&res](const std::string& name, double t) { res.events.push_back({name, t}); };
    const auto usable = [&](const world::VehicleState& s) { return std::max(0.0, s.m_kg - m_empty); };
    const auto make_row = [&](std::int64_t tick, double t, const world::VehicleState& s, bool final_row) {
        TelemetryRow r;
        r.t_s = t;
        r.tick = tick;
        r.phase = cmd.phase;
        r.state = s;
        r.usable_propellant_kg = usable(s);
        r.throttle_cmd = cmd.throttle;
        r.throttle_target = target;
        r.gimbal_pitch_rad = ctx.gimbal_pitch_rad;
        r.gimbal_yaw_rad = ctx.gimbal_yaw_rad;
        r.engine_mode = mode;
        r.forces = world::evaluate_forces(s, ctx);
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
                sink->row(make_row(tick, t, y, true));
            }
            return res;
        }

        // 0. Realistic sensors sample the truth state at the start of the tick.
        if (realistic) {
            sensor_suite.sample(tick, t, y, world::evaluate_forces(y, ctx), kGroundZ, usable(y), measurements);
        }

        // 1. Flight software cycle: sensor packet in, validated command out.
        if (tick % sc.fsw_period_ticks == 0) {
            const interfaces::SensorPacket packet =
                realistic ? sensor_suite.packet(tick, t) : sensors::measure_ideal(tick, t, y, usable(y));
            const fsw::ValidatedCommand v = fsw::validate_command(flight_software.step(packet), limits);
            if (v.rejected) {
                ++res.rejected_commands;
                event("command_rejected: " + v.reason, t);
            }
            if (cmd.throttle <= 0.0 && v.command.throttle > 0.0) {
                event("ignition_command", t);
            } else if (cmd.throttle > 0.0 && v.command.throttle <= 0.0) {
                event("cutoff_command", t);
            }
            cmd = v.command;
        }

        // 2. Engine sequencer: command -> mode and throttle target.
        if (depleted) {
            mode = EngineMode::Off;
            target = 0.0;
            y.eta = 0.0;
        } else if (sc.engine_dynamics == world::EngineDynamics::Instant) {
            if (cmd.throttle > 0.0) {
                if (mode != EngineMode::Running) {
                    event("ignition", t);
                }
                mode = EngineMode::Running;
            } else if (mode == EngineMode::Running) {
                event("engine_off", t);
                mode = EngineMode::Off;
            }
            target = cmd.throttle;
            y.eta = target;  // ideal engine: no lag, no delay
        } else {
            switch (mode) {
                case EngineMode::Off:
                    target = 0.0;
                    if (cmd.throttle > 0.0) {
                        mode = EngineMode::Starting;
                        start_tick = tick;
                        event("start_sequence", t);
                    }
                    break;
                case EngineMode::Starting:
                    target = 0.0;
                    if (cmd.throttle <= 0.0) {
                        mode = EngineMode::Off;
                        event("start_aborted", t);
                    }
                    break;
                case EngineMode::Running:
                    target = cmd.throttle;
                    if (cmd.throttle <= 0.0) {
                        mode = EngineMode::ShuttingDown;
                        target = 0.0;
                        event("shutdown", t);
                    }
                    break;
                case EngineMode::ShuttingDown:
                    target = 0.0;
                    if (y.eta <= sc.vehicle.engine.shutdown_complete_throttle) {
                        mode = EngineMode::Off;
                        y.eta = 0.0;
                        event("engine_off", t);
                    }
                    break;
                case EngineMode::Failed:
                    target = 0.0;
                    break;
            }
            // Ignition after the delay (also the same tick when the delay is zero).
            if (mode == EngineMode::Starting && tick - start_tick >= ignition_delay_ticks) {
                mode = EngineMode::Running;
                target = cmd.throttle;
                event("ignition", t);
            }
        }

        ctx.gimbal_pitch_rad = cmd.gimbal_pitch_rad;
        ctx.gimbal_yaw_rad = cmd.gimbal_yaw_rad;
        ctx.throttle_target = target;
        ctx.propellant_available = !depleted;
        ctx.on_pad = false;
        if (on_pad) {
            ctx.on_pad = true;
            if (!world::remains_on_pad(y, ctx)) {
                on_pad = false;
                ctx.on_pad = false;
                event("liftoff", t);
            }
        }

        // 2b. IMU increments over [t, t + h) with this tick's actuator and pad state.
        if (realistic) {
            const world::VehicleState d = world::vehicle_derivative(y, ctx);
            sensor_suite.accumulate(y, d, world::gravity_L(sc.gravity, y.r_L), h);
        }

        // 3. Telemetry at the start of the tick.
        if (sink != nullptr && tick % sc.telemetry_period_ticks == 0) {
            sink->row(make_row(tick, t, y, false));
        }

        // 4. Physics. Events inside the step are located by bisection.
        double remaining = h;
        double t_local = t;
        while (remaining > 0.0) {
            const auto ground = [&ctx](const world::VehicleState& s) { return !ctx.on_pad && s.r_L.z < 0.0; };
            const auto empty = [&ctx, m_empty](const world::VehicleState& s) {
                return ctx.propellant_available && s.m_kg < m_empty;
            };
            const world::VehicleState y1 = rk4(y, ctx, remaining);
            if (!ground(y1) && !empty(y1)) {
                y = y1;
                t_local += remaining;
                remaining = 0.0;
                break;
            }
            double lo = 0.0;
            double hi = remaining;
            while (hi - lo > sc.event_time_tolerance_s) {
                const double mid = 0.5 * (lo + hi);
                const world::VehicleState ym = rk4(y, ctx, mid);
                if (ground(ym) || empty(ym)) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            world::VehicleState ye = rk4(y, ctx, hi);
            if (ground(ye)) {
                res.termination = "ground_contact";
                res.t_end_s = t_local + hi;
                res.ticks = tick;
                res.final_state = ye;
                event("ground_contact", res.t_end_s);
                if (sink != nullptr) {
                    sink->row(make_row(tick, res.t_end_s, ye, true));
                }
                return res;
            }
            // Flameout: usable propellant exhausted inside this step.
            ye.m_kg = m_empty;  // remove the bisection's sub-nanosecond overshoot
            ye.eta = 0.0;
            depleted = true;
            mode = EngineMode::Off;
            target = 0.0;
            ctx.propellant_available = false;
            ctx.throttle_target = 0.0;
            y = ye;
            t_local += hi;
            remaining -= hi;
            event("flameout", t_local);
            res.apogee_m = std::max(res.apogee_m, y.r_L.z);
        }
        res.apogee_m = std::max(res.apogee_m, y.r_L.z);
    }
}

}  // namespace vtvl::sim
