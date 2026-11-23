#include "sim/executive.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <exception>
#include <memory>
#include <stdexcept>
#include <limits>
#include <string>
#include <numbers>
#include <utility>

#include "core/rk4.hpp"
#include "fsw/command_validation.hpp"
#include "fsw/flight_software.hpp"
#include "fsw/open_loop_hop.hpp"
#include "interfaces/wire.hpp"
#include "sim/flight_computer.hpp"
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

// Phase 8c: what a sensor fault does to the packet the flight computer receives.
void inject_packet_fault(const FaultSpec& f, double t, interfaces::SensorPacket& p) {
    constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
    const std::string& s = f.sensor;
    switch (f.type) {
        case FaultType::SensorDropout:
            if (s == "imu") { p.imu.fresh = false; }
            if (s == "baro") { p.baro.fresh = false; }
            if (s == "altimeter") { p.altimeter.fresh = false; }
            if (s == "gnss") { p.gnss.fresh = false; }
            break;
        case FaultType::SensorBias:
            if (s == "gnss" && p.gnss.fresh) { p.gnss.r_L += f.vector; }
            if (s == "baro" && p.baro.fresh) { p.baro.value += f.magnitude + f.rate * (t - f.start_s); }
            if (s == "altimeter" && p.altimeter.fresh && p.altimeter.valid) { p.altimeter.value += f.magnitude; }
            if (s == "imu_accel" && p.imu.fresh) { p.imu.delta_v_B += p.imu.dt_s * f.vector; }
            if (s == "imu_gyro" && p.imu.fresh) { p.imu.delta_theta_B += p.imu.dt_s * f.vector; }
            break;
        case FaultType::SensorNan:
            if (s == "imu" && p.imu.fresh) { p.imu.delta_v_B.x = kNan; }
            if (s == "baro" && p.baro.fresh) { p.baro.value = kNan; }
            if (s == "altimeter" && p.altimeter.fresh) { p.altimeter.value = kNan; }
            if (s == "gnss" && p.gnss.fresh) { p.gnss.r_L.z = kNan; }
            if (s == "propellant" && p.propellant.fresh) {
                p.propellant.value = kNan;
                p.propellant_kg = kNan;
            }
            break;
        case FaultType::LegSwitchSpurious:
            p.leg_contact = true;
            break;
        case FaultType::LegSwitchOpen:
            p.leg_contact = false;
            break;
        default:
            break;
    }
}

}  // namespace

namespace {

// True error of a navigation frame against the truth at the frame's time.
NavRecord nav_error(const interfaces::NavTelemetry& n, const world::VehicleState& truth,
                    const sensors::SensorSuite& suite) {
    NavRecord r;
    r.nav = n;
    auto& e = r.error;
    e.set_segment3(0, truth.r_L - n.r_L);
    e.set_segment3(3, truth.v_L - n.v_L);
    e.set_segment3(6, core::to_rotation_vector(core::conjugate(n.q_LB) * truth.q_LB));
    e.set_segment3(9, suite.imu_errors().accel_bias - n.accel_bias_B);
    e.set_segment3(12, suite.imu_errors().gyro_bias - n.gyro_bias_B);
    e.a[15] = suite.baro_bias_pa() - n.baro_bias_pa;
    // True axial coupling: first column of (I + S) M, minus the unit vector.
    const auto& am = suite.imu_errors().accel_matrix.m;
    e.set_segment3(16, core::Vec3{am[0][0] - 1.0, am[1][0], am[2][0]} - n.accel_axial_coupling);
    // A corrupted estimate (a fault test without the monitor) has no meaningful NEES.
    bool finite = true;
    for (std::size_t i = 0; i < interfaces::kNavStates; ++i) {
        finite = finite && std::isfinite(e.a[i]);
        for (std::size_t j = 0; j < interfaces::kNavStates; ++j) {
            finite = finite && std::isfinite(n.P(i, j));
        }
    }
    if (!finite) {
        r.nees = r.nees_pos = r.nees_vel = r.nees_att = std::numeric_limits<double>::quiet_NaN();
        return r;
    }
    r.nees = core::mahalanobis_squared(n.P, e);
    const auto block = [&](std::size_t i0) {
        core::Matrix<3, 3> p3;
        core::Vector<3> e3;
        for (std::size_t i = 0; i < 3; ++i) {
            e3.a[i] = e.a[i0 + i];
            for (std::size_t j = 0; j < 3; ++j) {
                p3(i, j) = n.P(i0 + i, i0 + j);
            }
        }
        return core::mahalanobis_squared(p3, e3);
    };
    r.nees_pos = block(0);
    r.nees_vel = block(3);
    r.nees_att = block(6);
    return r;
}

}  // namespace

RunResult run_simulation(const Scenario& sc, TelemetrySink* sink, sensors::MeasurementSink* measurements,
                         NavigationSink* navigation) {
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
    // With the leg contact model, a vehicle "on the pad" simply stands on its legs
    // (P7-05): no rigid hold; it is airborne once no leg touches the ground.
    bool on_pad = sc.initial_on_pad && !(sc.landing_contact && sc.vehicle.legs.count > 0);
    bool on_legs = sc.initial_on_pad && !on_pad;
    bool depleted = (y.m_kg - m_empty) <= 0.0;
    EngineMode mode = EngineMode::Off;
    std::int64_t start_tick = 0;
    double target = 0.0;

    const std::unique_ptr<FlightComputer> flight_computer = make_flight_computer(sc);
    // Recent truth states by tick, to score navigation frames (which refer to the
    // latest IMU sample, slightly in the past).
    std::deque<std::pair<std::int64_t, world::VehicleState>> truth_history;
    constexpr std::size_t kTruthHistory = 200;
    const double fsw_period_s = static_cast<double>(sc.fsw_period_ticks) * static_cast<double>(sc.tick_us) / 1.0e6;
    fsw::CommandValidator validator({sc.vehicle.engine.throttle_min, sc.vehicle.engine.throttle_max,
                                     sc.vehicle.engine.gimbal_limit_rad, sc.vehicle.engine.gimbal_rate_limit_rad_s,
                                     fsw_period_s});
    std::int64_t rcs_cycle_start = 0;  // tick at which the current RCS firing began
    std::int64_t rcs_ticks = 0;        // firing length in ticks (0: not firing)
    int rcs_direction = 0;
    interfaces::ActuatorCommand cmd;  // engine off until the flight software says otherwise
    cmd.throttle = 0.0;

    sensors::SensorSuite sensor_suite(sc.vehicle.sensors, static_cast<std::uint64_t>(sc.seed));
    constexpr double kGroundZ = 0.0;  // flat ground: the pad surface (D2, P7-01)

    world::DynamicsContext ctx;
    ctx.gravity = &sc.gravity;
    ctx.atmosphere = &sc.atmosphere;
    ctx.aero = &sc.vehicle.aero;
    ctx.rcs = &sc.vehicle.rcs;
    ctx.mass_model = &sc.vehicle.mass_model;
    ctx.dry_mass_kg = sc.vehicle.dry_mass_kg;
    world::EngineParams engine_live = sc.vehicle.engine;  // the TRUE engine (faults change it)
    ctx.engine = &engine_live;
    ctx.engine_dynamics = sc.engine_dynamics;
    ctx.legs = &sc.vehicle.legs;
    ctx.wind = &sc.wind;
    world::Turbulence turbulence(sc.wind, static_cast<std::uint64_t>(sc.seed));
    const bool has_legs = sc.vehicle.legs.count > 0;
    ctx.contact_enabled = sc.landing_contact && has_legs;
    bool touched = false;              // a foot has reached the ground
    std::int64_t switch_closed_tick = -1;  // leg touchdown switches (latched)
    const auto switch_delay_ticks = static_cast<std::int64_t>(std::llround(sc.vehicle.leg_switch_delay_s / h));
    std::int64_t settled_ticks = 0;    // consecutive ticks at rest on all legs
    constexpr double kTipOverRad = 45.0 * std::numbers::pi / 180.0;
    // No collision point is farther from the CoM than `reach` (1 m margin on the CoM's
    // travel), so above that height the (costly) geometry is not needed.
    double reach = 0.0;
    if (has_legs) {
        const double x_full = world::mass_properties(sc.vehicle.mass_model, sc.vehicle.propellant_capacity_kg).x_cm_m;
        const double x_empty = world::mass_properties(sc.vehicle.mass_model, 0.0).x_cm_m;
        reach = std::max(world::geometry_reach(sc.vehicle.legs, x_full), world::geometry_reach(sc.vehicle.legs, x_empty)) +
                1.0;
    }
    const auto foot_z = [&](const world::VehicleState& s) {
        if (!has_legs) {
            return s.r_L.z;  // no legs: the CoM itself must stay above the ground
        }
        if (s.r_L.z > reach) {
            return s.r_L.z - reach;  // a lower bound, and positive: nothing is near the ground
        }
        return world::lowest_point_z(sc.vehicle.legs, s.r_L, s.q_LB, world::vehicle_mass_properties(s, ctx).x_cm_m);
    };

    const auto structure_z = [&](const world::VehicleState& s) {
        if (s.r_L.z > reach) {
            return s.r_L.z - reach;
        }
        return world::lowest_structure_z(sc.vehicle.legs, s.r_L, s.q_LB, world::vehicle_mass_properties(s, ctx).x_cm_m);
    };

    RunResult res;
    res.apogee_m = y.r_L.z;
    const auto event = [&res, sink](const std::string& name, double t) {
        res.events.push_back({name, t});
        if (sink != nullptr) {
            sink->event(res.events.back());  // Phase 10c: the live stream shows events as they happen
        }
    };

    // Phase 8c fault state.
    bool fault_was_on = false;
    bool fsw_failed = false;
    double stuck_angle = 0.0;
    double slow_demand_pitch = 0.0, slow_demand_yaw = 0.0;
    std::deque<std::pair<std::int64_t, interfaces::ActuatorCommand>> delayed;
    const auto delay_ticks = static_cast<std::int64_t>(std::llround(sc.fault.magnitude / h));
    // A command reaching the actuators: engine command events, then the RCS firing,
    // whole ticks from now; a request shorter than the valve's minimum on-time does
    // not open it.
    // Link (Phase 9a): every exchange goes through the wire format (encode, then
    // decode, as a separate flight computer would receive it), with sequence numbers.
    std::uint64_t sensor_seq = 0;
    std::uint64_t applied_command_seq = 0;  // reported back to the flight software (FM-07)
    bool test_command_sent = false;         // FM-11
    const auto apply_command = [&](const interfaces::ActuatorCommand& c, std::int64_t tick, double t) {
        applied_command_seq = c.seq;
        if (cmd.throttle <= 0.0 && c.throttle > 0.0) {
            event("ignition_command", t);
        } else if (cmd.throttle > 0.0 && c.throttle <= 0.0) {
            event("cutoff_command", t);
        }
        cmd = c;
        const double on = std::abs(cmd.rcs_roll_on_time_s);
        rcs_ticks = (on + 1e-12 >= sc.vehicle.rcs.min_on_time_s) ? static_cast<std::int64_t>(std::llround(on / h)) : 0;
        rcs_direction = (cmd.rcs_roll_on_time_s > 0.0) - (cmd.rcs_roll_on_time_s < 0.0);
        rcs_cycle_start = tick;
    };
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
            if (touched) {
                res.touchdown.outcome = "not_settled";
            }
            res.termination = "max_time";
            res.t_end_s = t;
            res.ticks = tick;
            res.final_state = y;
            if (sink != nullptr) {
                sink->row(make_row(tick, t, y, true));
            }
            return res;
        }

        // Wind (Phase 8a): turbulence and gust held over this tick.
        if (sc.wind.enabled) {
            ctx.wind_unsteady_L = turbulence.value() + world::gust_L(sc.wind, t);
        }

        // 0. Realistic sensors sample the truth state at the start of the tick.
        if (realistic) {
            truth_history.emplace_back(tick, y);
            if (truth_history.size() > kTruthHistory) {
                truth_history.pop_front();
            }
            sensor_suite.sample(tick, t, y, world::evaluate_forces(y, ctx), kGroundZ, usable(y), measurements);
        }

        // Phase 8c: faults active this tick (see sim/faults.hpp).
        const FaultSpec& fault = sc.fault;
        const bool fault_on = fault.active(t);
        if (fault.type != FaultType::None && fault_on != fault_was_on) {
            event(std::string(fault_on ? "fault_injected: " : "fault_removed: ") + fault.type_name +
                      (fault.sensor.empty() ? "" : " " + fault.sensor) + (fault.axis.empty() ? "" : " " + fault.axis),
                  t);
            fault_was_on = fault_on;
            if (fault_on && fault.type == FaultType::GimbalStuck) {
                stuck_angle = fault.axis == "pitch" ? y.gimbal_pitch : y.gimbal_yaw;
            }
        }
        engine_live.isp_vacuum_s = (fault_on && fault.type == FaultType::EngineUnderperformance)
                                       ? sc.vehicle.engine.isp_vacuum_s * fault.magnitude
                                       : sc.vehicle.engine.isp_vacuum_s;

        // 1. Flight software cycle: sensor packet in, validated command out. With the
        // "packet_loss" fault the flight computer receives nothing and does not run;
        // the actuators hold the last command.
        const bool fsw_cycle = tick % sc.fsw_period_ticks == 0;
        if (fsw_cycle && !fsw_failed) {
            ++sensor_seq;  // a lost packet still uses its number: the receiver sees the gap
        }
        if (fsw_cycle && !fsw_failed && !(fault_on && fault.type == FaultType::PacketLoss)) {
            interfaces::SensorPacket packet =
                realistic ? sensor_suite.packet(tick, t)
                          : sensors::measure_ideal(tick, t, y, usable(y),
                                                   (1.0 / y.m_kg) * world::evaluate_forces(y, ctx).force_B);
            packet.leg_contact = switch_closed_tick >= 0 && tick >= switch_closed_tick + switch_delay_ticks;
            packet.gimbal_pitch_meas_rad = y.gimbal_pitch;
            packet.gimbal_yaw_meas_rad = y.gimbal_yaw;
            if (fault_on) {
                inject_packet_fault(fault, t, packet);
            }
            // A flight-software exception is a crashed flight computer: logged, and from
            // then on nothing runs; the actuators hold the last command (Phase 8c).
            packet.seq = sensor_seq;
            packet.applied_command_seq = applied_command_seq;
            // Every packet and reply crosses the boundary in the wire format, whether the
            // flight software runs here or as its own process (Phase 9a/9b).
            // FM-11: a fault inside the flight software is a test command, sent once at
            // the fault's start, before that cycle's packet; accepted only in test mode.
            if (fault.type == FaultType::NavCorruption && !test_command_sent && t >= fault.start_s - 1e-9) {
                test_command_sent = true;
                interfaces::TestCommand tc;
                tc.kind = interfaces::TestCommandKind::CorruptNavigation;
                tc.dr = fault.vector;
                tc.dv = fault.rate_vector;
                FlightComputerStep ack = flight_computer->test_command(tc);
                if (ack.failed) {
                    fsw_failed = true;
                    event("flight_software_failed: " + ack.failure, t);
                }
                for (auto& e : ack.out.events) {
                    event(std::move(e), t);
                }
            }
            fsw::FswOutput out;
            if (!fsw_failed) {
                FlightComputerStep step = flight_computer->step(packet);
                if (step.failed) {
                    fsw_failed = true;
                    event("flight_software_failed: " + step.failure, t);
                } else {
                    out = std::move(step.out);
                }
            }
            if (!fsw_failed) {
                if (navigation != nullptr && out.nav.valid) {
                    const auto k = static_cast<std::int64_t>(std::llround(out.nav.t_s / h));
                    for (const auto& [tk, state] : truth_history) {
                        if (tk == k) {
                            navigation->record(nav_error(out.nav, state, sensor_suite));
                            break;
                        }
                    }
                }
                for (const std::string& e : out.events) {
                    event(e, t);  // guidance transitions, each with its guard (GDN-01)
                }
                const fsw::ValidatedCommand v = validator.validate(out.command);
                if (v.rejected) {
                    ++res.rejected_commands;
                    event("command_rejected: " + v.reason, t);
                }
                if (fault_on && fault.type == FaultType::CommandDelay) {
                    delayed.emplace_back(tick + delay_ticks, v.command);  // reaches the actuators later
                } else {
                    delayed.clear();
                    apply_command(v.command, tick, t);
                }
            }
        }
        while (!delayed.empty() && delayed.front().first <= tick) {
            apply_command(delayed.front().second, tick, t);
            delayed.pop_front();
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
        if (fault_on && (fault.type == FaultType::GimbalStuck || fault.type == FaultType::GimbalSlow)) {
            double& c = fault.axis == "pitch" ? ctx.gimbal_pitch_rad : ctx.gimbal_yaw_rad;
            if (fault.type == FaultType::GimbalStuck) {
                c = stuck_angle;  // the actuator no longer moves
            } else {
                // A slow actuator: its demand moves at most magnitude x the rate limit.
                const double step = fault.magnitude * sc.vehicle.engine.gimbal_rate_limit_rad_s * h;
                double& d = fault.axis == "pitch" ? slow_demand_pitch : slow_demand_yaw;
                d += std::clamp(c - d, -step, step);
                c = d;
            }
        } else {
            slow_demand_pitch = y.gimbal_pitch;
            slow_demand_yaw = y.gimbal_yaw;
        }
        if (sc.engine_dynamics == world::EngineDynamics::Instant) {
            y.gimbal_pitch = cmd.gimbal_pitch_rad;  // ideal gimbal: no lag
            y.gimbal_yaw = cmd.gimbal_yaw_rad;
        }
        ctx.rcs_firing = (tick - rcs_cycle_start < rcs_ticks) ? rcs_direction : 0;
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

        // 3. Telemetry at the start of the tick.
        if (sink != nullptr && tick % sc.telemetry_period_ticks == 0) {
            sink->row(make_row(tick, t, y, false));
        }

        // 4. Physics. Events inside the step are located by bisection.
        const world::VehicleState y_before = y;
        double remaining = h;
        double t_local = t;
        while (remaining > 0.0) {
            const auto ground = [&](const world::VehicleState& s) {
                return !ctx.on_pad && !on_legs && !touched && foot_z(s) < 0.0;
            };
            // C4.1: on the legs, the structure (engine, body) must not reach the ground.
            const auto strike = [&](const world::VehicleState& s) {
                return ctx.contact_enabled && (touched || on_legs) && structure_z(s) < 0.0;
            };
            const auto empty = [&ctx, m_empty](const world::VehicleState& s) {
                return ctx.propellant_available && s.m_kg < m_empty;
            };
            const world::VehicleState y1 = rk4(y, ctx, remaining);
            if (!ground(y1) && !empty(y1) && !strike(y1)) {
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
                if (ground(ym) || empty(ym) || strike(ym)) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            world::VehicleState ye = rk4(y, ctx, hi);
            if (strike(ye)) {
                auto& td = res.touchdown;
                td.outcome = "crashed";
                td.within_limits = false;
                res.termination = "crashed";
                res.t_end_s = t_local + hi;
                res.ticks = tick;
                res.final_state = ye;
                event("structure_strike", res.t_end_s);
                if (sink != nullptr) {
                    sink->row(make_row(tick, res.t_end_s, ye, true));
                }
                return res;
            }
            if (ground(ye)) {
                auto& td = res.touchdown;
                td.occurred = true;
                td.t_s = t_local + hi;
                td.vertical_speed_m_s = -ye.v_L.z;
                td.horizontal_speed_m_s = std::hypot(ye.v_L.x, ye.v_L.y);
                td.tilt_rad = core::tilt_from_vertical(ye.q_LB);
                td.body_rate_rad_s = core::norm(ye.w_B);
                td.position_L = ye.r_L;
                if (sc.guidance.landing.enabled) {  // miss distance from the landing site
                    td.site_L = {sc.guidance.landing.site_x_m, sc.guidance.landing.site_y_m, 0.0};
                }
                // The structure (engine, body, nose) reached the ground before any foot.
                const bool nose_first =
                    has_legs && world::lowest_structure_z(sc.vehicle.legs, ye.r_L, ye.q_LB,
                                                          world::vehicle_mass_properties(ye, ctx).x_cm_m) <= 1e-6;
                if (nose_first) {
                    td.outcome = "crashed";
                }
                if (ctx.contact_enabled && !nose_first) {
                    // The legs take over: continue the step from the contact instant.
                    touched = true;
                    event("touchdown", td.t_s);
                    y = ye;
                    t_local += hi;
                    remaining -= hi;
                    continue;
                }
                res.termination = nose_first && ctx.contact_enabled ? "crashed" : "ground_contact";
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
        turbulence.step(h);  // once per tick (the value is held over the next tick)

        // Standing on the legs before liftoff: airborne once no leg touches.
        if (on_legs) {
            const auto c = world::ground_contact(sc.vehicle.legs, y.r_L, y.v_L, y.q_LB, y.w_B,
                                                 world::vehicle_mass_properties(y, ctx).x_cm_m);
            if (c.legs_in_contact == 0) {
                on_legs = false;
                event("liftoff", clock.time(tick + 1));
            }
        }

        // Phase 7a: after touchdown, watch the legs and decide how the landing ends.
        if (touched) {
            const auto c = world::ground_contact(sc.vehicle.legs, y.r_L, y.v_L, y.q_LB, y.w_B,
                                                 world::vehicle_mass_properties(y, ctx).x_cm_m);
            auto& td = res.touchdown;
            for (int i = 0; i < sc.vehicle.legs.count; ++i) {
                td.max_compression_m = std::max(td.max_compression_m, c.compression_m[static_cast<std::size_t>(i)]);
            }
            td.bottomed_out = td.bottomed_out || c.bottomed;
            if (switch_closed_tick < 0) {
                for (int i = 0; i < sc.vehicle.legs.count; ++i) {
                    if (c.compression_m[static_cast<std::size_t>(i)] >= sc.vehicle.leg_switch_threshold_m) {
                        switch_closed_tick = tick + 1;  // closed at the end of this tick
                        event("leg_switch_closed", clock.time(tick + 1));
                        break;
                    }
                }
            }
            const bool at_rest = c.legs_in_contact == sc.vehicle.legs.count && core::norm(y.v_L) < 0.05 &&
                                 core::norm(y.w_B) < 0.02;
            settled_ticks = at_rest ? settled_ticks + 1 : 0;
            const bool tipped = core::tilt_from_vertical(y.q_LB) > kTipOverRad;
            if (tipped || static_cast<double>(settled_ticks) * h >= 1.0) {
                // P7-03 as amended (FM-06): a landing needs the engine cut off; one
                // still burning on the ground is not a landing within limits.
                const bool engine_burning = mode == EngineMode::Starting || mode == EngineMode::Running;
                td.outcome = tipped ? "tipped_over" : (engine_burning ? "landed_engine_running" : "landed");
                td.within_limits = !tipped && !engine_burning && !td.bottomed_out &&
                                   td.vertical_speed_m_s <= sc.vehicle.td_max_vertical_speed_m_s &&
                                   td.horizontal_speed_m_s <= sc.vehicle.td_max_horizontal_speed_m_s &&
                                   td.tilt_rad <= sc.vehicle.td_max_tilt_rad &&
                                   td.body_rate_rad_s <= sc.vehicle.td_max_rate_rad_s;
                res.termination = td.outcome;
                res.t_end_s = clock.time(tick + 1);
                res.ticks = tick + 1;
                res.final_state = y;
                event(td.outcome, res.t_end_s);
                if (sink != nullptr) {
                    sink->row(make_row(tick + 1, res.t_end_s, y, true));
                }
                return res;
            }
        }

        // The last RCS pulse may overdraw the gas by at most one tick's flow (0.15 g).
        y.rcs_gas_kg = std::max(0.0, y.rcs_gas_kg);

        // 5. IMU increments over this tick, from the integrated motion itself.
        if (realistic) {
            sensor_suite.accumulate(y_before, y, world::gravity_L(sc.gravity, y_before.r_L),
                                    world::gravity_L(sc.gravity, y.r_L), h);
        }
    }
}

FaultSummary summarize_faults(const FaultSpec& fault, const std::vector<SimEvent>& events, double true_engine_ratio,
                              double engine_threshold) {
    FaultSummary f;
    f.injected = fault.type != FaultType::None;
    f.type = fault.type_name;
    f.start_s = f.injected ? fault.start_s : -1.0;
    f.end_s = fault.end_s();
    const std::string det = "fault_detected: ";
    const std::string resp = "fault_response: ";
    for (const SimEvent& e : events) {
        if (e.name.rfind(det, 0) == 0) {
            if (!f.injected || e.t_s < fault.start_s - 1e-9) {
                const bool engine = e.name.compare(det.size(), 23, "engine_underperformance") == 0;
                if (engine && true_engine_ratio < engine_threshold) {
                    ++f.dispersion_detections;
                } else {
                    ++f.false_alarms;
                }
            } else if (!f.detected) {
                f.detected = true;
                f.detection_t_s = e.t_s;
                f.classification = e.name.substr(det.size());
            }
        } else if (e.name.rfind(resp, 0) == 0 && f.injected && e.t_s >= fault.start_s - 1e-9) {
            f.responses.push_back(e.name.substr(resp.size()));
        }
    }
    return f;
}

}  // namespace vtvl::sim
