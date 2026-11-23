// packets.hpp - the ONLY data that crosses the flight-computer boundary
// (Architecture interfaces IF-05 and IF-06; requirement FSW-01).
//
//   physical world --(SensorPacket)-->  flight software
//   physical world <--(ActuatorCommand)-- flight software
//
// The flight software (src/fsw) may include this header and src/core, nothing
// from src/world, src/sim or src/sensors. Test V-14 enforces that rule.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "core/matrix.hpp"
#include "core/quaternion.hpp"
#include "core/vec3.hpp"

namespace vtvl::interfaces {

// Realistic measurements (Phase 5, models M-10, M-11). Each carries the time at
// which it was MEASURED (t_meas_s); because of sensor delay it reaches the flight
// computer later. `fresh` is true only in the first packet that delivers it.

// IMU sample: integrated over (t_meas - dt, t_meas], sensor axes = body axes
// (mounting at the CoM; misalignment is an error term, not a mounting rotation).
struct ImuSample {
    double t_meas_s{0.0};
    double dt_s{0.0};
    core::Vec3 delta_v_B{};      // integral of specific force [m/s]
    core::Vec3 delta_theta_B{};  // integral of body rate [rad]
    bool fresh{false};
};

struct ScalarSample {  // barometer pressure [Pa], altimeter range [m], gauge mass [kg]
    double t_meas_s{0.0};
    double value{0.0};
    bool valid{false};  // altimeter: false when out of range or beam too steep
    bool fresh{false};
};

struct GnssSample {
    double t_meas_s{0.0};
    core::Vec3 r_L{};  // [m]
    core::Vec3 v_L{};  // [m/s]
    bool fresh{false};
};

// Pad alignment (Phase 5b): the ground system's survey of the vehicle on the pad
// (position, velocity, attitude), with errors. Delivered once, in the first
// packet; it initialises the navigation filter. It is a measurement, not truth.
struct AlignmentSample {
    double t_meas_s{0.0};
    core::Vec3 r_L{};
    core::Vec3 v_L{};
    core::Quaternion q_LB{};
    bool fresh{false};
};

// What the flight computer is told at each of its cycles.
struct SensorPacket {
    std::int64_t tick{0};    // simulation tick at which the packet was produced
    double t_s{0.0};         // flight-computer clock [s]
    bool valid{false};
    // Link data (Phase 9a, requirement FM-07). seq counts sensor packets from 1; a
    // gap means packets were lost, a repeat or a step back means a duplicate or
    // out-of-order delivery. applied_command_seq is the actuator side's report of the
    // last flight-software command it applied (0: none yet), so the flight software
    // can measure command latency instead of inferring it.
    std::uint64_t seq{0};
    std::uint64_t applied_command_seq{0};

    // Realistic sensors (from_truth == false).
    ImuSample imu;
    ScalarSample baro;        // static pressure [Pa]
    ScalarSample altimeter;   // range along -x_b to the ground [m]
    GnssSample gnss;
    ScalarSample propellant;  // usable propellant gauge [kg]
    AlignmentSample alignment;
    // Leg touchdown switches (Phase 7b): closed (and latched) once any leg has been
    // compressed past the switch threshold, after the switch delay. A real sensor:
    // present in both sensor modes.
    bool leg_contact{false};
    // Gimbal position readback (Phase 8c): the actuators' own position sensors, as
    // fitted to real gimbal actuators. Assumed exact (no noise model). Present in
    // both sensor modes; the fault monitor compares it with the commands.
    double gimbal_pitch_meas_rad{0.0};
    double gimbal_yaw_meas_rad{0.0};

    // Ideal test-mode sensor ONLY (from_truth == true): ground truth copied in.
    // Requires the scenario flag truth_access = true (requirement FSW-02).
    bool from_truth{false};
    core::Vec3 r_L{};
    core::Vec3 v_L{};
    core::Quaternion q_LB{};
    core::Vec3 w_B{};
    core::Vec3 specific_force_B{};  // (thrust + aero) / m, body axes [m/s^2]
    double propellant_kg{0.0};  // usable propellant [kg] (ideal and realistic: gauge value)
};

// Flight phases reported by the flight software (for telemetry only).
// Flight phases. 0-2: the open-loop programs (Phases 2-6b). 3-8: guided flight
// (Phase 6c, GDN-01): Coast means engine cut off and still rising. 9-11: landing
// (Phase 7b).
enum class FlightPhase : int {
    PadHold = 0,
    Burn = 1,
    Coast = 2,
    Ignition = 3,       // start commanded, waiting for liftoff
    VerticalRise = 4,
    PitchOver = 5,      // reference tilt ramping toward the programmed angle
    PoweredAscent = 6,  // holding the programmed tilt, engine on
    Descent = 7,        // past apogee
    Abort = 8,          // engine off, attitude control off
    LandingBurn = 9,    // Phase 7b: engine on, following the deceleration profile
    TerminalDescent = 10,  // constant slow descent over the last metres
    Landed = 11,        // leg switches closed: engine cut off, control off
};

// Navigation telemetry: the flight software's estimate, sent down for logging
// (requirement SEN-06). The simulation records it; it never feeds back into the
// physics. Error state (19): dr(0..2) dv(3..5) dtheta(6..8, body) db_a(9..11)
// db_g(12..14) db_baro(15) dk_a(16..18): accelerometer error per unit of axial
// specific force (x scale factor and the two misalignments into y and z).
inline constexpr std::size_t kNavStates = 19;

struct NisRecord {
    const char* sensor{""};  // "baro", "altimeter", "gnss"
    double t_meas_s{0.0};
    double nis{0.0};         // normalised innovation squared
    int dof{0};
    bool accepted{false};    // false: rejected by the innovation gate (NAV-03)
    double nis_velocity{-1.0};  // gnss only (Phase 8c): NIS of the velocity part (3 dof)
};

struct NavTelemetry {
    bool valid{false};
    double t_s{0.0};  // time the estimate refers to (latest IMU sample)
    core::Vec3 r_L{};
    core::Vec3 v_L{};
    core::Quaternion q_LB{};
    core::Vec3 accel_bias_B{};
    core::Vec3 gyro_bias_B{};
    double baro_bias_pa{0.0};
    core::Vec3 accel_axial_coupling{};  // k_a
    core::Matrix<kNavStates, kNavStates> P{};
    std::vector<NisRecord> nis;  // measurements processed in this cycle
};

// What the flight computer asks the actuators to do.
struct ActuatorCommand {
    // Link data (Phase 9a, FM-07): seq counts commands from 1 (0: not from the flight
    // software, e.g. the initial engine-off command); sensor_seq is the sensor packet
    // the command answers.
    std::uint64_t seq{0};
    std::uint64_t sensor_seq{0};
    double throttle{0.0};  // 0 = engine off; otherwise in [throttle_min, throttle_max]
    // Engine gimbal deflections [rad], each within +/- the vehicle's gimbal limit.
    // Convention in src/world/rigid_body.hpp (nozzle axis = Rz(yaw) Ry(pitch) x_b).
    double gimbal_pitch_rad{0.0};
    double gimbal_yaw_rad{0.0};
    // Roll thrusters: firing time in this flight-software cycle [s], signed
    // (+: positive roll moment about x_b). Fires from the start of the cycle;
    // shorter than the valve's minimum on-time means no firing.
    double rcs_roll_on_time_s{0.0};
    FlightPhase phase{FlightPhase::PadHold};
};

// Phase 9c (FM-11): a fault injection inside the flight software, sent as its own
// message and accepted only in test mode (never in a flight build). It stands for a
// software or memory fault; injected faults elsewhere stay on the world side.
enum class TestCommandKind : std::uint32_t { CorruptNavigation = 1 };

struct TestCommand {
    TestCommandKind kind{TestCommandKind::CorruptNavigation};
    core::Vec3 dr{};  // added to the navigation position estimate [m]
    core::Vec3 dv{};  // added to the velocity estimate [m/s]
};

}  // namespace vtvl::interfaces
