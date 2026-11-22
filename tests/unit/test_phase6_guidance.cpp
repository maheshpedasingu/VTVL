// Phase 6c: hop guidance (model M-14; GDN-01 state machine, GDN-02 pitch program
// and apogee).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <numbers>
#include <string>
#include <vector>

#include "core/frames.hpp"
#include "core/quaternion.hpp"
#include "fsw/guidance.hpp"
#include "sim/executive.hpp"
#include "sim/scenario.hpp"

using vtvl::core::Vec3;
using vtvl::interfaces::FlightPhase;

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;
const std::filesystem::path kSource = VTVL_SOURCE_DIR;

vtvl::sim::Scenario scenario(const char* name) {
    return vtvl::sim::load_scenario(kSource / "config" / "scenarios" / name);
}

class CollectRows : public vtvl::sim::TelemetrySink {
public:
    void row(const vtvl::sim::TelemetryRow& r) override { rows.push_back(r); }
    std::vector<vtvl::sim::TelemetryRow> rows;
};

std::vector<std::string> guidance_events(const vtvl::sim::RunResult& res) {
    std::vector<std::string> out;
    for (const auto& e : res.events) {
        if (e.name.rfind("guidance ", 0) == 0) {
            out.push_back(e.name);
        }
    }
    return out;
}

bool starts_with(const std::string& s, const std::string& prefix) { return s.rfind(prefix, 0) == 0; }

vtvl::fsw::GuidanceInput valid_input(double t, double z, double vz) {
    vtvl::fsw::GuidanceInput in;
    in.t_s = t;
    in.valid = true;
    in.r_L = {0.0, 0.0, z};
    in.v_L = {0.0, 0.0, vz};
    in.q_LB = vtvl::fsw::fsw_upright_attitude();
    in.usable_propellant_kg = 2400.0;
    return in;
}

}  // namespace

// The predictor against the simulation itself: from the true state at the cutoff
// command of the open-loop hop (vertical, first-order engine), predict the apogee.
TEST(Phase6Guidance, PredictorMatchesTheSimulatedApogee) {
    const auto sc = scenario("hop_open_loop.toml");
    CollectRows rows;
    const auto res = vtvl::sim::run_simulation(sc, &rows);
    const vtvl::sim::TelemetryRow* at_cutoff = nullptr;
    for (const auto& r : rows.rows) {
        if (std::abs(r.t_s - 19.0) < 1e-9) {
            at_cutoff = &r;
        }
    }
    ASSERT_TRUE(at_cutoff != nullptr);
    EXPECT_NEAR(at_cutoff->state.eta, 1.0, 1e-9);  // steady full throttle at cutoff
    vtvl::fsw::PredictorInput in;
    in.r_L = at_cutoff->state.r_L;
    in.v_L = at_cutoff->state.v_L;
    in.thrust_dir_L = vtvl::core::rotate(at_cutoff->state.q_LB, vtvl::core::kXHat);
    in.mass_kg = at_cutoff->state.m_kg;
    in.eta = 1.0;
    const auto model = scenario("guided_hop_ideal.toml").guidance.model;
    const vtvl::fsw::StdAtmosphere atm(model.earth_radius_m);
    const auto p = vtvl::fsw::predict_apogee(in, model, atm);
    EXPECT_NEAR(p.apogee_m, res.apogee_m, 0.01);  // 949.4 m (same models as the truth: 0.2 mm)
    EXPECT_LT(p.steps, 400);                     // cheap enough for 100 Hz near cutoff
}

TEST(Phase6Guidance, PredictorStepSizeConverges) {
    auto model = scenario("guided_hop_ideal.toml").guidance.model;
    vtvl::fsw::PredictorInput in;
    in.r_L = {0.0, 0.0, 300.0};
    in.v_L = {8.0, 0.0, 90.0};
    in.thrust_dir_L = vtvl::core::normalized(Vec3{0.087, 0.0, 1.0});
    in.mass_kg = 3600.0;
    in.eta = 1.0;
    const vtvl::fsw::StdAtmosphere atm(model.earth_radius_m);
    const double coarse = vtvl::fsw::predict_apogee(in, model, atm).apogee_m;
    model.coast_step_s = 0.01;
    model.tailoff_step_s = 0.002;
    const double fine = vtvl::fsw::predict_apogee(in, model, atm).apogee_m;
    EXPECT_NEAR(coarse, fine, 0.02);  // the default steps cost < 2 cm
}

// GDN-01: every transition in order, once, each with its guard; GDN-02 on truth.
TEST(Phase6Guidance, GuidedHopFollowsTheStateMachineAndReachesTheTargetApogee) {
    const auto sc = scenario("guided_hop_ideal.toml");
    CollectRows rows;
    const auto res = vtvl::sim::run_simulation(sc, &rows);
    const auto ev = guidance_events(res);
    const std::vector<std::string> expected{
        "guidance PadHold -> Ignition: t ",
        "guidance Ignition -> VerticalRise: vertical speed ",
        "guidance VerticalRise -> PitchOver: altitude ",
        "guidance PitchOver -> PoweredAscent: reference tilt ",
        "guidance PoweredAscent -> Coast: predicted apogee ",
        "guidance Coast -> Descent: vertical speed "};
    ASSERT_EQ(ev.size(), expected.size());
    for (std::size_t i = 0; i < ev.size(); ++i) {
        EXPECT_TRUE(starts_with(ev[i], expected[i]));
    }
    EXPECT_TRUE(res.rejected_commands == 0);
    EXPECT_NEAR(res.apogee_m, 500.0, 0.01 * 500.0);
    // The pitch program, on truth: 5 deg toward local +x while holding.
    bool saw_hold = false;
    for (const auto& r : rows.rows) {
        if (r.phase == FlightPhase::PoweredAscent && r.t_s > 12.5) {
            saw_hold = true;
            const Vec3 axis = vtvl::core::rotate(r.state.q_LB, vtvl::core::kXHat);
            EXPECT_NEAR(std::acos(std::clamp(axis.z, -1.0, 1.0)), 5.0 * kDeg, 0.3 * kDeg);
            EXPECT_GT(axis.x, 0.0);
            EXPECT_LT(std::abs(axis.y), 1e-6);
        }
        if (r.phase == FlightPhase::VerticalRise) {
            EXPECT_LT(vtvl::core::tilt_from_vertical(r.state.q_LB), 0.05 * kDeg);
        }
    }
    EXPECT_TRUE(saw_hold);
}

TEST(Phase6Guidance, NoLiftoffAbortsAndShutsTheEngineDown) {
    auto sc = scenario("guided_hop_ideal.toml");
    sc.guidance.throttle = 0.4;  // 19 kN against 39 kN of weight: cannot lift off
    sc.max_time_s = 12.0;
    const auto res = vtvl::sim::run_simulation(sc, nullptr);
    const auto ev = guidance_events(res);
    ASSERT_EQ(ev.size(), std::size_t{2});
    EXPECT_TRUE(starts_with(ev[1], "guidance Ignition -> Abort: no liftoff "));
    bool cutoff = false;
    for (const auto& e : res.events) {
        cutoff = cutoff || e.name == "cutoff_command";
        EXPECT_TRUE(e.name != "liftoff");
    }
    EXPECT_TRUE(cutoff);
    EXPECT_NEAR(res.final_state.r_L.z, sc.initial.r_L.z, 0.0);  // still standing on the pad
}

TEST(Phase6Guidance, PropellantReserveCutsTheEngineFirst) {
    auto sc = scenario("guided_hop_ideal.toml");
    sc.guidance.propellant_reserve_kg = 2300.0;  // only 100 kg may be burned
    const auto res = vtvl::sim::run_simulation(sc, nullptr);
    bool reserve = false;
    for (const auto& e : guidance_events(res)) {
        reserve = reserve || (e.find("-> Coast: usable propellant") != std::string::npos);
    }
    EXPECT_TRUE(reserve);
    EXPECT_LT(res.apogee_m, 100.0);
}

TEST(Phase6Guidance, IgnitionWaitsForNavigationAndLogsItOnce) {
    auto cfg = scenario("guided_hop_ideal.toml").guidance;
    vtvl::fsw::HopGuidance g(cfg);
    auto in = valid_input(1.5, 0.0, 0.0);
    in.valid = false;
    auto out = g.step(in);
    EXPECT_TRUE(out.phase == FlightPhase::PadHold);
    EXPECT_NEAR(out.throttle, 0.0, 0.0);
    ASSERT_EQ(out.events.size(), std::size_t{1});
    in.t_s = 1.51;
    EXPECT_TRUE(g.step(in).events.empty());  // logged once, not every cycle
    out = g.step(valid_input(1.52, 0.0, 0.0));
    EXPECT_TRUE(out.phase == FlightPhase::Ignition);
    EXPECT_NEAR(out.throttle, 1.0, 0.0);
    EXPECT_FALSE(out.attitude_control);  // no attitude control on the pad
}

TEST(Phase6Guidance, PitchReferenceRateMatchesItsAttitude) {
    auto cfg = scenario("guided_hop_ideal.toml").guidance;
    cfg.pitch_azimuth_rad = 30.0 * kDeg;
    vtvl::fsw::HopGuidance g(cfg);
    (void)g.step(valid_input(1.0, 0.0, 0.0));
    (void)g.step(valid_input(1.01, 0.0, 1.0));
    (void)g.step(valid_input(4.0, 31.0, 20.0));  // -> PitchOver at t = 4
    const double dt = 1e-4;
    const auto a = g.step(valid_input(6.0, 60.0, 25.0));
    const auto b = g.step(valid_input(6.0 + dt, 60.0, 25.0));
    ASSERT_TRUE(a.phase == FlightPhase::PitchOver);
    const Vec3 rate = (1.0 / dt) * vtvl::core::to_rotation_vector(vtvl::core::conjugate(a.q_LB_ref) * b.q_LB_ref);
    EXPECT_NEAR(rate.x, a.w_B_ref.x, 1e-9);
    EXPECT_NEAR(rate.y, a.w_B_ref.y, 1e-9);
    EXPECT_NEAR(rate.z, a.w_B_ref.z, 1e-9);
    // 2 s into the pitch-over at 1 deg/s: 2 deg toward azimuth 30 deg.
    const Vec3 axis = vtvl::core::rotate(a.q_LB_ref, vtvl::core::kXHat);
    EXPECT_NEAR(std::acos(std::clamp(axis.z, -1.0, 1.0)), 2.0 * kDeg, 1e-12);
    EXPECT_NEAR(std::atan2(axis.y, axis.x), 30.0 * kDeg, 1e-9);
}
