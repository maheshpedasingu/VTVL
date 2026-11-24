// Phase 16: entry guidance by bank-angle modulation (decision H6; ENT-02, ENT-V2). Vehicle,
// limits and dispersions are LABELLED PLACEHOLDERS (P15-02, P16).
#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

#include "orbit/constants.hpp"
#include "orbit/entry_guidance.hpp"
#include "orbit/frames.hpp"

namespace {

using namespace vtvl::orbit;
namespace en = vtvl::orbit::entry;
constexpr double kDeg = std::numbers::pi / 180.0;

State lunar_entry(double fpa_deg = -6.5) {
    return en::with_flight_path_angle({{earth::kRadius + 120e3, 0.0, 0.0}, {0.0, 11'000.0, 0.0}}, fpa_deg * kDeg);
}

en::GuidedResult guided(double range_km, double density = 1.0, double fpa_deg = -6.5) {
    const State s0 = lunar_entry(fpa_deg);
    const en::GuidanceParams gp;
    en::Options truth;
    truth.density_scale = density;
    return en::fly_guided(s0, 0.0, en::target_downrange(lunar_entry(), 0.0, range_km * 1e3), gp, gp.model, truth);
}

}  // namespace

TEST(Phase16Guidance, TargetIsTheRequestedDistanceAlongTheGroundTrack) {
    const State s0 = lunar_entry();
    const auto tg = en::target_downrange(s0, 0.0, 2'500e3);
    const auto u0 = vtvl::core::normalized(s0.r);  // ECEF = ECI at theta0 = 0
    const auto ut = vtvl::core::normalized(geodetic_to_ecef({tg.lat, tg.lon, 0.0}));
    const double arc = earth::kRadius * std::atan2(vtvl::core::norm(vtvl::core::cross(u0, ut)), vtvl::core::dot(u0, ut));
    EXPECT_NEAR(arc, 2'500e3, 1e3);  // geodetic vs spherical latitude: about 0.2 km here
    EXPECT_NEAR(tg.lat, 0.0, 1e-9);  // equatorial entry, eastward: the target is on the equator
    EXPECT_GT(tg.lon, 0.0);
}

TEST(Phase16Guidance, NominalEntryLandsOnTheTargetWithinTheLimits) {
    const auto r = guided(2'500.0);
    ASSERT_TRUE(r.reached);
    EXPECT_LT(r.miss, 2e3);  // measured 0.3 km
    EXPECT_LE(r.peak_g, 0.95 * 10.0 + 1e-3);
    EXPECT_LT(r.peak_heat_flux, 4.0e6);
    EXPECT_GE(r.reversals, 1);
    EXPECT_NEAR(r.density_estimate, 1.0, 1e-9);
    // The log is the flown bank, rate limited at 15 deg/s over 0.5 s steps.
    ASSERT_TRUE(r.log.size() > 100);
    for (std::size_t k = 1; k < r.log.size(); ++k) {
        EXPECT_LE(std::abs(r.log[k].bank - r.log[k - 1].bank), 7.5 * kDeg + 1e-12);
    }
}

TEST(Phase16Guidance, TheDensityEstimateLearnsAThinnerOrThickerAtmosphere) {
    // Without the estimate a 15 % thinner atmosphere sent the vehicle 128 km long at 2500 km
    // (measured before the estimate was added); with it the miss stays small.
    for (double rho : {0.85, 1.15}) {
        const auto r = guided(2'500.0, rho);
        ASSERT_TRUE(r.reached);
        EXPECT_NEAR(r.density_estimate, rho, 1e-3);  // sensed drag / modelled drag
        EXPECT_LT(r.miss, 3e3);
    }
}

TEST(Phase16Guidance, LimitsComeBeforeRange) {
    // 1100 km cannot be reached within 9.5 g from -6.5 deg: the guidance keeps the deceleration
    // limit and lands long rather than diving (measured 535 km long at 9.47 g). The shortest
    // reachable target is about 1400 km (1500 km lands within 12 km). Thick air (x1.15) at a
    // short target reached 10.49 g before the density estimate was added.
    for (double rho : {1.0, 1.15}) {
        const auto r = guided(1'100.0, rho);
        ASSERT_TRUE(r.reached);
        EXPECT_LT(r.peak_g, 0.95 * 10.0 + 0.05);
        EXPECT_GT(r.downrange_miss, 400e3);
    }
    const auto ok = guided(1'500.0, 1.15);
    ASSERT_TRUE(ok.reached);
    EXPECT_LT(ok.miss, 20e3);
    EXPECT_LT(ok.peak_g, 10.0);
}

// Full validation (T-01): a campaign or sweep; runs with ctest -L full (CI runs it).
TEST(Phase16Guidance, Full_EntV2_DispersedCampaignStaysWithinLimitsAndLands) {
    // Twelve runs (the CLI runs any number): entry angle -6.5 +- 0.25 deg, density x(1 +- 0.15),
    // L/D and ballistic coefficient x(1 +- 0.05), all unknown to the guidance. Measured over 30
    // runs: all reached, miss at most 4.9 km, peak at most 9.505 g, heat flux at most 3.43 MW/m^2.
    const auto runs = en::campaign({{earth::kRadius + 120e3, 0.0, 0.0}, {0.0, 11'000.0, 0.0}}, 0.0, -6.5, 2'500e3, 12, 2026);
    ASSERT_TRUE(runs.size() == 12);
    for (const auto& run : runs) {
        EXPECT_TRUE(run.result.reached);
        EXPECT_LT(run.result.miss, 10e3);         // ENT-V2 acceptance (placeholder)
        EXPECT_LT(run.result.peak_g, 10.0);       // the limit itself
        EXPECT_LT(run.result.peak_heat_flux, 4.0e6);
        EXPECT_NEAR(run.result.density_estimate, run.density_scale / run.beta_scale, 0.02);
    }
    // Deterministic for a seed: the same first run again.
    const auto again = en::campaign({{earth::kRadius + 120e3, 0.0, 0.0}, {0.0, 11'000.0, 0.0}}, 0.0, -6.5, 2'500e3, 1, 2026);
    EXPECT_NEAR(again[0].result.miss, runs[0].result.miss, 0.0);
    EXPECT_NEAR(again[0].fpa_deg, runs[0].fpa_deg, 0.0);
}
