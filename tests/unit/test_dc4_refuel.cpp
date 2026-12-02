// DC-4c (docs/specs/DC4_ORBITAL_REFUELLING.md, DC4-05, DC4-06): the propellant ledger. The independent ledger (SciPy
// integration of the same rates) is python/vtvl/refuel_ref.py, compared in python/tests/test_dc4c.py.
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "orbit/refuel.hpp"

namespace {

namespace rf = vtvl::orbit::refuel;

rf::Plan one_tanker(double target) {
    rf::Plan p;
    p.receiver = {53814.672629, 3324.682364, 101711.4};
    p.t_tli_s = 4.0 * 86400.0;
    p.target_kg = target;
    rf::Tanker t;
    t.vehicle = {63814.672629, 3324.682364, 102600.0};
    t.t_insert_s = 86400.0;
    t.t_contact_s = 2.5 * 86400.0;
    t.burns = {{86400.0, 8.9}, {90000.0, 12.6}, {200000.0, 16.1}};
    p.tankers.push_back(t);
    return p;
}

}  // namespace

TEST(DC4Refuel, BoilOffIsTheDailyFraction) {
    rf::Settings s;
    EXPECT_NEAR(rf::after_boiloff(1000.0, 86400.0, s), 999.0, 1e-9);
    EXPECT_NEAR(rf::after_boiloff(1000.0, 3.0 * 86400.0, s), 1000.0 * std::pow(0.999, 3.0), 1e-9);
    bool threw = false;
    try {
        rf::after_boiloff(1000.0, -1.0, s);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    EXPECT_TRUE(threw);
}

TEST(DC4Refuel, TransferClosedFormMatchesSmallSteps) {
    rf::Settings s;
    s.boiloff_per_day = 0.05;   // exaggerated so boil-off during the transfer is visible
    const double T = 3000.0, k = rf::boiloff_rate(s);
    double pd = 90000.0, pr = 40000.0;
    const int n = 300000;
    const double h = T / n;
    for (int i = 0; i < n; ++i) {   // midpoint steps of dp/dt = -k p -/+ rates
        const double dmid = pd + 0.5 * h * (-k * pd - s.rate_kg_s), rmid = pr + 0.5 * h * (-k * pr + 0.99 * s.rate_kg_s);
        pd += h * (-k * dmid - s.rate_kg_s);
        pr += h * (-k * rmid + 0.99 * s.rate_kg_s);
    }
    double cd, cr;
    rf::transfer_state(90000.0, 40000.0, T, s, cd, cr);
    EXPECT_NEAR(cd, pd, 1e-6);
    EXPECT_NEAR(cr, pr, 1e-6);
}

TEST(DC4Refuel, OneTankerFillsToTheTargetAndConservesMass) {
    rf::Settings s;
    const auto r = rf::fly(one_tanker(140000.0), s);
    ASSERT_TRUE(r.ok);
    EXPECT_NEAR(r.receiver_tli, 140000.0, 1e-6);
    EXPECT_NEAR(r.margin_kg, 0.0, 1e-6);
    EXPECT_TRUE(r.tankers_used == 1);
    EXPECT_NEAR(r.mass_balance_kg, 0.0, 1e-6);
    const auto& t = r.tankers.at(0);
    EXPECT_FALSE(t.at_reserve);
    EXPECT_NEAR(t.lost, 0.01 * t.drawn, 1e-9);
    EXPECT_NEAR(t.duration, t.drawn / s.rate_kg_s, 1e-9);
    EXPECT_TRUE(t.burn_propellant.size() == 3u);
    // the first burn at insertion: no boil-off before it
    EXPECT_NEAR(t.burn_propellant[0], (63814.672629 + 102600.0) * -std::expm1(-8.9 / (9.80665 * 375.0)), 1e-6);
}

TEST(DC4Refuel, ShortTargetAndLateTransferAreReported) {
    rf::Settings s;
    const auto big = rf::fly(one_tanker(260000.0), s);   // more than the tanker can give above its reserve
    EXPECT_FALSE(big.ok);
    EXPECT_TRUE(big.tankers.at(0).at_reserve);
    EXPECT_NEAR(big.tankers.at(0).propellant_end, 3324.682364, 1e-6);
    EXPECT_NEAR(big.mass_balance_kg, 0.0, 1e-6);
    auto late = one_tanker(140000.0);
    late.t_tli_s = late.tankers[0].t_contact_s + 60.0;  // a minute is not enough for about 40 t at 50 kg/s
    const auto r = rf::fly(late, s);
    EXPECT_FALSE(r.ok);
    EXPECT_TRUE(r.reason == "the transfer would end after the TLI time");
    auto bad = one_tanker(140000.0);
    bad.tankers[0].burns.push_back({-5.0, 1.0});
    bool threw = false;
    try {
        rf::fly(bad, s);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    EXPECT_TRUE(threw);
}
