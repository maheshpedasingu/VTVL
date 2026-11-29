// sequence.cpp - see sequence.hpp (DC-1 increment 3, DC1-10).
#include "tower/sequence.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace vtvl::tower {

namespace {
constexpr double kDeg = std::numbers::pi / 180.0;

// Capture events, shifted to sequence time.
void capture_events(SequenceRun& R, const CaptureRun& c, double t0) {
    double cmd = -1.0;
    for (double x : c.arm_command_s)
        if (x >= 0.0) cmd = cmd < 0.0 ? x : std::min(cmd, x);
    if (cmd >= 0.0) R.events.push_back({"arms_closing", t0 + cmd});
    if (c.first_contact_s >= 0.0) R.events.push_back({"contact", t0 + c.first_contact_s});
}

double base_height(const Interface& v, const S& s) {
    const Vec3 b = core::rotate(Quaternion{s[QW], s[QW + 1], s[QW + 2], s[QW + 3]}, Vec3{-v.x_cg_m, 0.0, 0.0});
    return s[RX + 2] + b.z;
}

// The vehicle is secured, lowered onto the mount and released; then the arms open and the carriage returns.
// Returns the time the tower is ready again (sequence time), or -1 if the ready checks never hold.
double safe_and_reset(SequenceRun& R, const Tower& tw, const VehicleCase& c, const CaptureRun& run, double t0, const SequenceValues& q,
                      double dt_s, S& arms_out) {
    const double t_secured = t0 + run.cutoff_s + c.lim.settle_s;
    R.events.push_back({"secured", t_secured});
    const double travel = std::max(0.0, base_height(c.v, run.state_end) - q.mount_height_m);
    const double t_safed = t0 + run.t_end + travel / q.lower_rate_m_s + q.release_s;
    R.events.push_back({"safed", t_safed});
    // reset: the arms alone (vehicle released and far away), commanded open, on the tower's own dynamics
    S s = run.state_end;
    s[RX] = 1.0e6;   // the vehicle is no longer in the tower: park its body far away (no contact possible)
    s[RX + 1] = 0.0;
    s[RX + 2] = 1.0e6;
    for (std::size_t i = VX; i < VX + 3; ++i) s[i] = 0.0;
    Inputs in;
    in.angle_cmd_rad = {c.arms.open_deg * kDeg, c.arms.open_deg * kDeg};
    const long n = static_cast<long>(std::llround(q.reset_timeout_s / dt_s));
    double t_open = -1.0;
    for (long k = 0; k <= n; ++k) {
        bool ok = true;
        for (std::size_t i = 0; i < 2; ++i) {
            const double th = s[i == 0 ? TH0 : TH1], z = s[i == 0 ? Z0 : Z1], zd = s[i == 0 ? ZD0 : ZD1];
            ok = ok && std::abs(th - in.angle_cmd_rad[i]) <= q.angle_tol_deg * kDeg && std::abs(z) <= q.stroke_tol_m &&
                 std::abs(zd) <= q.stroke_rate_tol_m_s;
        }
        if (ok) {
            t_open = static_cast<double>(k) * dt_s;
            break;
        }
        s = rk4(tw, c.v, in, s, dt_s);
    }
    for (std::size_t i = 0; i < 2; ++i) {
        R.reset_angle_err_deg[i] = std::abs(s[i == 0 ? TH0 : TH1] - in.angle_cmd_rad[i]) / kDeg;
        R.reset_stroke_m[i] = std::abs(s[i == 0 ? Z0 : Z1]);
    }
    arms_out = s;
    if (t_open < 0.0) return -1.0;
    const double t_ready = t_safed + t_open + travel / q.raise_rate_m_s;
    R.events.push_back({"reset", t_safed});
    R.events.push_back({"ready", t_ready});
    return t_ready;
}
}  // namespace

SequenceRun run_sequence(const Tower& tw, const VehicleCase& first, const VehicleCase& second, const SequenceValues& q, double dt_s) {
    tw.validate();
    if (!(q.lower_rate_m_s > 0.0) || !(q.raise_rate_m_s > 0.0) || q.release_s < 0.0 || !(q.reset_timeout_s > 0.0) ||
        q.angle_tol_deg <= 0.0 || q.stroke_tol_m <= 0.0 || q.stroke_rate_tol_m_s <= 0.0 || q.arrival_s < 0.0)
        throw std::invalid_argument("sequence values out of range");
    SequenceRun R;
    R.events.push_back({"ready", 0.0});
    // first vehicle, from the tower at rest with its arms open
    S g1 = first.gate;
    g1[TH0] = g1[TH1] = first.arms.open_deg * kDeg;
    g1[Z0] = g1[ZD0] = g1[Z1] = g1[ZD1] = 0.0;
    R.first = fly_capture(tw, first.v, first.ap, first.se, first.arms, first.lim, g1, first.duration_s, dt_s);
    R.first_outcome = R.first.outcome;
    capture_events(R, R.first, 0.0);
    if (R.first.outcome != "captured") {
        R.events.push_back({"not_ready", R.first.t_end});
        R.second_outcome = "refused";
        R.summary = "first vehicle " + R.first.outcome + "; tower not ready; second vehicle refused";
        return R;
    }
    S arms{};
    R.ready_again_s = safe_and_reset(R, tw, first, R.first, 0.0, q, dt_s, arms);
    if (R.ready_again_s < 0.0 || R.ready_again_s > q.arrival_s) {
        R.second_outcome = "refused";
        R.summary = R.ready_again_s < 0.0 ? "reset checks never held; second vehicle refused"
                                          : "second vehicle arrived before the tower was ready; refused";
        return R;
    }
    // second vehicle, from the tower's state after the reset
    S g2 = second.gate;
    for (std::size_t i : {TH0, Z0, ZD0, TH1, Z1, ZD1}) g2[i] = arms[i];
    g2[EDAMP] = g2[EFRIC] = g2[EARM] = 0.0;
    R.second = fly_capture(tw, second.v, second.ap, second.se, second.arms, second.lim, g2, second.duration_s, dt_s);
    R.second_flown = true;
    R.second_outcome = R.second.outcome;
    capture_events(R, R.second, q.arrival_s);
    if (R.second.outcome == "captured") {
        R.events.push_back({"secured", q.arrival_s + R.second.cutoff_s + second.lim.settle_s});
        R.summary = "both_captured";
    } else {
        R.summary = "second vehicle " + R.second.outcome;
    }
    return R;
}

}  // namespace vtvl::tower
