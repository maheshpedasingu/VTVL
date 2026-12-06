// capture.cpp - see capture.hpp (DC-1 increment 2).
#include "tower/capture.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include "core/random.hpp"

namespace vtvl::tower {

namespace {
constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kG0Capture = 9.80665;   // standard gravity, for the mass flow
Quaternion q_of(const S& s) { return {s[QW], s[QW + 1], s[QW + 2], s[QW + 3]}; }
Vec3 at(const S& s, std::size_t i) { return {s[i], s[i + 1], s[i + 2]}; }

// Tilt v toward the vertical so that its angle from +z is at most max_angle.
Vec3 limit_tilt(const Vec3& f, double max_angle) {
    const double n = norm(f);
    if (n <= 0.0) return {0.0, 0.0, 1.0};
    const Vec3 u = f / n;
    const double tilt = std::acos(std::clamp(u.z, -1.0, 1.0));
    if (tilt <= max_angle) return u;
    const double h = std::hypot(u.x, u.y);
    if (h < 1e-12) return {0.0, 0.0, 1.0};
    return {std::sin(max_angle) * u.x / h, std::sin(max_angle) * u.y / h, std::cos(max_angle)};
}
}  // namespace

Vec3 reference_point(const Interface& v, const S& s) {
    const Vec3 mid = 0.5 * (hardpoint_point(v, 0, 0.0) + hardpoint_point(v, 1, 0.0));
    return at(s, RX) + core::rotate(q_of(s), mid);
}

double seat_height(const Tower& tw, const Interface& v) {
    return tw.carriage_height_m + tw.arms[0].radius + v.hardpoints[0].radius_m;
}

CaptureRun fly_capture(const Tower& tw, const Interface& v, const Approach& ap, const Sensing& se, const ArmLogic& arms,
                       const CaptureLimits& lim, const S& s0, double duration_s, double dt_s) {
    tw.validate();
    v.validate();
    CaptureRun R;
    S s = s0;
    core::Rng rng(se.seed, 7);
    if (!(ap.isp_s >= 0.0 && ap.propellant_kg >= 0.0)) throw std::invalid_argument("capture: invalid isp or propellant");
    if (!(ap.hang_filter_tau_s >= 0.0)) throw std::invalid_argument("capture: hang_filter_tau must be >= 0");
    const bool flow = ap.isp_s > 0.0;
    Interface vv = v;                                    // the vehicle as it is now (its mass falls with flow on)
    double W = v.mass_kg * tw.gravity;
    R.hover_margin = W / (ap.throttle_min * ap.max_thrust_n);
    const double z_seat = seat_height(tw, v);
    const std::array<double, 2> gap{gap_angle(tw, 0, v, arms.clearance_m), gap_angle(tw, 1, v, arms.clearance_m)};
    R.min_arm_z_m = {s0[Z0], s0[Z1]};
    Inputs in;
    in.angle_cmd_rad = {arms.open_deg * kDeg, arms.open_deg * kDeg};
    const long n = static_cast<long>(std::llround(duration_s / dt_s));
    const long g_every = std::max(1L, static_cast<long>(std::llround(1.0 / (ap.guidance_hz * dt_s))));
    const long m_every = std::max(1L, static_cast<long>(std::llround(1.0 / (se.rate_hz * dt_s))));
    const long tr_every = std::max(1L, static_cast<long>(std::llround(0.05 / dt_s)));
    Vec3 mp{}, mv{}, mw{}, raw{};
    Vec3 hw{};                         // DC1-D3-A2: the damper's filtered rate
    bool have_hw = false;
    bool have_meas = false;
    double sqf = 0.0;
    Quaternion mq = q_of(s);
    double thrust = std::clamp(W, ap.throttle_min * ap.max_thrust_n, ap.throttle_max * ap.max_thrust_n);
    Vec3 dir{0.0, 0.0, 1.0};
    bool aborted = false, cut = false, cleared = false, descending = false, touchdown = false;
    std::array<double, 2> trigger{-1.0, -1.0};
    double supported_for = 0.0, sq = 0.0;
    long nm = 0;
    double rest_v = -1.0, rest_w = -1.0, sw_early = -1.0, sw_late = -1.0;
    bool tr_on0 = true, tr_on1 = true, tr_strike = false;   // latched between trace rows
    for (long k = 0; k <= n; ++k) {
        const double t = static_cast<double>(k) * dt_s;
        const Vec3 rp = reference_point(v, s);
        const Vec3 vp = at(s, VX) + core::rotate(q_of(s), cross(at(s, WX), core::inverse_rotate(q_of(s), rp - at(s, RX))));
        // --- sensing (sample and hold) ---
        if (k % m_every == 0) {
            raw = rp + se.pos_bias_m + Vec3{rng.normal(se.pos_sigma_m), rng.normal(se.pos_sigma_m), rng.normal(se.pos_sigma_m)};
            const double dtm = static_cast<double>(m_every) * dt_s;
            if (!have_meas) {
                mp = raw;
                have_meas = true;
            } else {
                const Vec3 pred = mp + dtm * mv;     // mv: the previous velocity sample
                mp = pred + std::min(1.0, dtm / se.filter_tau_s) * (raw - pred);
            }
            mv = vp + Vec3{rng.normal(se.vel_sigma_m_s), rng.normal(se.vel_sigma_m_s), rng.normal(se.vel_sigma_m_s)};
            const Vec3 e{rng.normal(se.att_sigma_deg * kDeg), rng.normal(se.att_sigma_deg * kDeg), rng.normal(se.att_sigma_deg * kDeg)};
            const double a = norm(e);
            mq = a > 0.0 ? core::normalized(q_of(s) * core::from_axis_angle(e / a, a)) : q_of(s);
            if (se.att_bias_y_deg != 0.0)
                mq = core::normalized(mq * core::from_axis_angle(Vec3{0.0, 1.0, 0.0}, se.att_bias_y_deg * kDeg));
            mw = at(s, WX) + Vec3{rng.normal(se.rate_sigma_deg_s * kDeg), rng.normal(se.rate_sigma_deg_s * kDeg),
                                  rng.normal(se.rate_sigma_deg_s * kDeg)};
            if (!have_hw || !(ap.hang_filter_tau_s > 0.0)) {
                hw = mw;
                have_hw = true;
            } else {
                hw = hw + std::min(1.0, dtm / ap.hang_filter_tau_s) * (mw - hw);
            }
            sq += dot(raw - rp, raw - rp);
            sqf += dot(mp - rp, mp - rp);
            ++nm;
        }
        // --- the tower: loads (load cells), contact, arm timing ---
        const std::array<double, 2> rates{swing_rate(tw, in, s, 0), swing_rate(tw, in, s, 1)};
        const Loads L = loads(tw, vv, s, rates);
        bool hp_contact = false;
        for (const auto& arm : L.hp)
            for (const auto& c : arm) hp_contact |= c.active;
        if (hp_contact && R.first_contact_s < 0.0) {
            R.first_contact_s = t;
            R.lateral_error_at_contact_m = std::hypot(rp.x - tw.catch_x_m, rp.y);
            R.vertical_speed_at_contact_m_s = vp.z;
            R.lateral_speed_at_contact_m_s = std::hypot(vp.x, vp.y);
            const Vec3 ax = core::rotate(q_of(s), Vec3{1.0, 0.0, 0.0});
            R.tilt_at_contact_deg = std::acos(std::clamp(ax.z, -1.0, 1.0)) / kDeg;
            R.tilt_rate_at_contact_deg_s = std::hypot(s[WX + 1], s[WX + 2]) / kDeg;
        }
        if (L.strike && R.first_strike_s < 0.0) R.first_strike_s = t;
        bool on[2] = {false, false};
        for (std::size_t i = 0; i < 2; ++i)
            for (const auto& c : L.hp[i]) on[i] = on[i] || c.active;
        for (std::size_t i = 0; i < 2; ++i)
            R.cap.max_stroke_m = std::max(R.cap.max_stroke_m, -s[i == 0 ? Z0 : Z1]);
        tr_on0 = tr_on0 && on[0];
        tr_on1 = tr_on1 && on[1];
        tr_strike = tr_strike || L.strike;
        if (cut) {   // CAP-7 / CAP-8 measurements, from cut-off
            const double tc = t - R.cutoff_s;
            const double w_t = std::hypot(s[WX + 1], s[WX + 2]) / kDeg;
            if (!(on[0] && on[1]) && R.cap.support_lost_s < 0.0 && tc <= lim.hold_s) R.cap.support_lost_s = t;
            if (tc >= lim.settle_s && tc <= lim.settle_s + lim.rest_window_s) {
                rest_v = std::max(rest_v, norm(at(s, VX)));
                rest_w = std::max(rest_w, w_t);
            }
            if (tc <= lim.swing_window_s) sw_early = std::max(sw_early, w_t);
            if (tc >= lim.hold_s - lim.swing_window_s && tc <= lim.hold_s) sw_late = std::max(sw_late, w_t);
        }
        if ((R.arm_command_s[0] >= 0.0 || R.arm_command_s[1] >= 0.0) && R.first_contact_s < 0.0)
            R.max_abs_ey_closing_m = std::max(R.max_abs_ey_closing_m, std::abs(rp.y));
        for (std::size_t i = 0; i < 2; ++i) {
            R.max_arm_load_n[i] = std::max(R.max_arm_load_n[i], L.arm_load_n[i]);
            R.min_arm_z_m[i] = std::min(R.min_arm_z_m[i], s[i == 0 ? Z0 : Z1]);
            const Arm& a = tw.arms[i];
            if (arms.enabled[i] && descending && trigger[i] < 0.0) {
                const double t_close = std::abs(gap[i] - arms.open_deg * kDeg) / (a.rate_deg_s * kDeg) + 3.0 * a.tau_s;
                const double t_pass = (mp.z - z_seat) / std::max(-mv.z, 0.05);
                if (t_pass <= t_close + arms.lead_s) trigger[i] = t;
            }
            if (trigger[i] >= 0.0 && R.arm_command_s[i] < 0.0 && t >= trigger[i] + arms.delay_s[i]) {
                R.arm_command_s[i] = t;
                in.angle_cmd_rad[i] = gap[i];
            }
            const double th = s[i == 0 ? TH0 : TH1];
            if (R.arm_command_s[i] >= 0.0 && R.arms_closed_s[i] < 0.0 && std::abs(th - gap[i]) < 0.1 * kDeg) R.arms_closed_s[i] = t;
        }
        const double share = 0.5 * ap.support_fraction * std::max(W - (cut ? 0.0 : thrust), 0.0);
        const bool both_loaded = L.arm_load_n[0] > share && L.arm_load_n[1] > share && L.arm_load_n[0] > 0.0 && L.arm_load_n[1] > 0.0;
        if (L.arm_load_n[0] > 0.0 && L.arm_load_n[1] > 0.0 && !touchdown && !aborted) touchdown = true;
        supported_for = both_loaded ? supported_for + dt_s : 0.0;
        // --- the vehicle's guidance and attitude control (on the measurements) ---
        if (k % g_every == 0 && !cut) {
            const double h = mp.z - z_seat;
            const Vec3 e{mp.x - tw.catch_x_m, mp.y, 0.0};
            const Vec3 axm = core::rotate(mq, Vec3{1.0, 0.0, 0.0});
            const double tilt = std::acos(std::clamp(axm.z, -1.0, 1.0));
            if (!aborted && R.first_contact_s < 0.0 && h < ap.abort_height_m && (std::abs(e.y) > ap.abort_lateral_m || std::abs(e.x) > ap.abort_lateral_x_m || tilt > ap.abort_tilt_deg * kDeg)) {
                aborted = true;
                R.abort_s = t;
            }
            Vec3 F;
            if (aborted) {
                F = {0.0, 0.0, ap.throttle_max * ap.max_thrust_n};
            } else {
                const double kp = ap.lat_wn * ap.lat_wn, kd = 2.0 * ap.lat_zeta * ap.lat_wn;
                Vec3 vh_ref = -(kp / kd) * e;                       // = PD when nothing saturates
                const double vr = std::hypot(vh_ref.x, vh_ref.y);
                if (vr > ap.v_lat_max_m_s) vh_ref = (ap.v_lat_max_m_s / vr) * vh_ref;
                Vec3 ah = kd * (vh_ref - Vec3{mv.x, mv.y, 0.0});
                const double am = std::hypot(ah.x, ah.y);
                if (am > ap.a_lat_max) ah = (ap.a_lat_max / am) * ah;
                const double vh = std::hypot(mv.x, mv.y);
                if (std::hypot(e.x, e.y) < ap.clear_corridor_m) cleared = true;
                if (cleared && std::abs(h - ap.h_align_m) < 0.2 && std::abs(e.y) < ap.corridor_m && std::abs(e.x) < ap.corridor_x_m &&
                    vh < ap.corridor_v_m_s)
                    descending = true;
                double v_ref;
                if (descending) {
                    v_ref = -ap.v_descent_m_s;
                } else {
                    const double floor_h = cleared ? ap.h_align_m : ap.h_clear_m;   // held above the arms until aligned
                    const double d = h - floor_h;
                    v_ref = d > 0.0 ? -std::min({ap.v_max_m_s, std::sqrt(2.0 * ap.a_brake_m_s2 * d), d / ap.h_tau_s}) : -d / ap.h_tau_s;
                }
                const double az = ap.k_v * (v_ref - mv.z);
                F = vv.mass_kg * (ah + Vec3{0.0, 0.0, az + tw.gravity});
            }
            dir = limit_tilt(F, ap.tilt_max_deg * kDeg);
            const double want = touchdown ? ap.throttle_min * ap.max_thrust_n
                                          : std::clamp(dot(F, dir), ap.throttle_min * ap.max_thrust_n, ap.throttle_max * ap.max_thrust_n);
            thrust += (want - thrust) * (1.0 - std::exp(-1.0 / ap.guidance_hz / ap.thrust_tau_s));
            // attitude: PD toward dir in the body frame (measured attitude and rates)
            const Vec3 db = core::inverse_rotate(mq, dir);
            const Vec3 ax = cross(Vec3{1.0, 0.0, 0.0}, db);
            const double sn = norm(ax);
            const double ang = std::atan2(sn, db.x);
            const Vec3 err = sn > 1e-12 ? (ang / sn) * ax : Vec3{0.0, 0.0, 0.0};
            const double wn = ap.att_wn, z = ap.att_zeta;
            Vec3 tq{-vv.i_axial * 2.0 * z * wn * mw.x, vv.i_trans * (wn * wn * err.y - 2.0 * z * wn * mw.y),
                    vv.i_trans * (wn * wn * err.z - 2.0 * z * wn * mw.z)};
            for (double* c : {&tq.x, &tq.y, &tq.z}) *c = std::clamp(*c, -ap.torque_max_nm, ap.torque_max_nm);
            in.torque_B = tq;
        }
        if (!cut && supported_for >= ap.support_s) {
            cut = true;
            R.cutoff_s = t;
            thrust = 0.0;
            in.torque_B = {0.0, 0.0, 0.0};
        }
        if (cut && ap.hang_damping_nm_s > 0.0) {   // DC1-D3: the thrusters damp the hanging swing
            Vec3 tq{0.0, -ap.hang_damping_nm_s * hw.y, -ap.hang_damping_nm_s * hw.z};   // hw = mw when the filter is off
            for (double* c : {&tq.y, &tq.z}) *c = std::clamp(*c, -ap.hang_torque_max_nm, ap.hang_torque_max_nm);
            in.torque_B = tq;
        }
        if (flow && !cut && R.flameout_s < 0.0 && R.propellant_used_kg >= ap.propellant_kg) {
            R.flameout_s = t;   // the propellant is gone: the engines stop, the attitude control with them
        }
        if (R.flameout_s >= 0.0 && !cut) {
            thrust = 0.0;
            in.torque_B = {0.0, 0.0, 0.0};
        }
        in.thrust_T = core::rotate(q_of(s), Vec3{cut ? 0.0 : thrust, 0.0, 0.0});
        if (k % tr_every == 0) {
            std::array<double, 27> row{};
            row[0] = t;
            for (std::size_t i = 0; i < 22; ++i) row[i + 1] = s[i];
            row[23] = cut ? 0.0 : thrust;
            row[24] = tr_on0 ? 1.0 : 0.0;     // a hardpoint on arm 0 at every step since the previous row
            row[25] = tr_on1 ? 1.0 : 0.0;
            row[26] = tr_strike ? 1.0 : 0.0;  // any structural contact since the previous row
            tr_on0 = tr_on1 = true;
            tr_strike = false;
            R.trace.push_back(row);
        }
        if (k == n || (aborted && !cut && R.first_contact_s < 0.0 && t - R.abort_s > 5.0)) {
            R.t_end = t;
            break;
        }
        s = rk4(tw, vv, in, s, dt_s);
        if (flow && !cut && thrust > 0.0) {   // mass flow over the step, at the thrust held over it
            const double dm = std::min(thrust * dt_s / (kG0Capture * ap.isp_s), ap.propellant_kg - R.propellant_used_kg);
            R.propellant_used_kg += dm;
            const double f = (v.mass_kg - R.propellant_used_kg) / v.mass_kg;
            vv.mass_kg = v.mass_kg * f;
            vv.i_axial = v.i_axial * f;
            vv.i_trans = v.i_trans * f;
            W = vv.mass_kg * tw.gravity;
        }
    }
    R.mass_end_kg = vv.mass_kg;
    R.state_end = s;
    R.meas_pos_err_rms_m = nm ? std::sqrt(sq / static_cast<double>(nm) / 3.0) : 0.0;
    R.filt_pos_err_rms_m = nm ? std::sqrt(sqf / static_cast<double>(nm) / 3.0) : 0.0;
    // --- capture criteria (DC1-09) ---
    CapResult& C = R.cap;
    C.rest_max_speed_m_s = rest_v;
    C.rest_max_rate_deg_s = rest_w;
    C.swing_early_deg_s = sw_early;
    C.swing_late_deg_s = sw_late;
    C.swing_ratio = (sw_early > 0.0 && sw_late >= 0.0) ? sw_late / sw_early : -1.0;
    const bool contact = R.first_contact_s >= 0.0;
    const double tcut = R.cutoff_s;
    auto fail = [&](std::size_t i, const std::string& why) {
        C.pass[i] = false;
        C.reasons.push_back("CAP-" + std::to_string(i + 1) + ": " + why);
    };
    C.pass.fill(true);
    if (!contact) {
        for (std::size_t i = 0; i < 8; ++i) C.pass[i] = false;
        C.reasons.push_back(aborted ? "aborted before contact" : "no contact");
    } else {
        if (R.lateral_error_at_contact_m > lim.cap1_lateral_m) fail(0, "lateral error at contact above the limit");
        if (std::abs(R.vertical_speed_at_contact_m_s) > lim.cap2_vz_m_s) fail(1, "vertical speed at contact above the limit");
        if (R.lateral_speed_at_contact_m_s > lim.cap3_vh_m_s) fail(2, "lateral speed at contact above the limit");
        if (R.tilt_at_contact_deg > lim.cap4_tilt_deg || R.tilt_rate_at_contact_deg_s > lim.cap4_rate_deg_s)
            fail(3, "tilt or tilt rate at contact above the limit");
        for (std::size_t i = 0; i < 2; ++i)
            if (R.max_arm_load_n[i] > tw.arms[i].rated_load_n) fail(4, "arm " + std::to_string(i) + " above its rated load");
        if (C.max_stroke_m >= std::min(tw.arms[0].stroke_m, tw.arms[1].stroke_m)) fail(4, "shock absorber at its end stop");
        if (tcut < 0.0) fail(6, "engine never cut off (both arms never carried their share)");
        else if (R.t_end < tcut + lim.settle_s + lim.rest_window_s) fail(6, "run too short to judge settling");
        else {
            if (rest_v > lim.rest_speed_m_s || rest_w > lim.rest_rate_deg_s) fail(6, "not at rest within the settling time");
            if (C.support_lost_s >= 0.0 && C.support_lost_s <= tcut + lim.settle_s) fail(6, "a hardpoint left its arm (slip)");
        }
        if (tcut < 0.0) fail(7, "no cut-off");
        else if (R.t_end < tcut + lim.hold_s) fail(7, "run too short for the hold time");
        else {
            if (C.support_lost_s >= 0.0) fail(7, "a hardpoint left its arm during the hold");
            const bool halved = C.swing_ratio >= 0.0 && C.swing_ratio <= lim.swing_decay_max;
            const bool negligible = C.swing_late_deg_s >= 0.0 && C.swing_late_deg_s <= lim.swing_floor_deg_s;   // CAP-8-A1
            if (!halved && !negligible) fail(7, "the swing does not decay");
        }
    }
    if (R.first_strike_s >= 0.0) fail(5, "structural contact (body against an arm or the column)");
    const bool all = std::all_of(C.pass.begin(), C.pass.end(), [](bool b) { return b; });
    if (R.flameout_s >= 0.0) C.reasons.push_back("propellant ran out before cut-off (flame-out)");
    // A flame-out is a failure, not a deliberate abort, even if the abort logic fired as the vehicle fell.
    R.outcome = R.first_strike_s >= 0.0  ? "tower_strike"
              : R.flameout_s >= 0.0     ? "capture_failed"
              : (aborted && !contact)   ? "aborted"
              : all                     ? "captured"
                                        : "capture_failed";
    return R;
}

}  // namespace vtvl::tower
