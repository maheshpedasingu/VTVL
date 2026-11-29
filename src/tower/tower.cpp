// tower.cpp - see tower.hpp (DC-1 increment 1).
#include "tower/tower.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace vtvl::tower {

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;

Quaternion q_of(const S& s) { return {s[QW], s[QW + 1], s[QW + 2], s[QW + 3]}; }
Vec3 v3(const S& s, std::size_t i) { return {s[i], s[i + 1], s[i + 2]}; }
double sgn(int i) { return i == 0 ? 1.0 : -1.0; }

// Normal law and friction for one pair; vrel = v_vehicle - v_other at the contact point; n toward the vehicle.
Contact pair(const ContactLaw& c, double depth, const Vec3& n, const Vec3& point, const Vec3& vrel, double& damp_power,
             double& fric_power) {
    Contact o;
    if (depth <= 0.0) return o;
    const double vn = dot(vrel, n);
    const double damp = c.damping_n_s_m * std::min(1.0, depth / c.ramp_m);
    const double N = std::max(0.0, c.stiffness_n_m * depth + damp * (-vn));
    const Vec3 u = vrel - vn * n;
    const double s = c.friction * N / std::sqrt(dot(u, u) + c.friction_velocity_m_s * c.friction_velocity_m_s);
    o.active = true;
    o.depth = depth;
    o.normal_n = N;
    o.force_T = N * n - s * u;
    o.point_T = point;
    // Losses (positive): the damping part of N and the friction, against the relative motion.
    if (N > 0.0) damp_power += damp * vn * vn;
    fric_power += s * dot(u, u);
    return o;
}

struct Pose {
    Vec3 r, v, w_T;
    Quaternion q;
};
Vec3 body_point_velocity(const Pose& p, const Vec3& point_T) { return p.v + cross(p.w_T, point_T - p.r); }

}  // namespace

void Tower::validate() const {
    if (!(carriage_height_m > 0.0 && gravity > 0.0 && contact.stiffness_n_m > 0.0 && contact.damping_n_s_m >= 0.0 &&
          contact.ramp_m > 0.0 && contact.friction >= 0.0 && contact.friction_velocity_m_s > 0.0 && column[0] < column[1] &&
          column[2] < column[3] && column[4] < column[5])) {
        throw std::invalid_argument("tower: invalid tower or contact values");
    }
    for (const Arm& a : arms) {
        if (!(a.length > 0.0 && a.radius > 0.0 && a.angle_min_deg < a.angle_max_deg && a.rate_deg_s > 0.0 && a.tau_s > 0.0 &&
              a.mass_kg > 0.0 && a.spring_n_m > 0.0 && a.damper_n_s_m >= 0.0 && a.stroke_m > 0.0 && a.bump_factor >= 1.0 &&
              a.rated_load_n > 0.0)) {
            throw std::invalid_argument("tower: invalid arm values");
        }
    }
}

void Interface::validate() const {
    if (!(mass_kg > 0.0 && length_m > diameter_m && diameter_m > 0.0 && x_cg_m > 0.0 && x_cg_m < length_m && i_axial > 0.0 &&
          i_trans > 0.0)) {
        throw std::invalid_argument("tower: invalid capture interface for " + name);
    }
    for (const Hardpoint& h : hardpoints) {
        if (!(h.station_m > 0.0 && h.station_m < length_m && h.protrusion_m > 0.0 && h.radius_m > 0.0)) {
            throw std::invalid_argument("tower: invalid hardpoint for " + name);
        }
    }
}

void closest_points(const Segment& p, const Segment& q, double& s, double& t) {
    const Vec3 d1 = p.b - p.a, d2 = q.b - q.a, r = p.a - q.a;
    const double a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r);
    if (a <= 1e-24 && e <= 1e-24) {
        s = t = 0.0;
        return;
    }
    if (a <= 1e-24) {
        s = 0.0;
        t = std::clamp(f / e, 0.0, 1.0);
        return;
    }
    const double c = dot(d1, r);
    if (e <= 1e-24) {
        t = 0.0;
        s = std::clamp(-c / a, 0.0, 1.0);
        return;
    }
    const double b = dot(d1, d2), den = a * e - b * b;
    s = den > 1e-24 ? std::clamp((b * f - c * e) / den, 0.0, 1.0) : 0.0;
    t = (b * s + f) / e;
    if (t < 0.0) {
        t = 0.0;
        s = std::clamp(-c / a, 0.0, 1.0);
    } else if (t > 1.0) {
        t = 1.0;
        s = std::clamp((b - c) / a, 0.0, 1.0);
    }
}

Segment arm_segment(const Tower& tw, int i, double theta, double z) {
    const Arm& a = tw.arms[static_cast<std::size_t>(i)];
    const Vec3 p{a.pivot_x, sgn(i) * a.pivot_y, tw.carriage_height_m + z};
    const Vec3 d{std::cos(theta), -sgn(i) * std::sin(theta), 0.0};
    return {p, p + a.length * d};
}

Vec3 hardpoint_point(const Interface& v, int j, double f) {
    const Hardpoint& h = v.hardpoints[static_cast<std::size_t>(j)];
    const double R = 0.5 * v.diameter_m;
    const Vec3 er{0.0, std::cos(h.azimuth_deg * kDeg), std::sin(h.azimuth_deg * kDeg)};
    return Vec3{h.station_m - v.x_cg_m, 0.0, 0.0} + (R + f * h.protrusion_m) * er;
}

double gap_angle(const Tower& tw, int i, const Interface& v, double clearance_m) {
    const Arm& a = tw.arms[static_cast<std::size_t>(i)];
    const double y_c = 0.5 * v.diameter_m + clearance_m + a.radius;
    return std::atan2(a.pivot_y - y_c, tw.catch_x_m - a.pivot_x);
}

Loads loads(const Tower& tw, const Interface& v, const S& s, const std::array<double, 2>& swing_rate) {
    Loads L;
    const Quaternion q = q_of(s);
    const Pose p{v3(s, RX), v3(s, VX), core::rotate(q, v3(s, WX)), q};
    const ContactLaw& law = tw.contact;
    auto add = [&](const Contact& c, int arm) {
        if (!c.active) return;
        L.force_T = L.force_T + c.force_T;
        L.moment_B = L.moment_B + core::inverse_rotate(q, cross(c.point_T - p.r, c.force_T));
        if (arm >= 0) {
            L.arm_load_n[static_cast<std::size_t>(arm)] += norm(c.force_T);
            L.arm_force_z[static_cast<std::size_t>(arm)] -= c.force_T.z;
        }
    };
    const double R = 0.5 * v.diameter_m;
    const Segment body{p.r + core::rotate(q, Vec3{-v.x_cg_m, 0.0, 0.0}), p.r + core::rotate(q, Vec3{v.length_m - v.x_cg_m, 0.0, 0.0})};
    for (int i = 0; i < 2; ++i) {
        const auto iu = static_cast<std::size_t>(i);
        const Arm& a = tw.arms[iu];
        const double th = s[i == 0 ? TH0 : TH1];
        const double z = s[i == 0 ? Z0 : Z1];
        const double zd = s[i == 0 ? ZD0 : ZD1];
        const Segment as = arm_segment(tw, i, th, z);
        // The arm point moves with the shock absorber and swings about the vertical through the pivot at
        // Omega = -s_i th' (th' = swing rate; d_i turns toward y = 0 as th grows).
        const double om = -sgn(i) * swing_rate[iu];
        auto arm_velocity = [&](const Vec3& pt) {
            const Vec3 rp = pt - as.a;
            return Vec3{-om * rp.y, om * rp.x, zd};
        };
        for (int j = 0; j < 2; ++j) {
            const Segment hs{p.r + core::rotate(q, hardpoint_point(v, j, 0.0)), p.r + core::rotate(q, hardpoint_point(v, j, 1.0))};
            double sa = 0.0, sh = 0.0;
            closest_points(as, hs, sa, sh);
            const Vec3 ca = as.a + sa * (as.b - as.a), ch = hs.a + sh * (hs.b - hs.a);
            const Vec3 d = ch - ca;
            const double dist = norm(d);
            const double depth = a.radius + v.hardpoints[static_cast<std::size_t>(j)].radius_m - dist;
            if (depth > 0.0 && dist > 1e-12) {
                const Vec3 n = d / dist;
                const Vec3 pt = ca + a.radius * n;
                const Vec3 vrel = body_point_velocity(p, pt) - arm_velocity(pt);
                L.hp[iu][static_cast<std::size_t>(j)] = pair(law, depth, n, pt, vrel, L.damp_power, L.fric_power);
                add(L.hp[iu][static_cast<std::size_t>(j)], i);
            }
        }
        double sa = 0.0, sb = 0.0;
        closest_points(as, body, sa, sb);
        const Vec3 ca = as.a + sa * (as.b - as.a), cb = body.a + sb * (body.b - body.a);
        const Vec3 d = cb - ca;
        const double dist = norm(d);
        const double depth = a.radius + R - dist;
        if (depth > 0.0 && dist > 1e-12) {
            const Vec3 n = d / dist;
            const Vec3 pt = ca + a.radius * n;
            const Vec3 vrel = body_point_velocity(p, pt) - arm_velocity(pt);
            L.body_arm[iu] = pair(law, depth, n, pt, vrel, L.damp_power, L.fric_power);
            add(L.body_arm[iu], i);
            L.strike = true;
        }
    }
    // The tower column (a box): the deepest of 21 points along the body axis.
    double best = 0.0;
    Vec3 bn{}, bpt{};
    for (int k = 0; k <= 20; ++k) {
        const Vec3 x = body.a + (k / 20.0) * (body.b - body.a);
        const auto& c = tw.column;
        const Vec3 cl{std::clamp(x.x, c[0], c[1]), std::clamp(x.y, c[2], c[3]), std::clamp(x.z, c[4], c[5])};
        const Vec3 d = x - cl;
        const double dist = norm(d);
        double depth;
        Vec3 n;
        if (dist > 1e-12) {
            depth = R - dist;
            n = d / dist;
        } else {   // the axis is inside the box: push out through the nearest face
            const double f[6] = {x.x - c[0], c[1] - x.x, x.y - c[2], c[3] - x.y, x.z - c[4], c[5] - x.z};
            const int m = static_cast<int>(std::min_element(f, f + 6) - f);
            const Vec3 normals[6] = {{-1, 0, 0}, {1, 0, 0}, {0, -1, 0}, {0, 1, 0}, {0, 0, -1}, {0, 0, 1}};
            depth = R + f[m];
            n = normals[m];
        }
        if (depth > best) {
            best = depth;
            bn = n;
            bpt = x - R * n;
        }
    }
    if (best > 0.0) {
        L.body_column = pair(law, best, bn, bpt, body_point_velocity(p, bpt), L.damp_power, L.fric_power);
        add(L.body_column, -1);
        L.strike = true;
    }
    return L;
}

double swing_rate(const Tower& tw, const Inputs& in, const S& s, int i) {
    const Arm& a = tw.arms[static_cast<std::size_t>(i)];
    const double th = s[i == 0 ? TH0 : TH1];
    double rate = std::clamp((in.angle_cmd_rad[static_cast<std::size_t>(i)] - th) / a.tau_s, -a.rate_deg_s * kDeg, a.rate_deg_s * kDeg);
    if ((th <= a.angle_min_deg * kDeg && rate < 0.0) || (th >= a.angle_max_deg * kDeg && rate > 0.0)) rate = 0.0;
    return rate;
}

S deriv(const Tower& tw, const Interface& v, const Inputs& in, const S& s) {
    const Quaternion q = q_of(s);
    const Vec3 w = v3(s, WX);
    const std::array<double, 2> rates{swing_rate(tw, in, s, 0), swing_rate(tw, in, s, 1)};
    Loads L = loads(tw, v, s, rates);
    S d{};
    const Vec3 acc = (1.0 / v.mass_kg) * (L.force_T + in.thrust_T) + Vec3{0.0, 0.0, -tw.gravity};
    d[RX] = s[VX];
    d[RX + 1] = s[VX + 1];
    d[RX + 2] = s[VX + 2];
    d[VX] = acc.x;
    d[VX + 1] = acc.y;
    d[VX + 2] = acc.z;
    const Quaternion qd = core::quaternion_derivative(q, w);
    d[QW] = qd.w;
    d[QW + 1] = qd.x;
    d[QW + 2] = qd.y;
    d[QW + 3] = qd.z;
    const Vec3 M = L.moment_B + in.torque_B;
    const Vec3 h{v.i_axial * w.x, v.i_trans * w.y, v.i_trans * w.z};
    const Vec3 rhs = M - cross(w, h);
    d[WX] = rhs.x / v.i_axial;
    d[WX + 1] = rhs.y / v.i_trans;
    d[WX + 2] = rhs.z / v.i_trans;
    double arm_loss = 0.0;
    for (int i = 0; i < 2; ++i) {
        const Arm& a = tw.arms[static_cast<std::size_t>(i)];
        const std::size_t TH = i == 0 ? TH0 : TH1, Z = i == 0 ? Z0 : Z1, ZD = i == 0 ? ZD0 : ZD1;
        d[TH] = rates[static_cast<std::size_t>(i)];
        const double z = s[Z], zd = s[ZD];
        double f = -a.spring_n_m * z - a.damper_n_s_m * zd + L.arm_force_z[static_cast<std::size_t>(i)];
        if (z < -a.stroke_m) f += -a.bump_factor * a.spring_n_m * (z + a.stroke_m);
        d[Z] = zd;
        d[ZD] = f / a.mass_kg;
        arm_loss += a.damper_n_s_m * zd * zd;
    }
    d[EDAMP] = L.damp_power;
    d[EFRIC] = L.fric_power;
    d[EARM] = arm_loss;
    return d;
}

S rk4(const Tower& tw, const Interface& v, const Inputs& in, const S& s, double h) {
    auto add = [](const S& a, const S& b, double k) {
        S o;
        for (std::size_t i = 0; i < o.size(); ++i) o[i] = a[i] + k * b[i];
        return o;
    };
    const S k1 = deriv(tw, v, in, s);
    const S k2 = deriv(tw, v, in, add(s, k1, 0.5 * h));
    const S k3 = deriv(tw, v, in, add(s, k2, 0.5 * h));
    const S k4 = deriv(tw, v, in, add(s, k3, h));
    S o;
    for (std::size_t i = 0; i < o.size(); ++i) o[i] = s[i] + h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    const Quaternion qn = core::normalized(q_of(o));
    o[QW] = qn.w;
    o[QW + 1] = qn.x;
    o[QW + 2] = qn.y;
    o[QW + 3] = qn.z;
    for (int i = 0; i < 2; ++i) {   // the closing angle stays inside its limits
        const Arm& a = tw.arms[static_cast<std::size_t>(i)];
        const std::size_t TH = i == 0 ? TH0 : TH1;
        o[TH] = std::clamp(o[TH], a.angle_min_deg * kDeg, a.angle_max_deg * kDeg);
    }
    return o;
}

double energy(const Tower& tw, const Interface& v, const S& s) {
    const Vec3 vv = v3(s, VX), w = v3(s, WX);
    double e = 0.5 * v.mass_kg * dot(vv, vv) + 0.5 * (v.i_axial * w.x * w.x + v.i_trans * (w.y * w.y + w.z * w.z)) +
               v.mass_kg * tw.gravity * s[RX + 2];
    for (int i = 0; i < 2; ++i) {
        const Arm& a = tw.arms[static_cast<std::size_t>(i)];
        const double z = s[i == 0 ? Z0 : Z1], zd = s[i == 0 ? ZD0 : ZD1];
        e += 0.5 * a.mass_kg * zd * zd + 0.5 * a.spring_n_m * z * z;
        if (z < -a.stroke_m) e += 0.5 * a.bump_factor * a.spring_n_m * (z + a.stroke_m) * (z + a.stroke_m);
    }
    const Loads L = loads(tw, v, s, {0.0, 0.0});
    auto spring = [&](const Contact& c) { return c.active ? 0.5 * tw.contact.stiffness_n_m * c.depth * c.depth : 0.0; };
    for (const auto& arm : L.hp)
        for (const auto& c : arm) e += spring(c);
    for (const auto& c : L.body_arm) e += spring(c);
    e += spring(L.body_column);
    return e;
}

}  // namespace vtvl::tower
