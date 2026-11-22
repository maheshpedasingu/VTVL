// mass_properties.hpp - mass, centre of mass and inertia as propellant drains
// (model M-7; requirement DYN-02; verification case V-09).
//
// Structural frame S: origin at the engine gimbal pivot, x along the vehicle
// axis toward the nose. The vehicle is axisymmetric about x, so the central
// inertia tensor in the body frame is diag(J_roll, J_t, J_t).
//
// Parts (all centred on the axis):
//   fixed parts  - mass m_i at x_i with their own roll and transverse inertia
//                  about their own centroid (thin shell or solid cylinder);
//   two tanks    - oxidiser and fuel, each a SOLID liquid cylinder of radius r_t
//                  that drains from the top: height h = m / (rho pi r_t^2),
//                  centroid at bottom + h/2. The share of each is fixed by the
//                  mixture ratio, so both drain in proportion.
// Totals (parallel-axis theorem):
//   m = sum m_i,  S1 = sum m_i x_i,  x_cm = S1 / m
//   J_roll = sum J_roll,i
//   J_t    = sum (J_t,i + m_i x_i^2) - m x_cm^2
//
// Exact derivatives with respect to the propellant mass m_p (used for the
// dJ/dt term of model M-2). Removing dm from a tank removes a thin disc at the
// liquid's TOP surface x_top = bottom + h, so (derivation in MATHEMATICAL_MODEL.md):
//   dS1/dm_p        = sum_k s_k x_top,k
//   d(J_t,k + m_k x_k^2)/dm_k = r_t^2/4 + x_top,k^2
//   dJ_roll/dm_p    = r_t^2 / 2
//   dJ_t/dm_p       = dQ/dm_p - 2 x_cm dS1/dm_p + x_cm^2,   Q = sum (J_t,i + m_i x_i^2)
//   dx_cm/dm_p      = (dS1/dm_p - x_cm) / m
// where s_k is tank k's share of the propellant.
//
// Assumption: the liquid rotates with the tank as a rigid body (no slosh, no
// internal swirl). Recorded in the limitations.
#pragma once

#include <array>
#include <cstddef>
#include <cmath>
#include <numbers>

namespace vtvl::world {

struct MassPart {
    double mass_kg{0.0};
    double x_m{0.0};
    double j_roll_own{0.0};        // about the axis [kg m^2]
    double j_transverse_own{0.0};  // about a transverse axis through the part's centroid
};

struct PropellantTank {
    double share{0.0};            // fraction of the total propellant mass in this tank
    double density_kg_m3{0.0};
    double bottom_x_m{0.0};
};

struct MassModel {
    std::array<MassPart, 4> fixed{};           // structure, engine, legs, RCS gas
    std::array<PropellantTank, 2> tanks{};     // oxidiser, fuel
    double tank_inner_radius_m{0.0};
};

struct MassProperties {
    double mass_kg{0.0};
    double x_cm_m{0.0};
    double j_roll{0.0};
    double j_transverse{0.0};
    // Derivatives with respect to the propellant mass [per kg].
    double dx_cm_dm{0.0};
    double dj_roll_dm{0.0};
    double dj_transverse_dm{0.0};
};

// Shapes used to build the fixed parts (own inertia about own centroid).
[[nodiscard]] inline MassPart thin_shell(double m, double x_centre, double radius, double length) {
    return {m, x_centre, m * radius * radius, m * (radius * radius / 2.0 + length * length / 12.0)};
}
[[nodiscard]] inline MassPart solid_cylinder(double m, double x_centre, double radius, double length) {
    return {m, x_centre, m * radius * radius / 2.0, m * (3.0 * radius * radius + length * length) / 12.0};
}

// `rcs_gas_fraction` scales the last fixed part (the RCS gas, which fills its
// tank uniformly, so mass and own inertia scale together). The derivatives are
// with respect to propellant only; the RCS-gas contribution to dJ/dt is
// neglected (flow 0.15 kg/s at most, at about 5 m from the CoM).
[[nodiscard]] inline MassProperties mass_properties(const MassModel& mm, double propellant_kg,
                                                    double rcs_gas_fraction = 1.0) {
    double m = 0.0;
    double s1 = 0.0;
    double q = 0.0;
    double j_roll = 0.0;
    for (std::size_t i = 0; i < mm.fixed.size(); ++i) {
        const double k = (i + 1 == mm.fixed.size()) ? rcs_gas_fraction : 1.0;
        const MassPart& p = mm.fixed[i];
        m += k * p.mass_kg;
        s1 += k * p.mass_kg * p.x_m;
        q += k * (p.j_transverse_own + p.mass_kg * p.x_m * p.x_m);
        j_roll += k * p.j_roll_own;
    }
    const double rt = mm.tank_inner_radius_m;
    const double area = std::numbers::pi * rt * rt;
    double ds1 = 0.0;
    double dq = 0.0;
    double djr = 0.0;
    for (const PropellantTank& t : mm.tanks) {
        const double mp = t.share * propellant_kg;
        const double h = mp / (t.density_kg_m3 * area);
        const double xc = t.bottom_x_m + h / 2.0;
        const double x_top = t.bottom_x_m + h;
        m += mp;
        s1 += mp * xc;
        q += mp * (3.0 * rt * rt + h * h) / 12.0 + mp * xc * xc;
        j_roll += mp * rt * rt / 2.0;
        ds1 += t.share * x_top;
        dq += t.share * (rt * rt / 4.0 + x_top * x_top);
        djr += t.share * rt * rt / 2.0;
    }
    MassProperties out;
    out.mass_kg = m;
    out.x_cm_m = s1 / m;
    out.j_roll = j_roll;
    out.j_transverse = q - m * out.x_cm_m * out.x_cm_m;
    out.dx_cm_dm = (ds1 - out.x_cm_m) / m;
    out.dj_roll_dm = djr;
    out.dj_transverse_dm = dq - 2.0 * out.x_cm_m * ds1 + out.x_cm_m * out.x_cm_m;
    return out;
}

}  // namespace vtvl::world
