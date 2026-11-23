// frames.cpp - see frames.hpp.
#include "orbit/frames.hpp"

#include <cmath>

#include "orbit/constants.hpp"

namespace vtvl::orbit {

namespace {

core::Vec3 rot_z(const core::Vec3& v, double angle) {  // R3(angle): frame rotation by +angle
    const double c = std::cos(angle), s = std::sin(angle);
    return {c * v.x + s * v.y, -s * v.x + c * v.y, v.z};
}

}  // namespace

State eci_to_ecef(const State& eci, double theta) {
    const core::Vec3 r = rot_z(eci.r, theta);
    const core::Vec3 w{0.0, 0.0, earth::kRotationRate};
    return {r, rot_z(eci.v, theta) - core::cross(w, r)};
}

State ecef_to_eci(const State& ecef, double theta) {
    const core::Vec3 w{0.0, 0.0, earth::kRotationRate};
    const core::Vec3 v_rot = ecef.v + core::cross(w, ecef.r);
    return {rot_z(ecef.r, -theta), rot_z(v_rot, -theta)};
}

core::Vec3 geodetic_to_ecef(const Geodetic& g) {
    const double a = earth::kRadius;
    const double e2 = earth::kFlattening * (2.0 - earth::kFlattening);
    const double sl = std::sin(g.lat), cl = std::cos(g.lat);
    const double n = a / std::sqrt(1.0 - e2 * sl * sl);  // prime vertical radius of curvature
    return {(n + g.h) * cl * std::cos(g.lon), (n + g.h) * cl * std::sin(g.lon), (n * (1.0 - e2) + g.h) * sl};
}

Geodetic ecef_to_geodetic(const core::Vec3& r) {
    const double a = earth::kRadius;
    const double e2 = earth::kFlattening * (2.0 - earth::kFlattening);
    const double p = std::hypot(r.x, r.y);
    Geodetic g;
    g.lon = std::atan2(r.y, r.x);
    // Fixed-point iteration: lat = atan2(z + e2 N sin lat, p). Converges in a few steps
    // everywhere outside the Earth's core.
    double lat = std::atan2(r.z, p * (1.0 - e2));
    double n = a;
    for (int it = 0; it < 30; ++it) {
        const double sl = std::sin(lat);
        n = a / std::sqrt(1.0 - e2 * sl * sl);
        const double next = std::atan2(r.z + e2 * n * sl, p);
        const bool done = std::abs(next - lat) < 1e-14;
        lat = next;
        if (done) {
            break;
        }
    }
    g.lat = lat;
    const double sl = std::sin(lat), cl = std::cos(lat);
    n = a / std::sqrt(1.0 - e2 * sl * sl);
    // Height: well conditioned at all latitudes (cos for low, sin for high latitudes).
    g.h = std::abs(cl) > 0.5 ? p / cl - n : r.z / sl - n * (1.0 - e2);
    return g;
}

}  // namespace vtvl::orbit
