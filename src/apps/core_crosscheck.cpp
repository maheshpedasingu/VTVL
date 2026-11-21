// core_crosscheck.cpp - prints core-math results for independent checking.
//
// The Python reference (python/vtvl/quaternion_ref.py) computes the same
// quantities a different way: rotation matrices from Rodrigues' formula
// instead of quaternion algebra, and compositions as matrix products instead of
// quaternion products. python/tests/test_crosscheck_cpp.py runs this program
// and compares. Agreement between two independently derived implementations is
// the evidence; agreement of the C++ with itself would prove nothing (V&V plan).
//
// Output: CSV on stdout, one row per case, full double precision.

#include <array>
#include <cstdio>

#include "core/frames.hpp"
#include "core/quaternion.hpp"
#include "core/vec3.hpp"

namespace {

using vtvl::core::Quaternion;
using vtvl::core::Vec3;

struct Case {
    Quaternion a;  // not necessarily unit length; normalised below
    Quaternion b;
    Vec3 v;
};

// Fixed cases chosen to cover the awkward spots: identity, 90 and 180 degree
// rotations, a near-180 rotation, a tiny rotation, an upright vehicle (tilt 0,
// the 3-2-1 gimbal-lock attitude), and general rotations.
constexpr std::array<Case, 8> kCases{{
    {{1.0, 0.0, 0.0, 0.0}, {1.0, 0.0, 0.0, 0.0}, {1.0, 2.0, 3.0}},
    {{0.7071067811865476, 0.0, 0.0, 0.7071067811865476}, {0.9, 0.1, -0.2, 0.3}, {1.0, 0.0, 0.0}},
    {{0.0, 1.0, 0.0, 0.0}, {0.5, 0.5, 0.5, 0.5}, {0.3, -0.7, 0.2}},
    {{1e-6, 0.0, 1.0, 0.0}, {0.2, -0.9, 0.1, 0.4}, {-1.0, 4.0, 0.5}},
    {{1.0, 1e-7, -2e-7, 3e-7}, {0.6, 0.0, 0.8, 0.0}, {10.0, -20.0, 30.0}},
    {{0.7071067811865476, 0.0, -0.7071067811865476, 0.0}, {0.8, 0.2, 0.3, -0.1}, {1.0, 0.0, 0.0}},
    {{0.3, -0.4, 0.5, 0.6}, {-0.1, 0.7, -0.2, 0.3}, {0.0, 0.0, 1.0}},
    {{-0.8, 0.1, 0.2, -0.3}, {0.4, 0.4, -0.4, 0.6}, {2.5, -1.5, 0.75}},
}};

}  // namespace

int main() {
    std::printf(
        "case,aw,ax,ay,az,bw,bx,by,bz,vx,vy,vz,"
        "Rav_x,Rav_y,Rav_z,ab_w,ab_x,ab_y,ab_z,phi_x,phi_y,phi_z,tilt\n");
    int i = 0;
    for (const Case& c : kCases) {
        const Quaternion a = vtvl::core::normalized(c.a);
        const Quaternion b = vtvl::core::normalized(c.b);
        const Vec3 rv = vtvl::core::rotate(a, c.v);
        const Quaternion ab = a * b;
        const Vec3 phi = vtvl::core::to_rotation_vector(a);
        const double tilt = vtvl::core::tilt_from_vertical(a);
        std::printf(
            "%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,"
            "%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
            i, a.w, a.x, a.y, a.z, b.w, b.x, b.y, b.z, c.v.x, c.v.y, c.v.z, rv.x, rv.y, rv.z, ab.w, ab.x,
            ab.y, ab.z, phi.x, phi.y, phi.z, tilt);
        ++i;
    }
    return 0;
}
