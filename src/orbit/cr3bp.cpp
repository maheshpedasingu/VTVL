// cr3bp.cpp - see cr3bp.hpp.
#include "orbit/cr3bp.hpp"

#include <cmath>
#include <stdexcept>

namespace vtvl::orbit::cr3bp {

State6 derivative(double mu, const State6& s) {
    const double x = s[0], y = s[1], z = s[2];
    const double d1 = std::sqrt((x + mu) * (x + mu) + y * y + z * z);
    const double d2 = std::sqrt((x - 1.0 + mu) * (x - 1.0 + mu) + y * y + z * z);
    const double k1 = (1.0 - mu) / (d1 * d1 * d1), k2 = mu / (d2 * d2 * d2);
    const double ux = x - k1 * (x + mu) - k2 * (x - 1.0 + mu);
    const double uy = y - k1 * y - k2 * y;
    const double uz = -k1 * z - k2 * z;
    return {s[3], s[4], s[5], ux + 2.0 * s[4], uy - 2.0 * s[3], uz};
}

double jacobi(double mu, const State6& s) {
    const double x = s[0], y = s[1], z = s[2];
    const double d1 = std::sqrt((x + mu) * (x + mu) + y * y + z * z);
    const double d2 = std::sqrt((x - 1.0 + mu) * (x - 1.0 + mu) + y * y + z * z);
    return x * x + y * y + 2.0 * (1.0 - mu) / d1 + 2.0 * mu / d2 - (s[3] * s[3] + s[4] * s[4] + s[5] * s[5]);
}

namespace {

// Newton on dU/dx along the x axis, from x0, staying inside the interval (lo, hi) that
// contains exactly one root.
double collinear(double mu, double x0, double lo, double hi) {
    double x = x0;
    for (int it = 0; it < 100; ++it) {
        const double a = x + mu, b = x - 1.0 + mu;
        const double ra = std::abs(a), rb = std::abs(b);
        const double f = x - (1.0 - mu) * a / (ra * ra * ra) - mu * b / (rb * rb * rb);
        const double df = 1.0 + 2.0 * (1.0 - mu) / (ra * ra * ra) + 2.0 * mu / (rb * rb * rb);
        double next = x - f / df;
        if (!(next > lo && next < hi)) {
            next = 0.5 * (x + (next <= lo ? lo : hi));  // damped back into the interval
        }
        const bool done = std::abs(next - x) < 1e-15 * std::max(1.0, std::abs(x));
        x = next;
        if (done) {
            return x;
        }
    }
    throw std::runtime_error("cr3bp: Lagrange point iteration did not converge");
}

}  // namespace

LagrangePoints lagrange_points(double mu) {
    if (!(mu > 0.0 && mu <= 0.5)) {
        throw std::invalid_argument("cr3bp: mu must be in (0, 0.5]");
    }
    const double rh = std::cbrt(mu / 3.0);  // Hill radius (first-order L1/L2 distance)
    LagrangePoints p;
    p.l1 = collinear(mu, 1.0 - mu - rh, -mu, 1.0 - mu);
    p.l2 = collinear(mu, 1.0 - mu + rh, 1.0 - mu, 2.0 + rh);
    p.l3 = collinear(mu, -1.0 - 5.0 * mu / 12.0, -3.0, -mu);
    p.l45_x = 0.5 - mu;
    p.l45_y = std::sqrt(3.0) / 2.0;
    return p;
}

IntegrationResult<6> propagate(double mu, const State6& s0, double t0, double t1, const IntegrationOptions& opt) {
    return integrate_dop853<6>([mu](double, const State6& s) { return derivative(mu, s); }, t0, s0, t1, opt);
}

}  // namespace vtvl::orbit::cr3bp
