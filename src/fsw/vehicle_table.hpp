// vehicle_table.hpp - the flight software's knowledge of the vehicle's mass
// properties (Phase 6b).
//
// The flight computer cannot call the simulation's mass model (that is truth).
// It carries a table, generated once from model M-7 (python/vtvl/vehicle_h1.py,
// or vtvl_sim --mass-properties), indexed by the USABLE propellant that the gauge
// reports, and interpolates linearly. Neglected: the RCS gas used (at most 20 kg,
// under 1.3 % of the mass), and the gauge noise (5 kg, 1-sigma).
#pragma once

#include <algorithm>
#include <cstddef>
#include <vector>

namespace vtvl::fsw {

struct VehicleTablePoint {
    double mass_kg{0.0};
    double x_cm_m{0.0};          // CoM along the axis, structural frame (from the gimbal pivot)
    double j_roll_kg_m2{0.0};
    double j_transverse_kg_m2{0.0};
};

struct VehicleTable {
    std::vector<double> usable_propellant_kg;  // strictly increasing
    std::vector<VehicleTablePoint> points;     // same length

    [[nodiscard]] bool valid() const {
        if (usable_propellant_kg.size() < 2 || usable_propellant_kg.size() != points.size()) {
            return false;
        }
        for (std::size_t i = 1; i < usable_propellant_kg.size(); ++i) {
            if (!(usable_propellant_kg[i] > usable_propellant_kg[i - 1])) {
                return false;
            }
        }
        return true;
    }

    // Linear interpolation, clamped at both ends.
    [[nodiscard]] VehicleTablePoint at(double usable_kg) const {
        const auto& u = usable_propellant_kg;
        if (usable_kg <= u.front()) {
            return points.front();
        }
        if (usable_kg >= u.back()) {
            return points.back();
        }
        const auto it = std::upper_bound(u.begin(), u.end(), usable_kg);
        const auto i = static_cast<std::size_t>(it - u.begin());
        const double s = (usable_kg - u[i - 1]) / (u[i] - u[i - 1]);
        const VehicleTablePoint& a = points[i - 1];
        const VehicleTablePoint& b = points[i];
        const auto lerp = [s](double p, double q) { return p + s * (q - p); };
        return {lerp(a.mass_kg, b.mass_kg), lerp(a.x_cm_m, b.x_cm_m), lerp(a.j_roll_kg_m2, b.j_roll_kg_m2),
                lerp(a.j_transverse_kg_m2, b.j_transverse_kg_m2)};
    }
};

}  // namespace vtvl::fsw
