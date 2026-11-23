// constants.hpp - Earth constants for the orbital module (Phase 12; decisions E5, ENV-10).
//
// WGS 84 (NIMA TR8350.2, 3rd ed., amendment 2004; NGA): GM, equatorial radius, flattening
// and the nominal mean angular velocity of the Earth. J2 from EGM2008 (Pavlis et al. 2012):
// normalised C20 = -4.84165143790815e-4, so J2 = -sqrt(5) C20 = 1.0826267e-3.
#pragma once

namespace vtvl::orbit::earth {

inline constexpr double kMu = 3.986004418e14;            // GM incl. atmosphere [m^3/s^2]
inline constexpr double kRadius = 6378137.0;             // equatorial radius a [m]
inline constexpr double kFlattening = 1.0 / 298.257223563;
inline constexpr double kRotationRate = 7.292115e-5;     // [rad/s]
inline constexpr double kJ2 = 1.0826267e-3;              // from EGM2008 C20 (see above)

}  // namespace vtvl::orbit::earth
