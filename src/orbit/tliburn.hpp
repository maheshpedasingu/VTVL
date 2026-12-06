// tliburn.hpp - the TLI as a finite, throttled burn (DC-5b; docs/specs/DC5_LUNAR_MISSION_FLOWN.md, DC5-03).
//
// ANALYSIS, HYPOTHETICAL VEHICLE (E3): 3-DoF point mass on true states, gravity as given (G3 for DC-5).
//
// Engine: rated thrust F at vacuum Isp (the spacecraft's S-06 thrust, held for the no-payload mission), mass flow
// mdot = F / (Isp g0). Throttle law (the ascent's, P18-04): the throttle that holds the thrust acceleration at
// a_max = accel_limit_g g0, clamped to [throttle_min, throttle_max]. It depends on the mass only, so the mass and
// the achieved dv are known in closed form at every time of the burn (three phases, each possibly empty):
//   1. full:   throttle_max while F tmax / m < a_max          m = m0 - tmax mdot t,          dv = ve ln(m0 / m)
//   2. hold:   a = a_max                                      m = m1 exp(-a_max (t - t1) / ve), dv = a_max (t - t1)
//   3. floor:  throttle_min once F tmin / m > a_max           m = m2 - tmin mdot (t - t2),   dv = ve ln(m2 / m)
// The burn is pointed along a FIXED inertial direction u, centred on the impulsive TLI time (ignition at
// -t_burn / 2, cutoff at +t_burn / 2 relative to it) and cut off when the achieved dv equals the commanded dv.
// The trajectory is integrated with DOP853 in the given gravity, split at the phase boundaries.
//
// design(): Newton on w = dv u (three components, starting from the impulsive dv) so that the flown trajectory
// meets the impulsive design's targets: perilune altitude, perilune in the Moon's plane, entry flight-path angle
// (freereturn stage 3: the same residual units and tolerance). The ignition is re-centred at every evaluation.
#pragma once

#include <utility>
#include <vector>
#include <string>

#include "orbit/dop853.hpp"
#include "orbit/freereturn.hpp"
#include "orbit/propagator.hpp"

namespace vtvl::orbit::tliburn {

struct Engine {
    double thrust_n{5'632'273.434025819};   // rated, vacuum (S-06: thrust-to-weight 0.9 at ignition, 100 t stack)
    double isp_s{375.0};
    double accel_limit_g{4.0};
    double throttle_min{0.40};               // UNRESOLVED (P18-04)
    double throttle_max{1.0};
    void validate() const;                   // throws std::invalid_argument
    [[nodiscard]] double mdot() const;       // rated mass flow
    [[nodiscard]] double ve() const;         // Isp g0
};

struct Profile {      // the closed-form burn for a commanded dv from mass m0
    double m0{0}, dv{0};
    double t1{0}, m1{0};   // end of the full-throttle phase
    double t2{0}, m2{0};   // end of the hold phase
    double t_burn{0}, m_end{0};
    double propellant{0};
};
[[nodiscard]] Profile profile(const Engine& e, double m0, double dv);   // throws if dv < 0 or m0 <= 0
[[nodiscard]] double throttle(const Engine& e, const Profile& p, double t);   // t from ignition
[[nodiscard]] double mass(const Engine& e, const Profile& p, double t);
[[nodiscard]] double achieved_dv(const Engine& e, const Profile& p, double t);

struct Flown {
    bool ok{false};
    std::string error;
    State start, end;           // ECI at ignition and at cutoff
    double t_ignition{0};       // seconds relative to the impulsive TLI time
    double t_cutoff{0};
    Profile profile;
    long steps{0};
};
// Fly the burn: `s_tli` is the coasting state at the impulsive TLI time (t = 0 of g); it is propagated back to
// the ignition, then the burn is flown to cutoff.
// trace (SEP-05, optional): also the states every trace_dt seconds of the burn and at its phase boundaries, as (time
// from ignition, state); the burn is then integrated piecewise between those times (its end agrees with the
// untraced flight to the integrator's tolerance, not bit for bit).
[[nodiscard]] Flown fly(const GravityModel& g, const Engine& e, const State& s_tli, double m0, const core::Vec3& w,
                        const IntegrationOptions& opt = {}, std::vector<std::pair<double, State>>* trace = nullptr,
                        double trace_dt = 1.0);

struct Design {
    bool converged{false};
    std::string message;
    int iterations{-1};
    core::Vec3 w{};                    // commanded dv vector (m/s), along the fixed burn direction
    double dv_impulsive{0};
    double finite_loss{0};             // |w| - dv_impulsive
    Flown burn;
    freereturn::Analysis analysis;     // from the cutoff (times relative to the cutoff)
    double residual[3]{0, 0, 0};       // altitude/1000 km, out-of-plane/1000 km, entry angle (deg)
};
// spec: the impulsive design's spec (its tli_tdb_s is the impulsive TLI time; targets as there); s_tli the coasting
// state at that time; dv_imp the impulsive design's dv; m0 the mass at ignition.
// site_fd_steps: the difference steps [m/s] the second stage tries in turn (SEP-05 study; the default is the approved
// sequence; tests pass a failing first step to exercise the retry on any compiler).
[[nodiscard]] Design design(const freereturn::Spec& spec, const State& s_tli, double m0, const core::Vec3& dv_imp,
                            const Engine& e = {}, const std::vector<double>& site_fd_steps = {1e-5, 1e-4, 1e-6});

// The analysis from a cutoff state: the spec's epoch moved to the cutoff (times relative to the cutoff).
[[nodiscard]] freereturn::Analysis analyse_after(const freereturn::Spec& spec, const Flown& f);

}  // namespace vtvl::orbit::tliburn
