// vtvl_orbit - orbit propagation from the command line (Phase 12).
//
//   vtvl_orbit propagate <pointmass|j2> <rtol> <atol> x y z vx vy vz t0 t1 [t2 ...]
//   vtvl_orbit kepler x y z vx vy vz dt
//   vtvl_orbit elements x y z vx vy vz
//   vtvl_orbit hohmann r1 r2
//   vtvl_orbit lambert x1 y1 z1 x2 y2 z2 tof [prograde|retrograde]
//   vtvl_orbit lagrange mu
//   vtvl_orbit cr3bp mu rtol atol x y z vx vy vz t1        (non-dimensional, rotating frame)
//   vtvl_orbit time YYYY MM DD hh mm ss.s                  (UTC in: TT seconds since J2000, ERA)
//   vtvl_orbit moon tdb_seconds                            (ANALYTIC Moon, ECI)
//   vtvl_orbit freereturn YYYY MM DD hh mm ss [perilune_alt_m entry_fpa_deg] [--csv FILE]
//                         [--g3 MOON_FILE SUN_FILE]     (G3: JPL Moon and Sun; default G2)
//   vtvl_orbit ephemeris FILE tdb_seconds                 (interpolated state from a Horizons table)
//   vtvl_orbit corridor SPEED [--ld X] [--beta X] [--rn X] [--gmax X] [--vacuum]
//                                                         (equatorial eastward entry at 120 km)
//   vtvl_orbit entry SPEED FPA_DEG BANK_DEG [same options]  (one constant-bank entry)
//   vtvl_orbit guided SPEED FPA_DEG RANGE_KM [--density X] [--ld-scale X] [--beta-scale X] [--log FILE]
//                                                         (one guided entry; truth dispersed by the scales)
//   vtvl_orbit entry-campaign N SEED [SPEED FPA_DEG RANGE_KM]  (ENT-V2; default 11000 -6.5 2500)
//   vtvl_orbit recover (Phase 19; see run_recover for the REQUIRED options)
//   vtvl_orbit ascent  (Phase 18; every scenario option REQUIRED, P18-11; built by python/vtvl/ascent.py
//                       cpp_args from config/ascent/expansion_ascent.toml and the sizing file)
//       --payload KG --booster DRY PROP RESERVE ISP_SL ISP_VAC --ship DRY PROP RESERVE ISP_SL ISP_VAC
//       --booster-tw X --ship-tw X --gmax X --throttle-min X --throttle-max X --q-limit PA|none
//       --diameter M --cd-table M:CD,... --ground-ref-offset M
//       --latitude DEG --altitude M --inclination DEG --pitchover-speed MPS --separation-delay S
//       --separation-dv MPS --staging-coast S --min-clearance M --ignition-max-q PA --max-ignition-wait S
//       --rtol X --atol X --sample S --max-steps-per-second N --tolerance-scale X
//       and exactly one of: --steer KICK_DEG A B PSI_RAD T_CUT | --kick DEG | --kick-range MIN MAX STEP --kick-tol DEG
//       optional: --sizing-losses MPS --scenario-sha256 HEX --vehicle-sha256 HEX --log FILE
//       tests only: --test-model with --no-gravity --no-j2 --no-atmosphere --no-earth-rotation
//       (JSON: termination record, constraints C1-C8, gates AV-1..3, allowance finding, effective
//        configuration and its SHA-256; exit 0 only when all three gates pass)
// Entry vehicle values are LABELLED PLACEHOLDERS (P15-02) until vehicle sizing (E3).
// propagate models: pointmass (G0), j2 (G1), earthmoon:<epoch TDB seconds since J2000> (G2).
// SI units, Earth-centred inertial frame, Earth constants of orbit/constants.hpp. Prints one
// JSON object on stdout with every number written to 17 significant digits, so the Python
// cross-check (python/vtvl/orbit.py, ORB-V10) compares exact binary values.
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <numbers>
#include <set>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "orbit/ascent.hpp"
#include "orbit/constants.hpp"
#include "orbit/cr3bp.hpp"
#include "orbit/entry.hpp"
#include "orbit/entry_guidance.hpp"
#include "orbit/ephemeris.hpp"
#include "orbit/freereturn.hpp"
#include "orbit/tliburn.hpp"
#include "orbit/mcc.hpp"
#include "orbit/kepler.hpp"
#include "orbit/moon.hpp"
#include "orbit/propagator.hpp"
#include "orbit/booster6dof.hpp"
#include "orbit/booster6dof_guided.hpp"
#include "orbit/recovery.hpp"
#include "orbit/descent.hpp"
#include "orbit/refuel.hpp"
#include "orbit/rendezvous.hpp"
#include "orbit/time.hpp"
#include "orbit/transfer.hpp"

namespace {

using vtvl::orbit::State;

int usage() {
    std::fprintf(stderr,
                 "usage:\n"
                 "  vtvl_orbit propagate <pointmass|j2> <rtol> <atol> x y z vx vy vz t0 t1 [t2 ...]\n"
                 "  vtvl_orbit kepler x y z vx vy vz dt\n"
                 "  vtvl_orbit elements x y z vx vy vz\n"
                 "  vtvl_orbit hohmann r1 r2\n"
                 "  vtvl_orbit lambert x1 y1 z1 x2 y2 z2 tof [prograde|retrograde]\n"
                 "  vtvl_orbit lagrange mu\n"
                 "  vtvl_orbit cr3bp mu rtol atol x y z vx vy vz t1\n"
                 "  vtvl_orbit time YYYY MM DD hh mm ss.s\n"
                 "  vtvl_orbit moon tdb_seconds\n"
                 "  vtvl_orbit freereturn YYYY MM DD hh mm ss [perilune_alt_m entry_fpa_deg] [--csv FILE]\n"
                 "      [--park-orbit INC_DEG NODE LEAD_DEG]   DC-4a: parking orbit given (NODE in deg, or a / b)\n"
                 "      [--tli-state x y z vx vy vz]           DC-5a: the state before TLI given (ECI, at the date)\n"
                 "  vtvl_orbit tliburn YYYY MM DD hh mm ss --tli-state x y z vx vy vz --mass M0 [--g3 MOON SUN]\n"
                 "                    [--engine THRUST ISP GMAX TMIN] [--csv FILE] [--fly WX WY WZ]   DC-5b: finite TLI burn\n"
                 "  vtvl_orbit mcc|evaluate TDB_S --state x y z vx vy vz [--after-perilune] [--aim TDB_S x y z]\n"
                 "                    [--site LAT_DEG LON_DEG DOWNRANGE_KM] [--site-cross-only] [--perilune M] [--g3 MOON SUN]\n"
                 "                        [--g3 MOON_FILE SUN_FILE]\n"
                 "  vtvl_orbit ephemeris FILE tdb_seconds\n"
                 "  vtvl_orbit corridor SPEED [--ld X] [--beta X] [--rn X] [--gmax X] [--vacuum]\n"
                 "  vtvl_orbit entry SPEED FPA_DEG BANK_DEG [same options]\n"
                 "  vtvl_orbit guided SPEED FPA_DEG RANGE_KM [--cross KM] [--density X] [--ld-scale X] [--beta-scale X] [--log FILE]\n"
                 "  vtvl_orbit entry-campaign N SEED [SPEED FPA_DEG RANGE_KM]\n"
                 "  vtvl_orbit guided-state TDB_S --state x y z vx vy vz --target LAT_DEG LON_DEG [--log FILE]   DC-6b\n"
                 "                     [--period S --predictor-sample S --predictor-rtol X --deadband-low DEG --bank-rate DEG_S]\n"
                 "                     (change Phase 16's settings; DC-6 uses --bank-rate 45, DC6-04-A2)\n"
                 "                     [--beta KG_M2]   (the vehicle's ballistic coefficient, flown and predicted; DC-6e)\n"
                 "  vtvl_orbit rendezvous --target x y z vx vy vz --tanker x y z vx vy vz --mass KG\n"
                 "                     [--phasing-alt M] [--rtol X] [--min-wait S] [--pointmass]   DC-4b rendezvous\n"
                 "                     [--final-approach STANDOFF_M SPEED_MPS PULSE_S] [--targeted-raise]   DC-4b FA, TR (off by default)\n"
                 "                     [--g3 MOON SUN --epoch TDB_S]   DC-4b G3R: both craft in G3 (default J2)\n"
                 "                     [--drag RHO_REF H_REF SCALE CD AREA]   DC-4 DRAG: exponential thermosphere (a SENSITIVITY)\n"
                 "  vtvl_orbit refuel --receiver DRY RESERVE PROPELLANT --tli S --target KG [--capacity KG]\n"
                 "                     [--tanker T_INSERT DRY RESERVE PROPELLANT T_CONTACT [--burn T DV ...]] ...\n"
                 "                     [--rate KG_S] [--loss X] [--boiloff PER_DAY] [--isp S]   DC-4c propellant ledger\n"
                 "                     (times in s from the receiver's insertion; each --burn belongs to the last --tanker)\n"
                 "  vtvl_orbit descent TDB_S --state x y z vx vy vz --mass KG --site LAT_DEG LON_DEG [--fall-only]\n"
                 "                     [--segments FILE] [--gate EAST NORTH HEIGHT]   DC-6c terminal descent to the approach gate\n"
                 "                     (the gate's centre-of-mass point from the tower base, m; default 0 0 200, S-08)\n"
                 "                     [--gate-velocity VE VN VU]   (the burn's target velocity at the gate; default 0)\n"
                 "                     [--gate-tol HPOS VPOS HSPD VSPD TILT_DEG]   (default S-08: 5 5 2 5, tilt 180 = off)\n"
                 "                     [--settle HEIGHT_M TILT_DEG] [--settle-tol HPOS VPOS HSPD VSPD TILT_DEG]   (hand-over study:\n"
                 "                     the burn aims HEIGHT_M above the gate, then a settle to rest with the thrust within TILT_DEG\n"
                 "                     of vertical, ending inside --settle-tol, default 1 1 0.5 1 5; off by default)\n"
                 "                     [--settle-tgo-floor S] [--burn-tgo-floor S]   (the laws' least time to go; 0 = off)\n"
                 "                     [--settle-upright-first]   (the settle first turns upright at minimum throttle)\n"
                 "  vtvl_orbit ascent (every scenario option required; see the header of vtvl_orbit.cpp)\n"
                 "                    --payload KG --booster DRY PROP RESERVE ISP_SL ISP_VAC\n"
                 "                    --ship DRY PROP RESERVE ISP_SL ISP_VAC --booster-tw X --ship-tw X --gmax X\n"
                 "                    [--diameter M] [--cd X | --cd-table M:CD,...] [--throttle-min X] [--throttle-max X]\n"
                 "                    [--q-limit PA] [--latitude DEG] [--altitude M] [--inclination DEG] [--pitchover-speed MPS]\n"
                 "                    [--separation-delay S] [--separation-dv MPS] [--staging-coast S] [--min-clearance M]\n"
                 "                    [--ignition-max-q PA] [--max-ignition-wait S] [--sizing-losses MPS]\n"
                 "                    [--kick DEG | --kick-range MIN MAX STEP] [--steer KICK A B PSI T_CUT] [--log FILE]\n"
                 "propagate models: pointmass | j2 | earthmoon:<epoch TDB s since J2000> | g3:<epoch> with --g3 MOON SUN\n");
    return 2;
}

double num(const char* s) {
    char* end = nullptr;
    const double v = std::strtod(s, &end);
    if (end == s || *end != '\0') {
        throw std::invalid_argument(std::string("not a number: ") + s);
    }
    return v;
}

State state_from(char** a) { return {{num(a[0]), num(a[1]), num(a[2])}, {num(a[3]), num(a[4]), num(a[5])}}; }

void print_state(const State& s) {
    std::printf("\"r\": [%.17g, %.17g, %.17g], \"v\": [%.17g, %.17g, %.17g]", s.r.x, s.r.y, s.r.z, s.v.x, s.v.y,
                s.v.z);
}

namespace en = vtvl::orbit::entry;

namespace as = vtvl::orbit::ascent;

void print_y(const char* name, const as::Y& y) {
    std::printf("\"%s\": [", name);
    for (std::size_t i = 0; i < y.size(); ++i) std::printf("%s%.17g", i ? ", " : "", y[i]);
    std::printf("]");
}

std::string json_escape(const std::string& s) {
    std::string o;
    for (const char ch : s) {
        if (ch == '"' || ch == '\\') o += '\\';
        o += ch;
    }
    return o;
}

void print_ascent(const as::Vehicle& v, const as::Mission& m, const as::Options& o, const as::Solution& sol,
                  bool solved, const as::GateReport& rep, const std::string& scenario_sha, const std::string& vehicle_sha) {
    const as::Flight& f = sol.flight;
    const as::Steering& st = sol.steering;
    const auto& gates = rep.gates;
    std::printf("{\"ascent\": {\"ok\": %s, \"error\": \"%s\", \"solved\": %s, \"kick_evaluations\": %d,\n", f.ok ? "true" : "false",
                json_escape(f.ok ? sol.error : (f.error.empty() ? sol.error : f.error)).c_str(), solved ? "true" : "false",
                sol.kick_evaluations);
    std::printf(" \"termination\": {\"reason\": \"%s\", \"phase\": \"%s\", \"time\": %.17g, \"height_m\": %.17g, "
                "\"steps\": %ld, \"rejected\": %ld, \"evaluations\": %ld, \"message\": \"%s\", ",
                as::to_string(f.termination), as::to_string(f.termination_phase), f.termination_time, f.termination_height,
                f.steps, f.rejected, f.evaluations, json_escape(f.error).c_str());
    print_y("state", f.termination_state);
    std::printf("},\n");
    std::printf(" \"labels\": {\"drag\": \"PLACEHOLDER (S-07): constant or tabulated Cd, %.17g m diameter\", "
                "\"booster_ascent_isp\": \"pressure-dependent (P17-01)\", \"throttle_min\": \"UNRESOLVED engine assumption (P18-04)\", "
                "\"separation_and_ignition\": \"UNRESOLVED placeholders (P18-08)\", "
                "\"ground\": \"WGS 84 ellipsoid at 0 m (terrain stand-in), h_ref UNRESOLVED placeholder (P18-10)\", "
                "\"model\": \"%s\"},\n",
                v.diameter, o.full_model() ? "full" : "TEST MODEL: switches off (--test-model)");
    std::printf(" \"limits\": {\"max_accel_g\": %.17g, \"throttle_min\": %.17g, \"throttle_max\": %.17g, \"q_limit\": %.17g},\n",
                v.max_accel_g, v.throttle_min, v.throttle_max, std::isinf(v.q_limit) ? -1.0 : v.q_limit);
    std::printf(" \"mission\": {\"pitchover_speed\": %.17g, \"separation_delay\": %.17g, \"separation_dv\": %.17g, "
                "\"staging_coast\": %.17g, \"min_clearance\": %.17g, \"ignition_max_q\": %.17g, \"max_ignition_wait\": %.17g},\n",
                m.pitchover_speed, m.separation_delay, m.separation_dv, m.staging_coast, m.min_clearance, m.ignition_max_q,
                m.max_ignition_wait);
    // P18-11: the effective configuration, its SHA-256, and the source files' hashes passed in.
    const std::string canon = as::canonical_configuration(v, m, o);
    std::printf(" \"effective_configuration\": {");
    {
        std::size_t pos = 0;
        bool first = true;
        while (pos < canon.size()) {
            const std::size_t nl = canon.find('\n', pos);
            const std::string line = canon.substr(pos, nl - pos);
            const std::size_t eq = line.find('=');
            std::printf("%s\"%s\": \"%s\"", first ? "" : ", ", line.substr(0, eq).c_str(), line.substr(eq + 1).c_str());
            first = false;
            pos = nl + 1;
        }
    }
    std::printf("},\n \"configuration_sha256\": \"%s\", \"scenario_file_sha256\": \"%s\", \"vehicle_file_sha256\": \"%s\",\n",
                as::configuration_sha256(v, m, o).c_str(), json_escape(scenario_sha).c_str(), json_escape(vehicle_sha).c_str());
    std::printf(" \"steering\": {\"kick_deg\": %.17g, \"a\": %.17g, \"b\": %.17g, \"psi\": %.17g, \"t_cut\": %.17g},\n",
                st.kick_deg, st.a, st.b, st.psi, st.t_cut);
    std::printf(" \"t_vertical\": %.17g, \"t_pitchover\": %.17g, \"t_burnout\": %.17g, \"t_separation\": %.17g, "
                "\"t_planned_ignition\": %.17g, \"t_ignition\": %.17g, \"t_cutoff\": %.17g,\n",
                f.t_vertical, f.t_pitchover, f.t_burnout, f.t_separation, f.t_planned_ignition, f.t_ignition, f.t_cutoff);
    std::printf(" \"clearance_at_ignition\": %.17g, \"q_at_ignition\": %.17g,\n ", f.clearance_at_ignition, f.q_at_ignition);
    print_y("y_burnout", f.y_burnout);
    std::printf(",\n ");
    print_y("y_pre_separation", f.y_pre_separation);
    std::printf(",\n ");
    print_y("y_separation", f.y_separation);
    std::printf(",\n ");
    print_y("y_booster_separation", f.y_booster_separation);
    std::printf(",\n ");
    print_y("y_ignition", f.y_ignition);
    std::printf(",\n ");
    print_y("y_booster_ignition", f.y_booster_ignition);
    std::printf(",\n ");
    print_y("y_cutoff", f.y_cutoff);
    std::printf(",\n \"errors\": {\"radius_km\": %.17g, \"fpa_deg\": %.17g, \"speed_mps\": %.17g, \"inclination_deg\": %.17g},\n",
                sol.errors[0], sol.errors[1], sol.errors[2], sol.errors[3]);
    std::printf(" \"osculating\": {\"perigee_altitude_m\": %.17g, \"apogee_altitude_m\": %.17g},\n", rep.perigee_altitude,
                rep.apogee_altitude);
    std::printf(" \"margin_kg\": %.17g, \"liftoff_mass_kg\": %.17g,\n", sol.margin, v.liftoff_mass());
    std::printf(" \"losses\": {\"ideal_dv\": %.17g, \"gravity\": %.17g, \"drag\": %.17g, \"steering\": %.17g, \"total\": %.17g},\n",
                f.ideal_dv(), f.gravity_loss(), f.drag_loss(), f.steering_loss(),
                f.gravity_loss() + f.drag_loss() + f.steering_loss());
    std::printf(" \"allowance\": {\"status\": \"%s\", \"ratio\": %.17g},\n", rep.allowance.c_str(), rep.allowance_ratio);
    std::printf(" \"max_q\": %.17g, \"max_q_time\": %.17g, \"max_q_mach\": %.17g, \"max_accel_g\": %.17g, \"min_throttle\": %.17g,\n",
                f.max_q, f.max_q_time, f.max_q_mach, f.max_accel_g, f.min_throttle);
    std::printf(" \"violations\": [");
    for (std::size_t i = 0; i < f.violations.size(); ++i) std::printf("%s\"%s\"", i ? ", " : "", json_escape(f.violations[i]).c_str());
    std::printf("],\n \"constraints\": [");
    for (std::size_t i = 0; i < rep.constraints.size(); ++i) {
        const auto& c = rep.constraints[i];
        std::printf("%s\n  {\"id\": \"%s\", \"name\": \"%s\", \"applicable\": %s, \"pass\": %s, \"measured\": %.17g, "
                    "\"limit\": %.17g, \"detail\": \"%s\"}",
                    i ? "," : "", c.id.c_str(), json_escape(c.name).c_str(), c.applicable ? "true" : "false",
                    c.pass ? "true" : "false", c.measured, std::isinf(c.limit) ? -1.0 : c.limit, json_escape(c.detail).c_str());
    }
    std::printf("],\n \"candidates\": [");
    for (std::size_t i = 0; i < sol.candidates.size(); ++i) {
        const auto& c = sol.candidates[i];
        std::printf("%s\n  {\"kick_deg\": %.17g, \"converged\": %s, \"feasible\": %s, \"margin_kg\": %.17g, \"reason\": \"%s\"}",
                    i ? "," : "", c.kick_deg, c.converged ? "true" : "false", c.feasible ? "true" : "false", c.margin,
                    json_escape(c.reason).c_str());
    }
    std::printf("],\n \"warning\": \"%s\",\n \"gates\": {", json_escape(sol.warning).c_str());
    for (std::size_t i = 0; i < gates.size(); ++i) {
        std::printf("%s\"%s\": {\"pass\": %s, \"detail\": \"%s\"}", i ? ", " : "", gates[i].id.c_str(),
                    gates[i].pass ? "true" : "false", json_escape(gates[i].detail).c_str());
    }
    std::printf("}}}\n");
}

// P18-11: every scenario option is required (no CLI defaults); invalid or missing input is
// reported as INVALID_INPUT, on stderr and as JSON.
int ascent_invalid(const std::string& msg) {
    std::fprintf(stderr, "vtvl_orbit ascent: %s\n", msg.c_str());
    std::printf("{\"ascent\": {\"ok\": false, \"solved\": false, \"error\": \"%s\", \"termination\": {\"reason\": \"INVALID_INPUT\", "
                "\"message\": \"%s\"}}}\n",
                json_escape(msg).c_str(), json_escape(msg).c_str());
    return 1;
}

int run_ascent(const std::vector<std::string>& a) {
    as::Vehicle v;
    as::Mission m;
    as::Options o;
    std::optional<as::Steering> steer;
    std::optional<double> fixed_kick;
    double sizing_losses = std::nan("");
    std::string log_file;
    std::string scenario_sha;
    std::string vehicle_sha;
    bool test_model = false;
    std::set<std::string> seen;
    try {
        const auto need = [&](std::size_t k, std::size_t n) {
            if (k + n >= a.size()) throw std::invalid_argument("missing values after " + a[k]);
        };
        const auto stage = [&](std::size_t k) {
            return as::StageSpec{num(a[k + 1].c_str()), num(a[k + 2].c_str()), num(a[k + 3].c_str()), num(a[k + 4].c_str()),
                                 num(a[k + 5].c_str())};
        };
        // Single-value options: name -> where the value goes.
        const std::map<std::string, std::function<void(double)>> single{
            {"--payload", [&](double x) { v.payload = x; }},
            {"--booster-tw", [&](double x) { v.booster_tw = x; }},
            {"--ship-tw", [&](double x) { v.ship_tw = x; }},
            {"--gmax", [&](double x) { v.max_accel_g = x; }},
            {"--throttle-min", [&](double x) { v.throttle_min = x; }},
            {"--throttle-max", [&](double x) { v.throttle_max = x; }},
            {"--diameter", [&](double x) { v.diameter = x; }},
            {"--ground-ref-offset", [&](double x) { v.ground_ref_offset = x; }},
            {"--latitude", [&](double x) { m.latitude_deg = x; }},
            {"--altitude", [&](double x) { m.target_radius = vtvl::orbit::earth::kRadius + x; }},
            {"--inclination", [&](double x) { m.inclination_deg = x; }},
            {"--pitchover-speed", [&](double x) { m.pitchover_speed = x; }},
            {"--separation-delay", [&](double x) { m.separation_delay = x; }},
            {"--separation-dv", [&](double x) { m.separation_dv = x; }},
            {"--staging-coast", [&](double x) { m.staging_coast = x; }},
            {"--min-clearance", [&](double x) { m.min_clearance = x; }},
            {"--ignition-max-q", [&](double x) { m.ignition_max_q = x; }},
            {"--max-ignition-wait", [&](double x) { m.max_ignition_wait = x; }},
            {"--rtol", [&](double x) { o.rtol = x; }},
            {"--atol", [&](double x) { o.atol = x; }},
            {"--sample", [&](double x) { o.sample = x; }},
            {"--max-steps-per-second", [&](double x) { o.max_steps_per_second = x; }},
            {"--tolerance-scale", [&](double x) { o.tolerance_scale = x; }},
            {"--kick-tol", [&](double x) { o.kick_tol = x; }},
            {"--sizing-losses", [&](double x) { sizing_losses = x; }},
            {"--kick", [&](double x) { fixed_kick = x; }},
        };
        for (std::size_t k = 0; k < a.size(); ++k) {
            const std::string& x = a[k];
            if (!seen.insert(x).second && x.rfind("--", 0) == 0) throw std::invalid_argument("option given twice: " + x);
            if (const auto it = single.find(x); it != single.end()) {
                need(k, 1);
                it->second(num(a[++k].c_str()));
            } else if (x == "--booster") {
                need(k, 5);
                v.booster = stage(k);
                k += 5;
            } else if (x == "--ship") {
                need(k, 5);
                v.ship = stage(k);
                k += 5;
            } else if (x == "--q-limit") {
                need(k, 1);
                const std::string q = a[++k];
                v.q_limit = q == "none" ? as::kInf : num(q.c_str());
            } else if (x == "--cd-table") {
                need(k, 1);
                v.cd_mach.clear();
                const std::string t = a[++k];
                std::size_t pos = 0;
                while (pos <= t.size()) {
                    const std::size_t comma = std::min(t.find(',', pos), t.size());
                    const std::string item = t.substr(pos, comma - pos);
                    const std::size_t colon = item.find(':');
                    if (colon == std::string::npos) throw std::invalid_argument("--cd-table item without ':': " + item);
                    v.cd_mach.emplace_back(num(item.substr(0, colon).c_str()), num(item.substr(colon + 1).c_str()));
                    pos = comma + 1;
                }
            } else if (x == "--kick-range") {
                need(k, 3);
                o.kick_min = num(a[k + 1].c_str());
                o.kick_max = num(a[k + 2].c_str());
                o.kick_step = num(a[k + 3].c_str());
                k += 3;
            } else if (x == "--steer") {
                need(k, 5);
                steer = as::Steering{num(a[k + 1].c_str()), num(a[k + 2].c_str()), num(a[k + 3].c_str()),
                                     num(a[k + 4].c_str()), num(a[k + 5].c_str())};
                k += 5;
            } else if (x == "--log") {
                need(k, 1);
                log_file = a[++k];
            } else if (x == "--scenario-sha256") {
                need(k, 1);
                scenario_sha = a[++k];
            } else if (x == "--vehicle-sha256") {
                need(k, 1);
                vehicle_sha = a[++k];
            } else if (x == "--test-model") {
                test_model = true;
            } else if (x == "--no-gravity" || x == "--no-j2" || x == "--no-atmosphere" || x == "--no-earth-rotation") {
                if (x == "--no-gravity") o.gravity = false;
                if (x == "--no-j2") o.j2 = false;
                if (x == "--no-atmosphere") o.atmosphere = false;
                if (x == "--no-earth-rotation") o.earth_rotation = false;
            } else {
                throw std::invalid_argument("unknown ascent option: " + x);
            }
        }
        // Every scenario option is required: no value is taken from a built-in default.
        static const char* const kRequired[] = {
            "--payload", "--booster", "--ship", "--booster-tw", "--ship-tw", "--gmax", "--throttle-min", "--throttle-max",
            "--q-limit", "--diameter", "--cd-table", "--ground-ref-offset", "--latitude", "--altitude", "--inclination",
            "--pitchover-speed", "--separation-delay", "--separation-dv", "--staging-coast", "--min-clearance",
            "--ignition-max-q", "--max-ignition-wait", "--rtol", "--atol", "--sample", "--max-steps-per-second",
            "--tolerance-scale"};
        for (const char* r : kRequired) {
            if (!seen.count(r)) throw std::invalid_argument(std::string("missing required option ") + r);
        }
        const int modes = (steer ? 1 : 0) + (fixed_kick ? 1 : 0) + (seen.count("--kick-range") ? 1 : 0);
        if (modes != 1) throw std::invalid_argument("give exactly one of --steer, --kick, --kick-range");
        if (seen.count("--kick-range") && !seen.count("--kick-tol")) {
            throw std::invalid_argument("missing required option --kick-tol (with --kick-range)");
        }
        if (!o.full_model() && !test_model) {
            throw std::invalid_argument("model switches (--no-...) are for tests only: they need --test-model");
        }
        v.validate();
        m.validate();
        if (seen.count("--kick-range")) {
            o.validate();
        } else {
            as::Options check = o;  // the kick search values are not used: validate the rest
            check.kick_min = 1.0;
            check.kick_max = 2.0;
            check.kick_step = 1.0;
            check.kick_tol = 1.0;
            check.validate();
        }
    } catch (const std::invalid_argument& e) {
        return ascent_invalid(e.what());
    }

    as::Solution sol;
    bool solved = false;
    if (steer) {
        // Fly the given steering as it is: nothing solved; feasibility judged on the flight.
        sol.steering = *steer;
        sol.flight = as::fly(v, m, *steer, o, !log_file.empty());
        sol.ok = sol.flight.ok;
        if (sol.flight.ok) {
            sol.errors = as::orbit_errors(sol.flight.y_cutoff, m);
            sol.margin = as::margin(v, sol.flight.y_cutoff);
        } else {
            sol.error = sol.flight.error;
        }
    } else {
        if (fixed_kick) {
            as::Steering g = as::first_guess(v);
            g.kick_deg = *fixed_kick;
            sol = as::solve_for_kick(v, m, o, g);
        } else {
            sol = as::solve(v, m, o);
        }
        solved = sol.ok && !sol.candidates.empty() && (fixed_kick ? sol.candidates.front().converged : true);
        if (sol.ok) {
            const auto cands = sol.candidates;
            const auto warn = sol.warning;
            const int evals = sol.kick_evaluations;
            const auto err = sol.errors;
            const double mg = sol.margin;
            sol.flight = as::fly(v, m, sol.steering, o, !log_file.empty());  // again, with the log
            sol.candidates = cands;
            sol.warning = warn;
            sol.kick_evaluations = evals;
            sol.errors = err;
            sol.margin = mg;
        }
    }
    const auto rep = as::evaluate_gates(v, m, sol, sizing_losses, o);
    print_ascent(v, m, o, sol, solved, rep, scenario_sha, vehicle_sha);
    const auto& f = sol.flight;
    if (!log_file.empty()) {
        std::ofstream out(log_file);
        if (!out) throw std::runtime_error("cannot write " + log_file);
        out << "t_s,phase,altitude_m,speed_mps,air_speed_mps,fpa_deg,mass_kg,throttle,thrust_n,accel_g,q_pa,mach,isp_s\n";
        char line[512];
        for (const auto& r : f.log) {
            std::snprintf(line, sizeof line, "%.6f,%s,%.6f,%.6f,%.6f,%.9f,%.6f,%.9f,%.6f,%.9f,%.6f,%.9f,%.6f\n", r.t,
                          as::to_string(r.phase), r.altitude, r.speed, r.air_speed, r.fpa_deg, r.mass, r.throttle, r.thrust,
                          r.accel_g, r.dynamic_pressure, r.mach, r.isp);
            out << line;
        }
    }
    // Exit status: 0 only when a trajectory was flown to cutoff and every gate passed; 1 otherwise
    // (the JSON says which). The AV-3 allowance comparison is a finding, not part of the status.
    const bool gates_ok = rep.gates[0].pass && rep.gates[1].pass && rep.gates[2].pass;
    return f.ok && gates_ok ? 0 : 1;
}

// Entry options from "--ld X --beta X --rn X --gmax X --vacuum"; the remaining arguments are returned.
std::vector<std::string> entry_options(const std::vector<std::string>& in, en::Vehicle& v, en::Limits& l, en::Options& o) {
    std::vector<std::string> rest;
    for (std::size_t k = 0; k < in.size(); ++k) {
        const std::string& a = in[k];
        const bool has = k + 1 < in.size();
        if (a == "--ld" && has) {
            v.lift_to_drag = num(in[++k].c_str());
        } else if (a == "--beta" && has) {
            v.ballistic_coefficient = num(in[++k].c_str());
        } else if (a == "--rn" && has) {
            v.nose_radius = num(in[++k].c_str());
        } else if (a == "--gmax" && has) {
            l.max_g = num(in[++k].c_str());
        } else if (a == "--vacuum") {
            o.upper_air = en::UpperAir::Vacuum;
        } else {
            rest.push_back(a);
        }
    }
    return rest;
}

void print_result(const char* name, const en::Result& r) {
    std::printf("\"%s\": {\"outcome\": \"%s\", \"peak_g\": %.17g, \"peak_g_time\": %.17g, \"peak_heat_flux\": %.17g, "
                "\"heat_load\": %.17g, \"min_altitude\": %.17g, \"duration\": %.17g}",
                name, en::to_string(r.outcome), r.peak_g, r.peak_g_time, r.peak_heat_flux, r.heat_load, r.min_altitude,
                r.duration);
}

void print_corridor(const en::Corridor& c) {
    std::printf("\"corridor\": {\"ok\": %s, \"error\": \"%s\", \"steep_deg\": %.17g, \"shallow_deg\": %.17g, "
                "\"width_deg\": %.17g, \"has_skip_boundary\": %s, ",
                c.ok ? "true" : "false", c.error.c_str(), c.steep_deg, c.shallow_deg, c.width_deg(),
                c.has_skip_boundary ? "true" : "false");
    print_result("steep_edge", c.steep_edge);
    std::printf(", ");
    print_result("shallow_edge", c.shallow_edge);
    std::printf("}");
}

void print_vehicle(const en::Vehicle& v, const en::Limits& l, const en::Options& o) {
    std::printf("\"vehicle\": {\"lift_to_drag\": %.17g, \"ballistic_coefficient\": %.17g, \"nose_radius\": %.17g, "
                "\"max_g\": %.17g, \"upper_air\": \"%s\", \"label\": \"PLACEHOLDER (P15-02) until vehicle sizing (E3)\"}",
                v.lift_to_drag, v.ballistic_coefficient, v.nose_radius, l.max_g,
                o.upper_air == en::UpperAir::Vacuum ? "vacuum above 86 km" : "isothermal above 86 km");
}

void print_guided_fields(const en::GuidedResult& r) {
    std::printf("\"reached\": %s, \"outcome\": \"%s\", \"miss_m\": %.17g, \"downrange_miss_m\": %.17g, "
                "\"crossrange_miss_m\": %.17g, \"peak_g\": %.17g, \"peak_heat_flux\": %.17g, \"heat_load\": %.17g, "
                "\"reversals\": %d, \"predictions\": %d, \"density_estimate\": %.17g, \"duration\": %.17g",
                r.reached ? "true" : "false", en::to_string(r.outcome), r.miss, r.downrange_miss, r.crossrange_miss, r.peak_g,
                r.peak_heat_flux, r.heat_load, r.reversals, r.predictions, r.density_estimate, r.duration);
}

void print_guided(const en::GuidedResult& r) {
    std::printf("{\"guided\": {");
    print_guided_fields(r);
    std::printf(", \"final\": {");
    print_state(r.final_state);
    std::printf("}}}\n");
}

// Equatorial, eastward entry-interface state at 120 km with the given inertial speed.
State equatorial_entry(double speed) {
    return {{vtvl::orbit::earth::kRadius + 120e3, 0.0, 0.0}, {0.0, speed, 0.0}};
}

// Phase 19: booster return (3-DoF). Every option REQUIRED (no defaults; built by
// python/vtvl/recovery.py cpp_args from config/recovery/expansion_recovery.toml and the ascent).
//   vtvl_orbit recover --t0 S --state X Y Z VX VY VZ M (ECI, booster just after separation)
//       --booster DRY ISP_SL ISP_VAC --liftoff-thrust N --fractions BOOSTBACK LANDING ENTRY
//       --throttle MIN MAX --gmax G --turn-rate DEG_S --aero CD DIAMETER NOSE_RADIUS
//       --site LAT_DEG TOWER_E TOWER_N CATCH_H GATE_H --zone E N RADIUS --keepout RADIUS
//       --gate-tol HPOS VPOS HSPEED VSPEED --limits Q_PA HEAT_W_M2 ENTRY_INTERFACE_M
//       --guidance FLIP_DEG BOOSTBACK_TOL_M PLAN_THROTTLE IGNITION_GRID_S ABORT_MARGIN DT_S
//       --rtol X --atol X --max-steps-per-second N --boostback-vertical 0|1
//       --entry-steering TILT_DEG MISS_M RESERVE_UPDATE_S --environment DENSITY_SCALE WIND_E WIND_N CEILING_M
//       optional: --no-abort (ANALYSIS ONLY: no phase-gate aborts) --start-phase flip|coast|entry-burn|descent
//                 --downrange UPRANGE_M (P20: the site is the natural impact of --state; starts at coast)
//                 --downrange-site LAT_DEG LON_DEG ZONE_E ZONE_N (a given site and zone offset, site ENU) --commands FILE (segments, for replay)
template <std::size_t N>
void print_arr(const char* name, const std::array<double, N>& y) {
    std::printf("\"%s\": [", name);
    for (std::size_t i = 0; i < N; ++i) std::printf("%s%.17g", i ? ", " : "", y[i]);
    std::printf("]");
}

int recover_invalid(const std::string& msg) {
    std::fprintf(stderr, "vtvl_orbit recover: %s\n", msg.c_str());
    std::printf("{\"recovery\": {\"ok\": false, \"outcome\": \"INVALID_INPUT\", \"reason\": \"%s\"}}\n", json_escape(msg).c_str());
    return 1;
}

int run_recover(const std::vector<std::string>& a) {
    namespace rc = vtvl::orbit::recovery;
    rc::Booster b;
    rc::Site s;
    rc::GateTolerance tol;
    rc::Limits lim;
    rc::Guidance g;
    rc::Options o;
    double t0 = 0.0;
    rc::Y y0{};
    std::string commands_file;
    rc::Phase start = rc::Phase::Flip;
    bool start_given = false;
    double uprange = 0.0;  // > 0: downrange recovery (P20-01), the site computed from --state
    bool given_site = false;
    bool burned = false;     // P21-01
    bool site_only = false;  // print the computed site and stop (no flight)
    double replay6_dt = 0.0;   // > 0: Phase RB-a, replay the command record with the 6-DoF model (RB-08(a))
    std::string replay6_csv;
    vtvl::orbit::recovery6::Mode replay6_mode = vtvl::orbit::recovery6::Mode::Ideal;
    vtvl::orbit::recovery6::Body body6;
    vtvl::orbit::recovery6::Actuation act6;
    bool controlled6 = false;
    bool guided6 = false;
    vtvl::orbit::recovery6::Glide glide6;
    std::string guided6_csv;
    std::string glide6_log;
    std::string landing_plan_file;     // DC-3a stage 2 (S2-01)
    double plan_wp = 0.5, plan_zeta = 0.8;   // S2-02 (UNRESOLVED)
    bool plan_ideal = false;
    bool entry_aim = false;            // DC-3a stage 2c (S2c-01)
    double aim_tau = 3.0, aim_cap = 3.0;
    bool aero6_given = false;
    try {
        using Set = std::function<void(const std::vector<double>&)>;
        const std::map<std::string, std::pair<std::size_t, Set>> opts{
            {"--t0", {1, [&](const auto& x) { t0 = x[0]; }}},
            {"--state", {7, [&](const auto& x) { for (std::size_t i = 0; i < 7; ++i) y0[i] = x[i]; }}},
            {"--booster", {3, [&](const auto& x) { b.dry = x[0]; b.isp_sl = x[1]; b.isp_vac = x[2]; }}},
            {"--liftoff-thrust", {1, [&](const auto& x) { b.liftoff_rated_thrust = x[0]; }}},
            {"--fractions", {3, [&](const auto& x) { b.boostback_fraction = x[0]; b.landing_fraction = x[1]; b.entry_fraction = x[2]; }}},
            {"--throttle", {2, [&](const auto& x) { b.throttle_min = x[0]; b.throttle_max = x[1]; }}},
            {"--gmax", {1, [&](const auto& x) { b.max_accel_g = x[0]; }}},
            {"--turn-rate", {1, [&](const auto& x) { b.turn_rate_deg = x[0]; }}},
            {"--aero", {3, [&](const auto& x) { b.cd = x[0]; b.diameter = x[1]; b.nose_radius = x[2]; }}},
            {"--site", {5, [&](const auto& x) { s.pad_latitude_deg = x[0]; s.tower_e = x[1]; s.tower_n = x[2]; s.catch_height = x[3]; s.gate_height = x[4]; }}},
            {"--zone", {3, [&](const auto& x) { s.zone_e = x[0]; s.zone_n = x[1]; s.zone_radius = x[2]; }}},
            {"--keepout", {1, [&](const auto& x) { s.keepout_radius = x[0]; }}},
            {"--gate-tol", {4, [&](const auto& x) { tol = {x[0], x[1], x[2], x[3]}; }}},
            {"--limits", {3, [&](const auto& x) { lim = {x[0], x[1], x[2]}; }}},
            {"--guidance", {6, [&](const auto& x) { g.flip_tolerance_deg = x[0]; g.boostback_tolerance = x[1]; g.landing_plan_throttle = x[2]; g.ignition_grid = x[3]; g.abort_margin = x[4]; g.dt = x[5]; }}},
            {"--rtol", {1, [&](const auto& x) { o.rtol = x[0]; }}},
            {"--atol", {1, [&](const auto& x) { o.atol = x[0]; }}},
            {"--max-steps-per-second", {1, [&](const auto& x) { o.max_steps_per_second = x[0]; }}},
            {"--entry-steering", {3, [&](const auto& x) {
                 g.entry_tilt_max_deg = x[0];
                 g.entry_miss_tolerance = x[1];
                 g.reserve_update = x[2];
             }}},
            {"--environment", {4, [&](const auto& x) {
                 o.env.density_scale = x[0];
                 o.env.wind_east = x[1];
                 o.env.wind_north = x[2];
                 o.env.wind_ceiling = x[3];
             }}},
            {"--boostback-vertical", {1, [&](const auto& x) {
                 if (x[0] != 0.0 && x[0] != 1.0) throw std::invalid_argument("--boostback-vertical must be 0 or 1");
                 g.boostback_vertical = x[0] == 1.0;
             }}},
        };
        std::set<std::string> seen;
        for (std::size_t k = 0; k < a.size(); ++k) {
            const std::string& x = a[k];
            if (!seen.insert(x).second) throw std::invalid_argument("option given twice: " + x);
            if (x == "--no-abort") {
                o.abort_enabled = false;
            } else if (x == "--downrange") {
                if (k + 1 >= a.size()) throw std::invalid_argument("missing value after --downrange");
                uprange = num(a[++k].c_str());
                if (!(uprange > 0.0) || !std::isfinite(uprange)) throw std::invalid_argument("--downrange: the uprange distance must be > 0");
            } else if (x == "--downrange-burned") {  // P21-01: the site is the nominal burned impact of --state
                if (k + 1 >= a.size()) throw std::invalid_argument("missing value after --downrange-burned");
                uprange = num(a[++k].c_str());
                if (!(uprange > 0.0) || !std::isfinite(uprange)) throw std::invalid_argument("--downrange-burned: the uprange distance must be > 0");
                burned = true;
            } else if (x == "--site-only") {
                site_only = true;
            } else if (x == "--replay6") {
                if (k + 1 >= a.size()) throw std::invalid_argument("missing value after --replay6");
                replay6_dt = num(a[++k].c_str());
                if (!(replay6_dt > 0.0) || !std::isfinite(replay6_dt)) throw std::invalid_argument("--replay6: the step must be > 0");
            } else if (x == "--replay6-mode") {
                if (k + 1 >= a.size()) throw std::invalid_argument("missing value after --replay6-mode");
                const std::string v = a[++k];
                controlled6 = v == "controlled";
                replay6_mode = v == "ideal" ? vtvl::orbit::recovery6::Mode::Ideal
                               : v == "free" || v == "controlled" ? vtvl::orbit::recovery6::Mode::Free
                                                                  : throw std::invalid_argument("--replay6-mode: ideal|free|controlled");
            } else if (x == "--guided6") {   // Phase RB-c: the guided 6-DoF return (closed loop, glide)
                guided6 = true;
            } else if (x == "--glide6-original") {   // RB-c's glide as approved before G-A1/G-A2 (2026-12-06): both off;
                glide6.body_force_predictor = false;   //   a later --glide6-body-force or --control6-aero-ff turns one on
                glide6.aero_feedforward = false;
            } else if (x == "--control6-aero-ff") {   // G-A2 (the default of the guided flight): cancel the modelled aero moment
                act6.aero_feedforward = true;
            } else if (x == "--glide6-body-force") {   // G-A1 (the default): the predictor uses the 6-DoF force law
                glide6.body_force_predictor = true;
            } else if (x == "--glide6-log") {   // DC-3 glide study (diagnostic): one CSV row per glide update
                if (k + 1 >= a.size()) throw std::invalid_argument("missing value after --glide6-log");
                glide6_log = a[++k];
                glide6.log = true;
            } else if (x == "--guided6-csv") {
                if (k + 1 >= a.size()) throw std::invalid_argument("missing value after --guided6-csv");
                guided6_csv = a[++k];
            } else if (x == "--landing-plan") {   // DC-3a stage 2: FILE (t,x,y,z,vx,vy,vz,m,Fx,Fy,Fz)
                if (k + 1 >= a.size()) throw std::invalid_argument("missing value after --landing-plan");
                landing_plan_file = a[++k];
            } else if (x == "--landing-plan-gains") {   // WP_RAD_S ZETA (S2-02 placeholders)
                if (k + 2 >= a.size()) throw std::invalid_argument("missing values after --landing-plan-gains");
                plan_wp = num(a[k + 1].c_str());
                plan_zeta = num(a[k + 2].c_str());
                k += 2;
            } else if (x == "--entry-aim") {   // DC-3a stage 2c: aim the entry burn [TAU_S CAP_DEG]
                entry_aim = true;
                if (k + 2 < a.size() && a[k + 1].rfind("--", 0) != 0) {
                    aim_tau = num(a[k + 1].c_str());
                    aim_cap = num(a[k + 2].c_str());
                    k += 2;
                }
            } else if (x == "--landing-plan-ideal") {   // S2-06 (c)/(d): the plan alone, attitude = command
                plan_ideal = true;
            } else if (x == "--no-glide6") {
                glide6.enabled = false;
            } else if (x == "--glide6") {   // ALPHA_MAX_DEG TRIM_FRACTION UPDATE_S (RB-c-1 placeholders)
                if (k + 3 >= a.size()) throw std::invalid_argument("missing values after --glide6");
                glide6.alpha_max_deg = num(a[k + 1].c_str());
                glide6.trim_fraction = num(a[k + 2].c_str());
                glide6.update_s = num(a[k + 3].c_str());
                k += 3;
            } else if (x == "--replay6-csv") {
                if (k + 1 >= a.size()) throw std::invalid_argument("missing value after --replay6-csv");
                replay6_csv = a[++k];
            } else if (x == "--body6") {   // LENGTH_M X_CG_DRY_M PROPELLANT_DENSITY (RB-02 placeholders)
                if (k + 3 >= a.size()) throw std::invalid_argument("missing values after --body6");
                body6.length = num(a[k + 1].c_str());
                body6.x_cg_dry = num(a[k + 2].c_str());
                body6.propellant_density = num(a[k + 3].c_str());
                k += 3;
            } else if (x == "--control6") {   // PERIOD_S WN ZETA RCS_TORQUE_MAX (RB-07 placeholders)
                if (k + 4 >= a.size()) throw std::invalid_argument("missing values after --control6");
                act6.control_period = num(a[k + 1].c_str());
                act6.wn = num(a[k + 2].c_str());
                act6.zeta = num(a[k + 3].c_str());
                act6.rcs_torque_max = num(a[k + 4].c_str());
                k += 4;
            } else if (x == "--gimbal6") {   // LIMIT_DEG RATE_DEG_S TAU_S (RB-05)
                if (k + 3 >= a.size()) throw std::invalid_argument("missing values after --gimbal6");
                act6.gimbal_limit_deg = num(a[k + 1].c_str());
                act6.gimbal_rate_deg_s = num(a[k + 2].c_str());
                act6.gimbal_tau = num(a[k + 3].c_str());
                k += 3;
            } else if (x == "--fins6") {   // AREA CN_DELTA X_FIN LIMIT_DEG RATE_DEG_S TAU_S HINGE_ARM (RB-04)
                if (k + 7 >= a.size()) throw std::invalid_argument("missing values after --fins6");
                act6.fin_area = num(a[k + 1].c_str());
                act6.fin_cn_delta = num(a[k + 2].c_str());
                act6.fin_x = num(a[k + 3].c_str());
                act6.fin_limit_deg = num(a[k + 4].c_str());
                act6.fin_rate_deg_s = num(a[k + 5].c_str());
                act6.fin_tau = num(a[k + 6].c_str());
                act6.fin_hinge_arm = num(a[k + 7].c_str());
                k += 7;
            } else if (x == "--aero6") {   // CA CN_ALPHA X_CP (RB-03 placeholders, constant in Mach)
                if (k + 3 >= a.size()) throw std::invalid_argument("missing values after --aero6");
                body6.ca = {{0.0}, {num(a[k + 1].c_str())}};
                body6.cn_alpha = {{0.0}, {num(a[k + 2].c_str())}};
                body6.x_cp = {{0.0}, {num(a[k + 3].c_str())}};
                k += 3;
                aero6_given = true;
            } else if (x == "--downrange-site") {  // a given site (dispersions: the NOMINAL site)
                if (k + 4 >= a.size()) throw std::invalid_argument("missing values after --downrange-site");
                s.site_lat_deg = num(a[k + 1].c_str());
                s.site_lon_deg = num(a[k + 2].c_str());
                s.zone_e = num(a[k + 3].c_str());
                s.zone_n = num(a[k + 4].c_str());
                k += 4;
                given_site = true;
            } else if (x == "--start-phase") {
                start_given = true;
                if (k + 1 >= a.size()) throw std::invalid_argument("missing value after --start-phase");
                const std::string v = a[++k];
                start = v == "flip" ? rc::Phase::Flip : v == "coast" ? rc::Phase::Coast : v == "entry-burn" ? rc::Phase::EntryBurn
                        : v == "descent" ? rc::Phase::Descent : throw std::invalid_argument("--start-phase: flip|coast|entry-burn|descent");
            } else if (x == "--commands") {
                if (k + 1 >= a.size()) throw std::invalid_argument("missing value after --commands");
                commands_file = a[++k];
            } else if (const auto it = opts.find(x); it != opts.end()) {
                const std::size_t n = it->second.first;
                if (k + n >= a.size()) throw std::invalid_argument("missing values after " + x);
                std::vector<double> v;
                for (std::size_t i = 1; i <= n; ++i) v.push_back(num(a[k + i].c_str()));
                for (const double d : v) {
                    if (!std::isfinite(d)) throw std::invalid_argument("non-finite value after " + x);
                }
                it->second.second(v);
                k += n;
            } else {
                throw std::invalid_argument("unknown option: " + x);
            }
        }
        for (const auto& [name, spec] : opts) {
            if (!seen.count(name)) throw std::invalid_argument("missing required option " + name);
        }
        if (y0[6] < b.dry) throw std::invalid_argument("--state mass is below the booster dry mass");
        if (!(g.dt > 0.0 && g.ignition_grid > 0.0 && g.landing_plan_throttle > 0.0 && g.landing_plan_throttle <= 1.0 &&
              g.flip_tolerance_deg > 0.0 && g.boostback_tolerance > 0.0 && g.abort_margin > 0.0 && g.abort_margin <= 1.0)) {
            throw std::invalid_argument("--guidance values out of range");
        }
        if (!(tol.horizontal_position > 0.0 && tol.vertical_position > 0.0 && tol.horizontal_speed > 0.0 && tol.vertical_speed > 0.0)) {
            throw std::invalid_argument("--gate-tol values must be > 0");
        }
        if (!(lim.q_limit > 0.0 && lim.heat_limit > 0.0 && lim.entry_interface > 0.0)) throw std::invalid_argument("--limits must be > 0");
        if (!(o.rtol > 0.0 && o.atol > 0.0 && o.max_steps_per_second >= 1.0)) throw std::invalid_argument("bad numerical settings");
        if (!(g.entry_tilt_max_deg >= 0.0 && g.entry_tilt_max_deg < 90.0 && g.entry_miss_tolerance > 0.0 && g.reserve_update > 0.0)) {
            throw std::invalid_argument("--entry-steering: need 0 <= tilt < 90 deg, miss tolerance > 0, reserve update > 0");
        }
        if (!(o.env.density_scale > 0.0 && o.env.wind_ceiling >= 0.0)) {
            throw std::invalid_argument("--environment: need density scale > 0 and ceiling >= 0");
        }
        b.validate();
        if (!aero6_given) body6.ca = {{0.0}, {b.cd}};   // RB-08(a): the 3-DoF drag coefficient
        if (replay6_dt > 0.0) body6.validate(0.5 * b.diameter);
        if (replay6_dt > 0.0 && controlled6) act6.validate();
        if (guided6) {
            body6.validate(0.5 * b.diameter);
            act6.validate();
            glide6.validate();
            if (replay6_dt > 0.0) throw std::invalid_argument("give --guided6 or --replay6, not both");
        }
        if (!landing_plan_file.empty() && !guided6) throw std::invalid_argument("--landing-plan needs --guided6");
        if (entry_aim && !guided6) throw std::invalid_argument("--entry-aim needs --guided6");
        if ((plan_ideal) && landing_plan_file.empty()) throw std::invalid_argument("--landing-plan-ideal needs --landing-plan");
        if (uprange > 0.0 && given_site) throw std::invalid_argument("give --downrange or --downrange-site, not both");
        if (uprange > 0.0 || given_site) {
            if (!start_given) start = rc::Phase::Coast;  // no boostback downrange (P20-02)
        }
        if (uprange <= 0.0) s.validate();
    } catch (const std::exception& e) {
        return recover_invalid(e.what());
    }
    rc::Result r;
    rc::DownrangeSite dr;
    try {
        if (uprange > 0.0) {
            dr = burned ? rc::burned_site(b, s, uprange, lim, g, o, t0, y0) : rc::downrange_site(b, s, uprange, o, t0, y0);
            s = dr.site;
        }
        if (site_only) {
            if (!(uprange > 0.0)) throw std::invalid_argument("--site-only needs --downrange or --downrange-burned");
            r.t_end = t0;
            r.y_end = y0;
        }
        if (guided6 && !site_only) {   // Phase RB-c
            namespace r6 = vtvl::orbit::recovery6;
            const bool launch_site = !(uprange > 0.0 || given_site);
            r6::LandingPlan plan;
            if (!landing_plan_file.empty()) {
                plan = r6::read_landing_plan(landing_plan_file);
                plan.wp = plan_wp;
                plan.zeta = plan_zeta;
                plan.validate();
            }
            if (plan_ideal) {   // DC-3a S2-06 (c)/(d): from the plan's first state, attitude = command
                rc::Y yp{plan.r[0].x, plan.r[0].y, plan.r[0].z, plan.v[0].x, plan.v[0].y, plan.v[0].z, plan.m[0], 0.0};
                const auto pf = r6::fly_plan_ideal(b, body6, o.env, s, tol, plan, yp, act6.control_period);
                std::printf("{\"recovery\": {\"ok\": true, \"plan_ideal\": true, \"t_end\": %.17g, ", pf.t_end);
                print_arr("x_end", pf.x_end);
                std::printf(",\n \"max_position_error\": %.17g, \"max_velocity_error\": %.17g, \"gate\": [", pf.max_position_error,
                            pf.max_velocity_error);
                for (std::size_t i = 0; i < pf.gate.size(); ++i) {
                    const auto& gc = pf.gate[i];
                    std::printf("%s{\"name\": \"%s\", \"value\": %.17g, \"limit\": %.17g, \"pass\": %s}", i ? ", " : "",
                                gc.name.c_str(), gc.value, gc.limit, gc.pass ? "true" : "false");
                }
                std::printf("]}}\n");
                return 0;
            }
            r6::EntryAim aim;
            aim.tau_s = aim_tau;
            aim.cap_deg = aim_cap;
            const auto gr = r6::fly_guided(b, body6, act6, glide6, s, tol, lim, g, o, t0, y0, launch_site,
                                           plan.empty() ? nullptr : &plan, entry_aim ? &aim : nullptr);
            const auto& c = gr.control;
            std::printf("{\"recovery\": {\"ok\": true, \"guided6\": true, \"outcome\": \"%s\", \"reason\": \"%s\", \"feasible\": %s, "
                        "\"site\": \"%s\", \"entry_status\": \"%s\", \"t_end\": %.17g, ",
                        rc::to_string(gr.outcome), json_escape(gr.reason).c_str(), gr.feasible() ? "true" : "false",
                        launch_site ? "launch" : "downrange", gr.entry_status.c_str(), gr.t_end);
            print_arr("x_end", gr.x_end);
            std::printf(",\n \"propellant\": {\"start_kg\": %.17g, \"left_kg\": %.17g, \"entry_kg\": %.17g},\n", gr.propellant_start,
                        gr.propellant_left, gr.entry_propellant);
            std::printf(" \"flown\": {\"peak_q\": %.17g, \"q_limit\": %.17g, \"peak_heat\": %.17g, \"heat_limit\": %.17g},\n",
                        gr.peak_q, lim.q_limit, gr.peak_heat, lim.heat_limit);
            std::printf(" \"glide\": {\"enabled\": %s, \"start\": %.17g, \"landing_ignition\": %.17g, \"max_alpha_cmd_deg\": %.17g, "
                        "\"alpha_cap_min_deg\": %.17g, \"miss_at_ignition_m\": %.17g, \"impact_distance_m\": %.17g, \"planner_calls\": %ld, \"body_force_predictor\": %s, \"aero_feedforward\": %s},\n",
                        glide6.enabled ? "true" : "false", gr.glide_start, gr.landing_ignition, gr.max_alpha_cmd_deg, gr.alpha_cap_min_deg,
                        gr.miss_at_ignition_m, gr.impact_distance_m, gr.planner_calls, glide6.body_force_predictor ? "true" : "false",
                        (glide6.aero_feedforward || act6.aero_feedforward) ? "true" : "false");
            std::printf(" \"gate\": [");
            for (std::size_t i = 0; i < gr.gate.size(); ++i) {
                const auto& gc = gr.gate[i];
                std::printf("%s{\"name\": \"%s\", \"value\": %.17g, \"limit\": %.17g, \"margin\": %.17g, \"pass\": %s}", i ? ", " : "",
                            gc.name.c_str(), gc.value, gc.limit, gc.margin, gc.pass ? "true" : "false");
            }
            std::printf("],\n \"control\": {\"max_error_deg\": %.17g, \"rms_error_deg\": %.17g, \"max_gimbal_deg\": %.17g, "
                        "\"max_fin_deg\": %.17g, \"max_fin_hinge_nm\": %.17g, \"max_rcs_nm\": %.17g, \"gimbal_saturated_s\": %.17g, "
                        "\"fin_saturated_s\": %.17g, \"rcs_saturated_s\": %.17g, \"control_steps\": %ld},\n",
                        c.max_error_deg, c.rms_error_deg, c.max_gimbal_deg, c.max_fin_deg, c.max_fin_hinge_nm, c.max_rcs_nm,
                        c.gimbal_saturated_s, c.fin_saturated_s, c.rcs_saturated_s, c.control_steps);
            if (gr.entry_aim_used) {
                std::printf(" \"entry_aim\": {\"tau_s\": %.17g, \"cap_deg\": %.17g, \"max_tilt_deg\": %.17g, "
                            "\"miss_start_m\": %.17g, \"miss_end_m\": %.17g},\n",
                            aim.tau_s, aim.cap_deg, gr.entry_aim_max_tilt_deg, gr.entry_miss_start_m, gr.entry_miss_end_m);
            }
            if (gr.plan_used) {
                std::printf(" \"landing_plan\": {\"file\": \"%s\", \"wp\": %.17g, \"zeta\": %.17g, \"start_position_error_m\": %.17g, "
                            "\"start_velocity_error_mps\": %.17g, \"max_position_error_m\": %.17g, \"max_velocity_error_mps\": %.17g, "
                            "\"cone_limited_s\": %.17g, \"max_turn_cmd_deg_s\": %.17g},\n",
                            json_escape(landing_plan_file).c_str(), plan.wp, plan.zeta, gr.plan_start_position_error,
                            gr.plan_start_velocity_error, gr.plan_max_position_error, gr.plan_max_velocity_error,
                            gr.plan_cone_limited_s, gr.plan_max_turn_cmd_deg_s);
            }
            std::printf(" \"labels\": {\"model\": \"RB-c: 6-DoF booster, placeholder aerodynamics, actuators and glide values (UNRESOLVED)\", "
                        "\"capture\": \"reaching the approach gate is NOT tower capture\"}}}\n");
            if (!glide6_log.empty()) {
                std::ofstream f(glide6_log);
                f << "t,h_m,v_air_mps,qbar_pa,cap_deg,alpha_flown_deg,ad_deg,ac_deg,miss_e_m,miss_n_m,miss_e_new_m,miss_n_new_m\n";
                char line[512];
                for (const auto& u : gr.glide_log) {
                    std::snprintf(line, sizeof line, "%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g,%.10g\n", u.t, u.h,
                                  u.v_air, u.qbar, u.cap_deg, u.alpha_flown_deg, u.ad_deg, u.ac_deg, u.miss_e, u.miss_n, u.miss_e_new,
                                  u.miss_n_new);
                    f << line;
                }
            }
            if (!guided6_csv.empty()) {
                std::ofstream f(guided6_csv);
                f << "t,x,y,z,vx,vy,vz,qw,qx,qy,qz,wx,wy,wz,m,dv\n";
                char line[64];
                for (const auto& smp : gr.samples) {
                    std::snprintf(line, sizeof line, "%.17g", smp.t);
                    f << line;
                    for (const double v : smp.x) {
                        std::snprintf(line, sizeof line, ",%.17g", v);
                        f << line;
                    }
                    f << "\n";
                }
            }
            return 0;
        }
        if (!site_only) r = rc::fly_return(b, s, tol, lim, g, o, t0, y0, !commands_file.empty() || replay6_dt > 0.0, start);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "vtvl_orbit recover: %s\n", e.what());
        std::printf("{\"recovery\": {\"ok\": false, \"outcome\": \"INTEGRATION_FAILED\", \"reason\": \"%s\", "
                    "\"numerical\": {\"integrator\": \"DOP853\", \"rtol\": %.17g, \"atol\": %.17g, \"max_steps_per_second\": %.17g, "
                    "\"event_location\": \"bisection on re-integration\", \"event_location_tolerance_s\": %.17g}}}\n",
                    json_escape(e.what()).c_str(), o.rtol, o.atol, o.max_steps_per_second, rc::kEventLocationTolerance);
        return 2;
    }
    if (!commands_file.empty() && site_only) r.commands = dr.commands;  // the nominal burned-site flight
    if (!commands_file.empty()) {
        std::ofstream f(commands_file);
        f << "t,t_end,phase,ux,uy,uz,fraction,accel_cmd\n";
        char line[400];
        for (const auto& c : r.commands) {
            std::snprintf(line, sizeof line, "%.17g,%.17g,%s,%.17g,%.17g,%.17g,%.17g,%.17g\n", c.t, c.t_end, rc::to_string(c.phase),
                          c.u.x, c.u.y, c.u.z, c.fraction, std::isinf(c.accel_cmd) ? -1.0 : c.accel_cmd);
            f << line;
        }
    }
    const auto num_or_null = [](double x) {
        char buf[64];
        if (!std::isfinite(x)) return std::string("null");
        std::snprintf(buf, sizeof buf, "%.17g", x);
        return std::string(buf);
    };
    const auto impact = [&](const char* name, const rc::Impact& i) {
        std::printf("\"%s\": {\"found\": %s, \"t\": %s, \"pad_e\": %s, \"pad_n\": %s, \"zone_distance\": %s, "
                    "\"tower_distance\": %s, \"peak_q\": %s, \"peak_heat\": %s, \"min_tower_distance\": %s}",
                    name, i.found ? "true" : "false", num_or_null(i.t).c_str(), num_or_null(i.pad_e).c_str(),
                    num_or_null(i.pad_n).c_str(), num_or_null(i.zone_distance).c_str(), num_or_null(i.tower_distance).c_str(),
                    num_or_null(i.peak_q).c_str(), num_or_null(i.peak_heat).c_str(), num_or_null(i.min_tower_distance).c_str());
    };
    const double g_surface = vtvl::orbit::earth::kMu / (vtvl::orbit::earth::kRadius * vtvl::orbit::earth::kRadius);
    const double f_land_sl = b.mdot(b.landing_fraction) * rc::kG0 * b.isp_sl;
    std::printf("{\"recovery\": {\"ok\": true, \"outcome\": \"%s\", \"reason\": \"%s\",\n", rc::to_string(r.outcome),
                json_escape(r.reason).c_str());
    std::printf(" \"labels\": {\"geometry\": \"HYPOTHETICAL test geometry, UNRESOLVED (S-08)\", "
                "\"gate\": \"approach gate only - NOT tower capture\", \"analysis_only\": %s},\n",
                r.analysis_only ? "\"--no-abort: phase-gate predictions and aborts OFF - analysis, not a verdict\"" : "null");
    // E4-A1-G1: the effective solver settings of this run.
    std::printf(" \"numerical\": {\"integrator\": \"DOP853\", \"rtol\": %.17g, \"atol\": %.17g, "
                "\"max_steps_per_second\": %.17g, \"event_location\": \"bisection on re-integration\", "
                "\"event_location_tolerance_s\": %.17g},\n",
                o.rtol, o.atol, o.max_steps_per_second, rc::kEventLocationTolerance);
    std::printf(" \"thrust\": {\"liftoff_rated_n\": %.17g, \"boostback_max_sl_n\": %.17g, \"landing_max_sl_n\": %.17g, "
                "\"landing_min_sl_n\": %.17g, \"landing_tw_at_dry_mass_sl\": %.17g, \"landing_tw_at_ignition\": %.17g},\n",
                b.liftoff_rated_thrust, b.mdot(b.boostback_fraction) * rc::kG0 * b.isp_sl * b.throttle_max,
                f_land_sl * b.throttle_max, f_land_sl * b.throttle_min, f_land_sl * b.throttle_max / (b.dry * g_surface),
                r.min_landing_tw);
    std::printf(" \"abort\": {\"aborted\": %s, \"phase\": \"%s\", \"t\": %.17g, ", r.abort_phase != rc::Phase::Done ? "true" : "false",
                rc::to_string(r.abort_phase), r.abort_time);
    print_arr("state", r.abort_state);
    std::printf("},\n \"propellant\": {\"start_kg\": %.17g, \"left_kg\": %.17g, \"used_kg\": %.17g},\n", r.propellant_start,
                r.propellant_left, r.propellant_start - r.propellant_left);
    std::printf(" \"burns\": [");
    for (std::size_t i = 0; i < r.burns.size(); ++i) {
        const auto& u = r.burns[i];
        std::printf("%s{\"name\": \"%s\", \"t_start\": %.17g, \"t_end\": %.17g, \"propellant_kg\": %.17g, \"ideal_dv\": %.17g}",
                    i ? ", " : "", u.name.c_str(), u.t_start, u.t_end, u.propellant, u.ideal_dv);
    }
    std::printf("],\n \"gate\": [");
    for (std::size_t i = 0; i < r.gate.size(); ++i) {
        const auto& c = r.gate[i];
        std::printf("%s{\"name\": \"%s\", \"value\": %.17g, \"limit\": %.17g, \"margin\": %.17g, \"pass\": %s}", i ? ", " : "",
                    json_escape(c.name).c_str(), c.value, c.limit, c.margin, c.pass ? "true" : "false");
    }
    std::printf("],\n ");
    impact("impact", r.impact);
    std::printf(",\n ");
    impact("boostback_prediction", r.boostback_prediction);
    {
        const auto& p = r.predicted;
        std::printf(",\n \"predicted\": {\"evaluated\": %s, \"from\": \"%s\", \"t\": %.17g, \"outcome\": \"%s\", \"reason\": \"%s\", "
                    "\"propellant_used_kg\": %.17g, \"propellant_left_kg\": %.17g, \"min_landing_tw\": %.17g, \"peak_q\": %.17g, "
                    "\"peak_heat\": %.17g, \"burns\": [",
                    p.evaluated ? "true" : "false", rc::to_string(p.from), p.t, rc::to_string(p.outcome), json_escape(p.reason).c_str(),
                    p.propellant_used, p.propellant_left, p.min_landing_tw, p.peak_q, p.peak_heat);
        for (std::size_t i = 0; i < p.burns.size(); ++i) {
            const auto& u = p.burns[i];
            std::printf("%s{\"name\": \"%s\", \"t_start\": %.17g, \"t_end\": %.17g, \"propellant_kg\": %.17g, \"ideal_dv\": %.17g}",
                        i ? ", " : "", u.name.c_str(), u.t_start, u.t_end, u.propellant, u.ideal_dv);
        }
        std::printf("], \"gate\": [");
        for (std::size_t i = 0; i < p.gate.size(); ++i) {
            const auto& g2 = p.gate[i];
            std::printf("%s{\"name\": \"%s\", \"value\": %.17g, \"limit\": %.17g, \"margin\": %.17g, \"pass\": %s}", i ? ", " : "",
                        json_escape(g2.name).c_str(), g2.value, g2.limit, g2.margin, g2.pass ? "true" : "false");
        }
        std::printf("]}");
    }
    std::printf(",\n \"limits\": {\"q_limit\": %.17g, \"q_margin\": %.17g, \"heat_limit\": %.17g, \"heat_margin\": %.17g, "
                "\"keepout_radius\": %.17g, \"keepout_margin\": %s, \"keepout_applies\": %s}",
                lim.q_limit, lim.q_limit - r.peak_q, lim.heat_limit, lim.heat_limit - r.peak_heat, s.keepout_radius,
                num_or_null(r.min_tower_distance - s.keepout_radius).c_str(), r.abort_phase != rc::Phase::Done ? "true" : "false");
    std::printf(",\n \"flown\": {\"peak_q\": %s, \"peak_heat\": %s, \"min_tower_distance\": %s},", num_or_null(r.peak_q).c_str(),
                num_or_null(r.peak_heat).c_str(), num_or_null(r.min_tower_distance).c_str());
    std::printf("\n \"landing_ignition\": %.17g, \"landing_time_to_go\": %.17g, \"t_end\": %.17g, \"steps\": %ld,\n ",
                r.landing_ignition, r.landing_time_to_go, r.t_end, r.steps);
    print_arr("y_end", r.y_end);
    {
        const auto& e = r.entry;
        std::printf(",\n \"entry\": {\"status\": \"%s\", \"reason\": \"%s\", \"t_start\": %.17g, \"t_end\": %.17g, "
                    "\"max_tilt_deg\": %.17g, \"max_tilt_cmd_deg\": %.17g, \"miss_start\": %s, \"miss_end\": %s, \"peak_q_end\": %.17g, \"peak_heat_end\": %.17g, "
                    "\"propellant_used_kg\": %.17g, \"reserve_end_kg\": %s, \"landing_feasible_end\": %s, \"tilt_limit_deg\": %.17g, "
                    "\"miss_tolerance\": %.17g}",
                    e.status.c_str(), json_escape(e.reason).c_str(), e.t_start, e.t_end, e.max_tilt_deg, e.max_tilt_cmd_deg, num_or_null(e.miss_start).c_str(),
                    num_or_null(e.miss_end).c_str(), e.peak_q_end, e.peak_heat_end, e.propellant_used, num_or_null(e.reserve_end).c_str(),
                    e.landing_feasible_end ? "true" : "false", g.entry_tilt_max_deg, g.entry_miss_tolerance);
        std::printf(",\n \"environment\": {\"density_scale\": %.17g, \"wind_east\": %.17g, \"wind_north\": %.17g, \"wind_ceiling\": %.17g}",
                    o.env.density_scale, o.env.wind_east, o.env.wind_north, o.env.wind_ceiling);
        if (uprange > 0.0 || given_site) {
            if (given_site) dr.natural.t = std::numeric_limits<double>::quiet_NaN();
            const rc::Frames f = rc::make_frames(s);
            const auto z = rc::pad_enu(f, f.zone);
            const auto si = rc::pad_enu(f, f.tower);
            // Distance from the natural impact to where the flight ended (the gate, or an impact).
            const auto end_ecef = rc::eci_to_ecef({r.y_end[0], r.y_end[1], r.y_end[2]}, r.t_end);
            const auto dn = end_ecef - f.tower;
            const double end_from_site = site_only ? std::numeric_limits<double>::quiet_NaN() : std::hypot(dot(dn, f.te), dot(dn, f.tn));
            std::printf(",\n \"downrange\": {\"label\": \"HYPOTHETICAL computed simulation target - not a real-world or validated landing site\", "
                        "\"site_lat_deg\": %.17g, \"site_lon_deg\": %.17g, \"site_pad_e\": %.17g, \"site_pad_n\": %.17g, "
                        "\"natural_impact_t\": %s, \"track_azimuth_deg\": %.17g, \"uprange_m\": %.17g, \"zone_pad_e\": %.17g, "
                        "\"zone_pad_n\": %.17g, \"zone_site_e\": %.17g, \"zone_site_n\": %.17g, \"end_from_site_m\": %s, "
                        "\"definition\": \"%s\"",
                        s.site_lat_deg, s.site_lon_deg, si.x, si.y, num_or_null(dr.natural.t).c_str(), dr.track_azimuth_deg, uprange, z.x, z.y, s.zone_e,
                        s.zone_n, num_or_null(end_from_site).c_str(), dr.burned ? "P21-01 nominal burned-trajectory impact (computed reference; NOT a validated safe landing location)"
                                                           : given_site ? "given site" : "P20-01 natural (no-burn) impact");
            if (dr.burned) {
                const auto nat = rc::pad_enu(rc::make_frames(rc::Site{}), dr.natural_impact.ecef);
                std::printf(", \"burned\": {\"entry_status\": \"%s\", \"entry_propellant_kg\": %.17g, \"entry_peak_q_end\": %.17g, "
                            "\"entry_peak_heat_end\": %.17g, \"limits_met\": %s, \"natural_pad_e\": %.17g, \"natural_pad_n\": %.17g, "
                            "\"from_natural_m\": %.17g, \"from_natural_azimuth_deg\": %.17g, \"site_impact_t\": %.17g}",
                            dr.entry_status.c_str(), dr.entry_propellant, dr.entry_peak_q, dr.entry_peak_heat,
                            dr.entry_status == "COMPLETE" || dr.entry_status == "NOT_NEEDED" ? "true" : "false", nat.x, nat.y,
                            dr.from_natural_m, dr.from_natural_azimuth_deg, dr.natural.t);
            }
            std::printf("}");
        }
    }
    if (replay6_dt > 0.0 && !site_only) {   // Phase RB-a, RB-08(a): the 6-DoF model replays the command record
        namespace r6 = vtvl::orbit::recovery6;
        try {
            r6::ControlStats cs;
            r6::Replay rp;
            if (controlled6) {
                auto cr = r6::replay_controlled(b, body6, act6, o.env, r.commands, t0, y0);
                rp = std::move(cr.replay);
                cs = cr.stats;
            } else {
                rp = r6::replay(b, body6, o.env, r.commands, t0, y0, replay6_dt, replay6_mode);
            }
            const auto& xe = rp.samples.back().x;
            const double d_pos = std::hypot(xe[0] - r.y_end[0], xe[1] - r.y_end[1], xe[2] - r.y_end[2]);
            const double d_vel = std::hypot(xe[3] - r.y_end[3], xe[4] - r.y_end[4], xe[5] - r.y_end[5]);
            const auto mp = r6::mass_properties(b, body6, xe[13]);
            std::printf(",\n \"replay6\": {\"mode\": \"%s\", \"integrator\": \"RK4 fixed step\", \"dt_max\": %.17g, \"steps\": %ld, "
                        "\"segments\": %zu, \"t_end\": %.17g, ",
                        controlled6 ? "controlled" : replay6_mode == r6::Mode::Ideal ? "ideal" : "free", controlled6 ? act6.control_period : replay6_dt, rp.steps, r.commands.size(), rp.samples.back().t);
            print_arr("x_end", xe);
            std::printf(", \"end_position_difference_m\": %.17g, \"end_velocity_difference_mps\": %.17g, "
                        "\"end_mass_difference_kg\": %.17g, \"end_mass_properties\": {\"x_cg\": %.17g, \"i_axial\": %.17g, "
                        "\"i_trans\": %.17g}, \"label\": \"RB-a: aerodynamic and mass-property values are UNRESOLVED placeholders\"}",
                        d_pos, d_vel, xe[13] - r.y_end[6], mp.x_cg, mp.i_axial, mp.i_trans);
            if (controlled6) {
                std::printf(", \"control\": {\"max_error_deg\": %.17g, \"max_error_after_settle_deg\": %.17g, \"rms_error_deg\": %.17g, "
                            "\"max_gimbal_deg\": %.17g, \"max_fin_deg\": %.17g, \"max_fin_hinge_nm\": %.17g, \"max_rcs_nm\": %.17g, "
                            "\"gimbal_saturated_s\": %.17g, \"fin_saturated_s\": %.17g, \"rcs_saturated_s\": %.17g, \"control_steps\": %ld, "
                            "\"label\": \"RB-b: actuator and controller values are UNRESOLVED placeholders\"}",
                            cs.max_error_deg, cs.max_error_after_settle_deg, cs.rms_error_deg, cs.max_gimbal_deg, cs.max_fin_deg,
                            cs.max_fin_hinge_nm, cs.max_rcs_nm, cs.gimbal_saturated_s, cs.fin_saturated_s, cs.rcs_saturated_s, cs.control_steps);
            }
            if (!replay6_csv.empty()) {
                std::ofstream f(replay6_csv);
                f << "t,x,y,z,vx,vy,vz,qw,qx,qy,qz,wx,wy,wz,m,dv\n";
                char line[600];
                for (const auto& smp : rp.samples) {
                    std::snprintf(line, sizeof line, "%.17g", smp.t);
                    f << line;
                    for (const double v : smp.x) {
                        std::snprintf(line, sizeof line, ",%.17g", v);
                        f << line;
                    }
                    f << "\n";
                }
            }
        } catch (const std::exception& e) {
            std::printf(",\n \"replay6\": {\"ok\": false, \"reason\": \"%s\"}", json_escape(e.what()).c_str());
        }
    }
    std::printf("}}\n");
    return r.outcome == rc::Outcome::GateReached ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc < 2) {
            return usage();
        }
        const std::string mode = argv[1];
        if (mode == "propagate") {
            // DC-5a: "--g3 MOON_FILE SUN_FILE" may come anywhere after the mode, for the model g3:<epoch>.
            std::vector<char*> pa(argv, argv + argc);
            std::optional<vtvl::orbit::Ephemeris> pm, ps;
            for (std::size_t k = 2; k < pa.size(); ++k) {
                if (std::string(pa[k]) == "--g3") {
                    if (k + 2 >= pa.size()) throw std::invalid_argument("--g3 needs MOON_FILE SUN_FILE");
                    pm = vtvl::orbit::Ephemeris::load(pa[k + 1]);
                    ps = vtvl::orbit::Ephemeris::load(pa[k + 2]);
                    pa.erase(pa.begin() + static_cast<long>(k), pa.begin() + static_cast<long>(k) + 3);
                    break;
                }
            }
            // DRAG-05 (sensitivity): "--drag RHO_REF H_REF SCALE BALLISTIC_COEFFICIENT" anywhere after the mode
            std::array<double, 4> pdrag{0.0, 0.0, 0.0, 0.0};
            for (std::size_t k = 2; k < pa.size(); ++k) {
                if (std::string(pa[k]) == "--drag") {
                    if (k + 4 >= pa.size()) throw std::invalid_argument("--drag needs RHO_REF H_REF SCALE BALLISTIC_COEFFICIENT");
                    for (std::size_t i = 0; i < 4; ++i) pdrag[i] = num(pa[k + 1 + i]);
                    if (!(pdrag[0] > 0.0 && pdrag[2] > 0.0 && pdrag[3] > 0.0)) {
                        throw std::invalid_argument("propagate: --drag needs RHO_REF > 0, SCALE > 0, BALLISTIC_COEFFICIENT > 0");
                    }
                    pa.erase(pa.begin() + static_cast<long>(k), pa.begin() + static_cast<long>(k) + 5);
                    break;
                }
            }
            // "--times-file FILE" anywhere after the mode: the output times, one per line, instead of on the command line
            // (Windows limits a command line to 32767 characters; DC-4c's SEP-05 check asks for about 7000 times).
            std::string times_file;
            for (std::size_t k = 2; k < pa.size(); ++k) {
                if (std::string(pa[k]) == "--times-file") {
                    if (k + 1 >= pa.size()) throw std::invalid_argument("--times-file needs FILE");
                    times_file = pa[k + 1];
                    pa.erase(pa.begin() + static_cast<long>(k), pa.begin() + static_cast<long>(k) + 2);
                    break;
                }
            }
            argc = static_cast<int>(pa.size());
            argv = pa.data();
            if (argc < (times_file.empty() ? 13 : 12)) {
                return usage();
            }
            vtvl::orbit::GravityModel g;
            g.drag_rho_ref = pdrag[0];
            g.drag_h_ref = pdrag[1];
            g.drag_scale = pdrag[2];
            g.drag_bc = pdrag[3];
            const std::string model = argv[2];
            if (model == "pointmass") {
                g.kind = vtvl::orbit::Gravity::PointMass;
            } else if (model == "j2") {
                g.kind = vtvl::orbit::Gravity::J2;
            } else if (model.rfind("earthmoon:", 0) == 0) {
                g.kind = vtvl::orbit::Gravity::EarthMoon;
                g.epoch_tdb_s = num(model.c_str() + 10);
            } else if (model.rfind("g3:", 0) == 0) {   // DC-5a: Earth with J2, the tabulated Moon and Sun
                if (!pm) throw std::invalid_argument("model g3:<epoch> needs --g3 MOON_FILE SUN_FILE");
                g.kind = vtvl::orbit::Gravity::EarthMoonSun;
                g.epoch_tdb_s = num(model.c_str() + 3);
                g.moon_ephemeris = &*pm;
                g.sun_ephemeris = &*ps;
            } else {
                return usage();
            }
            vtvl::orbit::IntegrationOptions opt;
            opt.rtol = num(argv[3]);
            opt.atol = num(argv[4]);
            const State s0 = state_from(argv + 5);
            const double t0 = num(argv[11]);
            std::vector<double> times;
            for (int k = 12; k < argc; ++k) {
                times.push_back(num(argv[k]));
            }
            if (!times_file.empty()) {
                if (argc > 12) throw std::invalid_argument("propagate: give the times either on the command line or in --times-file");
                std::ifstream tf(times_file);
                if (!tf) throw std::invalid_argument("propagate: cannot read " + times_file);
                std::string line;
                while (std::getline(tf, line)) {
                    const auto a = line.find_first_not_of(" \t\r");
                    if (a == std::string::npos) continue;
                    const auto b = line.find_last_not_of(" \t\r");
                    times.push_back(num(line.substr(a, b - a + 1).c_str()));
                }
                if (times.empty()) throw std::invalid_argument("propagate: no times in " + times_file);
            }
            const auto res = vtvl::orbit::propagate_to(s0, t0, times, g, opt);
            std::printf("{\"samples\": [");
            bool ok = true;
            for (std::size_t k = 0; k < res.size(); ++k) {
                std::printf("%s{\"t\": %.17g, ", k ? ", " : "", res[k].t);
                print_state(res[k].state);
                std::printf(", \"steps\": %ld, \"rejected\": %ld, \"evaluations\": %ld}", res[k].steps,
                            res[k].rejected, res[k].evaluations);
                ok = ok && res[k].ok;
            }
            std::printf("], \"ok\": %s%s}\n", ok && res.size() == times.size() ? "true" : "false",
                        g.kind == vtvl::orbit::Gravity::EarthMoon       ? ", \"moon\": \"ANALYTIC (mean elements, not an ephemeris)\""
                        : g.kind == vtvl::orbit::Gravity::EarthMoonSun ? ", \"gravity\": \"G3 (JPL Horizons Moon and Sun)\""
                                                                        : "");
            return ok ? 0 : 1;
        }
        if (mode == "kepler") {
            if (argc != 9) {
                return usage();
            }
            const auto s = vtvl::orbit::kepler_propagate(state_from(argv + 2), num(argv[8]), vtvl::orbit::earth::kMu);
            std::printf("{");
            print_state(s);
            std::printf("}\n");
            return 0;
        }
        if (mode == "elements") {
            if (argc != 8) {
                return usage();
            }
            const State s = state_from(argv + 2);
            const auto o = vtvl::orbit::state_to_elements(s.r, s.v, vtvl::orbit::earth::kMu);
            std::printf(
                "{\"a\": %.17g, \"e\": %.17g, \"i\": %.17g, \"raan\": %.17g, \"argp\": %.17g, \"nu\": %.17g, "
                "\"energy\": %.17g, \"h\": %.17g, \"period_s\": ",
                o.el.a, o.el.e, o.el.i, o.el.raan, o.el.argp, o.el.nu, o.energy, o.h);
            // JSON has no infinity: an open orbit's period is written as null.
            if (std::isfinite(o.period_s)) {
                std::printf("%.17g}\n", o.period_s);
            } else {
                std::printf("null}\n");
            }
            return 0;
        }
        if (mode == "hohmann") {
            if (argc != 4) {
                return usage();
            }
            const auto h = vtvl::orbit::hohmann(num(argv[2]), num(argv[3]), vtvl::orbit::earth::kMu);
            std::printf("{\"dv1\": %.17g, \"dv2\": %.17g, \"time_s\": %.17g, \"a_transfer\": %.17g}\n", h.dv1,
                        h.dv2, h.time_s, h.a_transfer);
            return 0;
        }
        if (mode == "lambert") {
            if (argc != 9 && argc != 10) {
                return usage();
            }
            bool prograde = true;
            if (argc == 10) {
                const std::string dir = argv[9];
                if (dir != "prograde" && dir != "retrograde") {
                    return usage();
                }
                prograde = dir == "prograde";
            }
            const vtvl::core::Vec3 r1{num(argv[2]), num(argv[3]), num(argv[4])};
            const vtvl::core::Vec3 r2{num(argv[5]), num(argv[6]), num(argv[7])};
            const auto s = vtvl::orbit::lambert(r1, r2, num(argv[8]), vtvl::orbit::earth::kMu, prograde);
            std::printf("{\"v1\": [%.17g, %.17g, %.17g], \"v2\": [%.17g, %.17g, %.17g], \"iterations\": %d}\n",
                        s.v1.x, s.v1.y, s.v1.z, s.v2.x, s.v2.y, s.v2.z, s.iterations);
            return 0;
        }
        if (mode == "lagrange") {
            if (argc != 3) {
                return usage();
            }
            const auto p = vtvl::orbit::cr3bp::lagrange_points(num(argv[2]));
            std::printf("{\"l1\": %.17g, \"l2\": %.17g, \"l3\": %.17g, \"l45_x\": %.17g, \"l45_y\": %.17g}\n", p.l1,
                        p.l2, p.l3, p.l45_x, p.l45_y);
            return 0;
        }
        if (mode == "cr3bp") {
            if (argc != 12) {
                return usage();
            }
            const double mu = num(argv[2]);
            vtvl::orbit::IntegrationOptions opt;
            opt.rtol = num(argv[3]);
            opt.atol = num(argv[4]);
            vtvl::orbit::cr3bp::State6 s0{};
            for (std::size_t k = 0; k < 6; ++k) {
                s0[k] = num(argv[5 + k]);
            }
            const auto r = vtvl::orbit::cr3bp::propagate(mu, s0, 0.0, num(argv[11]), opt);
            std::printf("{\"t\": %.17g, \"s\": [%.17g, %.17g, %.17g, %.17g, %.17g, %.17g], \"jacobi\": %.17g, "
                        "\"steps\": %ld, \"evaluations\": %ld, \"ok\": %s}\n",
                        r.t, r.y[0], r.y[1], r.y[2], r.y[3], r.y[4], r.y[5], vtvl::orbit::cr3bp::jacobi(mu, r.y),
                        r.steps, r.evaluations, r.ok ? "true" : "false");
            return r.ok ? 0 : 1;
        }
        if (mode == "time") {
            if (argc != 8) {
                return usage();
            }
            namespace ts = vtvl::orbit::timescale;
            const ts::UtcDate u{static_cast<int>(num(argv[2])), static_cast<int>(num(argv[3])),
                                static_cast<int>(num(argv[4])), static_cast<int>(num(argv[5])),
                                static_cast<int>(num(argv[6])), num(argv[7])};
            const double tt = ts::tt_from_utc(u);
            std::printf("{\"utc\": \"%s\", \"tai_minus_utc\": %d, \"tt_s\": %.17g, \"tdb_s\": %.17g, \"era_rad\": %.17g}\n",
                        ts::format_utc(u).c_str(), ts::tai_minus_utc(u.year, u.month, u.day), tt, ts::tdb_from_tt(tt),
                        ts::earth_rotation_angle(u));
            return 0;
        }
        if (mode == "corridor" || mode == "entry") {
            en::Vehicle v;
            en::Limits l;
            en::Options o;
            const auto rest = entry_options(std::vector<std::string>(argv + 2, argv + argc), v, l, o);
            if ((mode == "corridor" && rest.size() != 1) || (mode == "entry" && rest.size() != 3)) {
                return usage();
            }
            const State ref = equatorial_entry(num(rest[0].c_str()));
            std::printf("{");
            print_vehicle(v, l, o);
            std::printf(", ");
            if (mode == "corridor") {
                print_corridor(en::corridor(ref, v, l, o));
            } else {
                constexpr double d = 3.14159265358979323846 / 180.0;
                const auto r = en::fly(en::with_flight_path_angle(ref, num(rest[1].c_str()) * d), num(rest[2].c_str()) * d, v, o);
                print_result("result", r);
            }
            std::printf("}\n");
            return 0;
        }
        if (mode == "refuel") {
            // DC-4c: the propellant ledger of the refuelling campaign (refuel.hpp). Masses only (DC4-05-A1).
            namespace rf = vtvl::orbit::refuel;
            std::vector<std::string> raw(argv + 2, argv + argc);
            rf::Plan plan;
            rf::Settings set;
            bool have_receiver = false, have_tli = false, have_target = false;
            for (std::size_t k = 0; k < raw.size(); ++k) {
                if (raw[k] == "--receiver" && k + 3 < raw.size()) {
                    plan.receiver = {num(raw[k + 1].c_str()), num(raw[k + 2].c_str()), num(raw[k + 3].c_str())};
                    have_receiver = true;
                    k += 3;
                } else if (raw[k] == "--tanker" && k + 5 < raw.size()) {
                    rf::Tanker t;
                    t.t_insert_s = num(raw[k + 1].c_str());
                    t.vehicle = {num(raw[k + 2].c_str()), num(raw[k + 3].c_str()), num(raw[k + 4].c_str())};
                    t.t_contact_s = num(raw[k + 5].c_str());
                    plan.tankers.push_back(t);
                    k += 5;
                } else if (raw[k] == "--burn" && k + 2 < raw.size()) {
                    if (plan.tankers.empty()) throw std::invalid_argument("refuel: --burn before any --tanker");
                    plan.tankers.back().burns.push_back({num(raw[k + 1].c_str()), num(raw[k + 2].c_str())});
                    k += 2;
                } else if (raw[k] == "--tli" && k + 1 < raw.size()) {
                    plan.t_tli_s = num(raw[++k].c_str());
                    have_tli = true;
                } else if (raw[k] == "--target" && k + 1 < raw.size()) {
                    plan.target_kg = num(raw[++k].c_str());
                    have_target = true;
                } else if (raw[k] == "--capacity" && k + 1 < raw.size()) {
                    plan.capacity_kg = num(raw[++k].c_str());
                } else if (raw[k] == "--rate" && k + 1 < raw.size()) {
                    set.rate_kg_s = num(raw[++k].c_str());
                } else if (raw[k] == "--loss" && k + 1 < raw.size()) {
                    set.loss_fraction = num(raw[++k].c_str());
                } else if (raw[k] == "--boiloff" && k + 1 < raw.size()) {
                    set.boiloff_per_day = num(raw[++k].c_str());
                } else if (raw[k] == "--isp" && k + 1 < raw.size()) {
                    set.isp_s = num(raw[++k].c_str());
                } else {
                    throw std::invalid_argument("refuel: unknown or incomplete option " + raw[k]);
                }
            }
            if (!have_receiver || !have_tli || !have_target) {
                throw std::invalid_argument("refuel needs --receiver DRY RESERVE PROPELLANT --tli S --target KG");
            }
            const auto r = rf::fly(plan, set);
            std::printf("{\"ok\": %s, \"reason\": \"%s\", \"rate_kg_s\": %.17g, \"loss_fraction\": %.17g, "
                        "\"boiloff_per_day\": %.17g, \"isp_s\": %.17g, \"receiver_insert\": %.17g, \"receiver_boiloff\": %.17g, "
                        "\"receiver_tli\": %.17g, \"target\": %.17g, \"margin_kg\": %.17g, \"tankers_used\": %d, "
                        "\"mass_balance_kg\": %.17g, \"tankers\": [",
                        r.ok ? "true" : "false", r.reason.c_str(), set.rate_kg_s, set.loss_fraction, set.boiloff_per_day, set.isp_s,
                        r.receiver_insert, r.receiver_boiloff, r.receiver_tli, plan.target_kg, r.margin_kg, r.tankers_used,
                        r.mass_balance_kg);
            for (std::size_t i = 0; i < r.tankers.size(); ++i) {
                const auto& t = r.tankers[i];
                std::printf("%s{\"propellant_insert\": %.17g, \"boiloff_before_contact\": %.17g, \"rendezvous_propellant\": %.17g, "
                            "\"propellant_contact\": %.17g, \"t_start\": %.17g, \"duration\": %.17g, \"t_end\": %.17g, "
                            "\"drawn\": %.17g, \"delivered\": %.17g, \"lost\": %.17g, \"boiloff_donor_during\": %.17g, "
                            "\"boiloff_receiver_during\": %.17g, \"propellant_end\": %.17g, \"receiver_before\": %.17g, "
                            "\"receiver_after\": %.17g, \"at_reserve\": %s, \"burn_propellant\": [",
                            i ? ", " : "", t.propellant_insert, t.boiloff_before_contact, t.rendezvous_propellant, t.propellant_contact,
                            t.t_start, t.duration, t.t_end, t.drawn, t.delivered, t.lost, t.boiloff_donor_during,
                            t.boiloff_receiver_during, t.propellant_end, t.receiver_before, t.receiver_after,
                            t.at_reserve ? "true" : "false");
                for (std::size_t j = 0; j < t.burn_propellant.size(); ++j) std::printf("%s%.17g", j ? ", " : "", t.burn_propellant[j]);
                std::printf("]}");
            }
            std::printf("], \"label\": \"ANALYSIS, HYPOTHETICAL VEHICLES (E3): DC-4c propellant ledger; masses only (no centre of "
                        "mass, DC4-05-A1); transfer as mass at a constant rate with a loss fraction, boil-off a fraction per day; "
                        "settling thrust, fluid behaviour, docking and separation not modelled; every value UNRESOLVED\"}\n");
            return r.ok ? 0 : 2;
        }
        if (mode == "rendezvous") {
            // DC-4b: the tanker's rendezvous with the waiting spacecraft (rendezvous.hpp).
            std::vector<std::string> raw(argv + 2, argv + argc);
            std::vector<double> tg, tk;
            double mass = std::numeric_limits<double>::quiet_NaN();
            namespace rv = vtvl::orbit::rendezvous;
            rv::Plan plan;
            bool pointmass = false;
            std::optional<vtvl::orbit::Ephemeris> rm, rs;
            double epoch = std::numeric_limits<double>::quiet_NaN();
            std::array<double, 5> drag{0.0, 0.0, 0.0, 0.0, 0.0};
            double drag_target_mass = std::numeric_limits<double>::quiet_NaN();   // DRAG-04
            vtvl::orbit::IntegrationOptions io;
            io.rtol = 1e-11;
            io.atol = 1e-6;
            for (std::size_t k = 0; k < raw.size(); ++k) {
                if ((raw[k] == "--target" || raw[k] == "--tanker") && k + 6 < raw.size()) {
                    auto& dst = raw[k] == "--target" ? tg : tk;
                    for (std::size_t i = 1; i <= 6; ++i) dst.push_back(num(raw[k + i].c_str()));
                    k += 6;
                } else if (raw[k] == "--mass" && k + 1 < raw.size()) {
                    mass = num(raw[++k].c_str());
                } else if (raw[k] == "--phasing-alt" && k + 1 < raw.size()) {
                    plan.phasing_altitude = num(raw[++k].c_str());
                } else if (raw[k] == "--rtol" && k + 1 < raw.size()) {
                    io.rtol = num(raw[++k].c_str());
                } else if (raw[k] == "--min-wait" && k + 1 < raw.size()) {
                    plan.min_wait_s = num(raw[++k].c_str());
                } else if (raw[k] == "--final-approach" && k + 3 < raw.size()) {   // DC-4b FA: STANDOFF_M SPEED_MPS PULSE_S
                    plan.standoff = num(raw[k + 1].c_str());
                    plan.approach_speed = num(raw[k + 2].c_str());
                    plan.pulse_s = num(raw[k + 3].c_str());
                    k += 3;
                } else if (raw[k] == "--targeted-raise") {   // DC-4b TR (docs/specs/DC4B_TARGETED_RAISE.md)
                    plan.targeted_raise = true;
                } else if (raw[k] == "--g3" && k + 2 < raw.size()) {   // DC-4b G3R-01: both craft in G3
                    rm = vtvl::orbit::Ephemeris::load(raw[k + 1]);
                    rs = vtvl::orbit::Ephemeris::load(raw[k + 2]);
                    k += 2;
                } else if (raw[k] == "--epoch" && k + 1 < raw.size()) {   // TDB s since J2000 at t = 0 (tanker insertion)
                    epoch = num(raw[++k].c_str());
                } else if (raw[k] == "--drag-target-mass" && k + 1 < raw.size()) {   // DRAG-04: the target's own mass (kg)
                    drag_target_mass = num(raw[++k].c_str());
                } else if (raw[k] == "--drag" && k + 5 < raw.size()) {   // DC-4 DRAG-02: RHO_REF H_REF SCALE CD AREA
                    for (int i = 0; i < 5; ++i) drag[static_cast<std::size_t>(i)] = num(raw[k + 1 + static_cast<std::size_t>(i)].c_str());
                    k += 5;

                } else if (raw[k] == "--pointmass") {
                    pointmass = true;   // the closed-form checks (Hohmann, phasing) need it
                } else {
                    throw std::invalid_argument("rendezvous: unknown argument " + raw[k]);
                }
            }
            if (tg.size() != 6 || tk.size() != 6 || !std::isfinite(mass)) {
                throw std::invalid_argument("rendezvous needs --target (6), --tanker (6) and --mass");
            }
            const vtvl::orbit::State s_tg{{tg[0], tg[1], tg[2]}, {tg[3], tg[4], tg[5]}};
            const vtvl::orbit::State s_tk{{tk[0], tk[1], tk[2]}, {tk[3], tk[4], tk[5]}};
            vtvl::orbit::GravityModel g;
            g.kind = pointmass ? vtvl::orbit::Gravity::PointMass : vtvl::orbit::Gravity::J2;
            if (rm) {
                if (pointmass) throw std::invalid_argument("rendezvous: give --g3 or --pointmass, not both");
                if (!std::isfinite(epoch)) throw std::invalid_argument("rendezvous: --g3 needs --epoch TDB_S");
                g.kind = vtvl::orbit::Gravity::EarthMoonSun;
                g.epoch_tdb_s = epoch;
                g.moon_ephemeris = &*rm;
                g.sun_ephemeris = &*rs;
            } else if (std::isfinite(epoch)) {
                throw std::invalid_argument("rendezvous: --epoch is for --g3");
            }
            if (drag[3] != 0.0 || drag[0] != 0.0) {   // DRAG-01: one ballistic coefficient for both, from the tanker's mass
                if (!(drag[0] > 0.0 && drag[2] > 0.0 && drag[3] > 0.0 && drag[4] > 0.0)) {
                    throw std::invalid_argument("rendezvous: --drag needs RHO_REF > 0, H_REF, SCALE > 0, CD > 0, AREA > 0");
                }
                g.drag_rho_ref = drag[0];
                g.drag_h_ref = drag[1];
                g.drag_scale = drag[2];
                g.drag_bc = mass / (drag[3] * drag[4]);
                if (std::isfinite(drag_target_mass)) {   // DRAG-04: the target's own coefficient; the tanker keeps mass's
                    if (!(drag_target_mass > 0.0)) throw std::invalid_argument("rendezvous: --drag-target-mass must be > 0");
                    plan.target_drag_bc = drag_target_mass / (drag[3] * drag[4]);
                }
            } else if (std::isfinite(drag_target_mass)) {
                throw std::invalid_argument("rendezvous: --drag-target-mass is for --drag");
            }
            const auto r = rv::fly(s_tg, s_tk, mass, plan, rv::Docking{}, g, io);
            const auto v3 = [](const vtvl::core::Vec3& a) {
                char b[128];
                std::snprintf(b, sizeof b, "[%.17g, %.17g, %.17g]", a.x, a.y, a.z);
                return std::string(b);
            };
            std::printf("{\"ok\": %s, \"reason\": \"%s\", \"wait_s\": %.17g, \"t_hold\": %.17g, \"hold_s\": %.17g, \"t_contact\": %.17g, "
                        "\"arrival_lvlh\": %s, \"arrival_node_difference_deg\": %.17g, "
                        "\"arrival_inclination_difference_deg\": %.17g, \"hold_error_lvlh\": %s, \"contact_position_lvlh\": %s, \"contact_velocity_lvlh\": %s, "
                        "\"contact_speed\": %.17g, \"approach_speed\": %.17g, \"lateral_offset\": %.17g, \"misalignment_deg\": %.17g, "
                        "\"docking_ok\": %s, \"dv_total\": %.17g, \"propellant\": %.17g, \"mass_end\": %.17g, \"newton_iterations\": %ld, "
                        "\"phasing_altitude\": %.17g, \"hold_distance\": %.17g, \"final_approach\": %s, \"standoff\": %.17g, "
                        "\"approach_s\": %.17g, \"approach_dv\": %.17g, \"approach_pulses\": %d, \"approach_max_lateral\": %.17g, "
                        "\"targeted_raise\": %s, \"raise_correction\": %.17g, \"raise_wait_change_s\": %.17g, \"raise_iterations\": %d, "
                        "\"gravity\": \"%s\", \"drag_bc\": %.17g, \"drag_bc_target\": %.17g, \"burns\": [",
                        r.ok ? "true" : "false", r.reason.c_str(), r.wait_s, r.t_hold, r.hold_s, r.t_contact, v3(r.arrival_lvlh).c_str(), r.arrival_node_difference_deg,
                        r.arrival_inclination_difference_deg,
                        v3(r.hold_error_lvlh).c_str(), v3(r.contact_position_lvlh).c_str(), v3(r.contact_velocity_lvlh).c_str(),
                        r.contact_speed, r.approach_speed, r.lateral_offset, r.misalignment_deg, r.docking_ok ? "true" : "false",
                        r.dv_total, r.propellant, r.mass_end, r.newton_iterations, plan.phasing_altitude, plan.hold_distance,
                        r.final_approach ? "true" : "false", plan.standoff, r.approach_s, r.approach_dv, r.approach_pulses,
                        r.approach_max_lateral, r.targeted_raise ? "true" : "false", r.raise_correction, r.raise_wait_change_s,
                        r.raise_iterations, rm ? "G3" : (pointmass ? "point mass" : "J2"), g.drag_bc,
                        plan.target_drag_bc > 0.0 ? plan.target_drag_bc : g.drag_bc);
            for (std::size_t k = 0; k < r.burns.size(); ++k) {
                const auto& b = r.burns[k];
                std::printf("%s{\"name\": \"%s\", \"t\": %.17g, \"dv\": %s, \"mass_before\": %.17g, \"mass_after\": %.17g}", k ? ", " : "",
                            b.name.c_str(), b.t, v3(b.dv).c_str(), b.mass_before, b.mass_after);
            }
            std::printf("], \"tanker_end\": {\"r\": %s, \"v\": %s}, \"target_end\": {\"r\": %s, \"v\": %s}}\n", v3(r.tanker_end.r).c_str(),
                        v3(r.tanker_end.v).c_str(), v3(r.target_end.r).c_str(), v3(r.target_end.v).c_str());
            return 0;
        }
        if (mode == "descent") {
            // DC-6c: the fall, flip and landing burn from the end of entry guidance (descent.hpp).
            std::vector<std::string> raw(argv + 2, argv + argc), st;
            double tdb = std::numeric_limits<double>::quiet_NaN(), mass = std::numeric_limits<double>::quiet_NaN();
            double lat = std::numeric_limits<double>::quiet_NaN(), lon = std::numeric_limits<double>::quiet_NaN();
            bool fall_only = false;
            std::string seg_file;
            double gate_e = 0.0, gate_n = 0.0, gate_h = 200.0;   // S-08 by default
            vtvl::core::Vec3 gate_v{0.0, 0.0, 0.0};
            std::array<double, 5> tol_v{5.0, 5.0, 2.0, 5.0, 180.0};   // S-08; tilt off
            double settle_h = 0.0, settle_tilt = 5.0, settle_up = 0.0;   // the hand-over study after DC-6e: off by default
            double burn_floor = 0.0;                                    // the burn law's least time to go (0: off)
            bool settle_upfirst = false;                                // turn upright at minimum throttle first
            bool settle_terminal = false;                               // the settle law ends with the thrust vertical
            bool burn_terminal = false;                                 // the burn law ends with the thrust vertical
            std::array<double, 5> settle_tol{1.0, 1.0, 0.5, 1.0, 5.0};
            for (std::size_t k = 0; k < raw.size(); ++k) {
                if (raw[k] == "--state" && k + 6 < raw.size()) {
                    st.assign(raw.begin() + static_cast<long>(k) + 1, raw.begin() + static_cast<long>(k) + 7);
                    k += 6;
                } else if (raw[k] == "--mass" && k + 1 < raw.size()) {
                    mass = num(raw[++k].c_str());
                } else if (raw[k] == "--site" && k + 2 < raw.size()) {
                    lat = num(raw[k + 1].c_str());
                    lon = num(raw[k + 2].c_str());
                    k += 2;
                } else if (raw[k] == "--fall-only") {
                    fall_only = true;
                } else if (raw[k] == "--gate" && k + 3 < raw.size()) {
                    gate_e = num(raw[k + 1].c_str());
                    gate_n = num(raw[k + 2].c_str());
                    gate_h = num(raw[k + 3].c_str());
                    k += 3;
                } else if (raw[k] == "--gate-tol" && k + 5 < raw.size()) {
                    tol_v = {num(raw[k + 1].c_str()), num(raw[k + 2].c_str()), num(raw[k + 3].c_str()), num(raw[k + 4].c_str()),
                             num(raw[k + 5].c_str())};
                    k += 5;
                } else if (raw[k] == "--gate-velocity" && k + 3 < raw.size()) {
                    gate_v = {num(raw[k + 1].c_str()), num(raw[k + 2].c_str()), num(raw[k + 3].c_str())};
                    k += 3;
                } else if (raw[k] == "--settle" && k + 2 < raw.size()) {
                    settle_h = num(raw[k + 1].c_str());
                    settle_tilt = num(raw[k + 2].c_str());
                    k += 2;
                } else if (raw[k] == "--settle-upright-first") {
                    settle_upfirst = true;
                } else if (raw[k] == "--settle-terminal-vertical") {   // the catch-rate study (2026-12-05)
                    settle_terminal = true;
                } else if (raw[k] == "--burn-terminal-vertical") {     // the catch-rate study (2026-12-05)
                    burn_terminal = true;
                } else if (raw[k] == "--burn-tgo-floor" && k + 1 < raw.size()) {
                    burn_floor = num(raw[++k].c_str());
                } else if (raw[k] == "--settle-tgo-floor" && k + 1 < raw.size()) {
                    settle_up = num(raw[++k].c_str());
                } else if (raw[k] == "--settle-tol" && k + 5 < raw.size()) {
                    settle_tol = {num(raw[k + 1].c_str()), num(raw[k + 2].c_str()), num(raw[k + 3].c_str()), num(raw[k + 4].c_str()),
                                  num(raw[k + 5].c_str())};
                    k += 5;
                } else if (raw[k] == "--segments" && k + 1 < raw.size()) {
                    seg_file = raw[++k];
                } else {
                    tdb = num(raw[k].c_str());
                }
            }
            if (!std::isfinite(tdb) || st.size() != 6 || !std::isfinite(mass) || !std::isfinite(lat) || !std::isfinite(lon)) {
                throw std::invalid_argument("descent needs TDB_S --state x y z vx vy vz --mass KG --site LAT_DEG LON_DEG");
            }
            namespace ts = vtvl::orbit::timescale;
            namespace dc = vtvl::orbit::descent;
            const double theta0 = ts::earth_rotation_angle(ts::utc_from_tt(tdb));
            dc::Y y0{};
            for (int i = 0; i < 6; ++i) y0[static_cast<std::size_t>(i)] = num(st[static_cast<std::size_t>(i)].c_str());
            y0[6] = mass;
            dc::Site site;
            site.lat_deg = lat;
            site.lon_deg = lon;
            site.gate_east = gate_e;
            site.gate_north = gate_n;
            site.gate_height = gate_h;
            site.gate_velocity = gate_v;
            const dc::Vehicle veh;
            dc::Tolerance tol;
            tol.horizontal_position = tol_v[0];
            tol.vertical_position = tol_v[1];
            tol.horizontal_speed = tol_v[2];
            tol.vertical_speed = tol_v[3];
            tol.max_tilt_deg = tol_v[4];
            dc::Plan plan;
            plan.settle.height = settle_h;
            plan.settle.max_tilt_deg = settle_tilt;
            plan.settle.tol_horizontal_position = settle_tol[0];
            plan.settle.tol_vertical_position = settle_tol[1];
            plan.settle.tol_horizontal_speed = settle_tol[2];
            plan.settle.tol_vertical_speed = settle_tol[3];
            plan.settle.tol_tilt_deg = settle_tol[4];
            plan.settle.tgo_floor_s = settle_up;
            plan.burn_tgo_floor_s = burn_floor;
            plan.burn_terminal_vertical = burn_terminal;
            plan.settle.upright_first = settle_upfirst;
            plan.settle.terminal_vertical = settle_terminal;
            const dc::Options opt;
            const auto r = dc::fly(veh, site, tol, plan, opt, theta0, y0, fall_only, !seg_file.empty());
            const auto pt = [](const char* name, const dc::Point& q) {
                std::printf("\"%s\": {\"t\": %.17g, \"pos\": [%.17g, %.17g, %.17g], \"vel\": [%.17g, %.17g, %.17g], \"height\": %.17g}",
                            name, q.t, q.pos.x, q.pos.y, q.pos.z, q.vel.x, q.vel.y, q.vel.z, q.height);
            };
            std::printf("{\"theta0\": %.17g, \"outcome\": \"%s\", \"reason\": \"%s\", ", theta0, dc::to_string(r.outcome), r.reason.c_str());
            pt("start", r.start);
            std::printf(", ");
            pt("flip_start", r.flip_start);
            std::printf(", ");
            pt("flip_end", r.flip_end);
            std::printf(", ");
            pt("end", r.end);
            std::printf(", ");
            pt("burn_end", r.burn_end);
            std::printf(", \"settle_height\": %.17g, \"settle_max_tilt_deg\": %.17g, \"settle_tgo\": %.17g, \"settle_propellant\": %.17g, "
                        "\"settle_feasible\": %d, \"settle_tgo_floor_s\": %.17g, \"burn_tgo_floor_s\": %.17g, \"settle_upright_first\": %s, "
                        "\"settle_terminal_vertical\": %s, \"burn_terminal_vertical\": %s", settle_h, settle_tilt, r.settle_tgo,
                        r.settle_propellant, r.settle_feasible, settle_up, burn_floor, settle_upfirst ? "true" : "false",
                        settle_terminal ? "true" : "false", burn_terminal ? "true" : "false");
            std::printf(", \"fall_time\": %.17g, \"flip_time\": %.17g, \"max_turn_deg_per_step\": %.17g, \"flip_propellant\": %.17g, "
                        "\"burn_tgo\": %.17g, \"burn_propellant\": %.17g, \"burn_ideal_dv\": %.17g, \"tgo_feasible\": %d, "
                        "\"mass_start\": %.17g, \"mass_end\": %.17g, \"propellant_left\": %.17g, \"dry\": %.17g, \"steps\": %ld, \"gate\": [",
                        r.fall_time, r.flip_time, r.max_turn_deg_per_step, r.flip_propellant, r.burn_tgo, r.burn_propellant,
                        r.burn_ideal_dv, r.tgo_feasible, r.mass_start, r.mass_end, r.propellant_left, veh.dry, r.steps);
            for (std::size_t k = 0; k < r.gate.size(); ++k) {
                const auto& g = r.gate[k];
                std::printf("%s{\"name\": \"%s\", \"value\": %.17g, \"limit\": %.17g, \"margin\": %.17g, \"pass\": %s}", k ? ", " : "",
                            g.name.c_str(), g.value, g.limit, g.margin, g.pass ? "true" : "false");
            }
            std::printf("], \"axis_end\": [%.17g, %.17g, %.17g], \"gate_point\": [%.17g, %.17g, %.17g], \"y_end\": [",
                        r.axis_end.x, r.axis_end.y, r.axis_end.z, gate_e, gate_n, gate_h);
            for (std::size_t k = 0; k < 8; ++k) std::printf("%s%.17g", k ? ", " : "", r.y_end[k]);
            std::printf("]}\n");
            if (!seg_file.empty()) {
                std::ofstream f(seg_file);
                if (!f) throw std::runtime_error("cannot write " + seg_file);
                f << "t,t_end,phase,belly,bx,by,bz,engines,accel\n";
                char line[512];
                for (const auto& sg : r.segments) {
                    std::snprintf(line, sizeof line, "%.17g,%.17g,%s,%d,%.17g,%.17g,%.17g,%d,%.17g\n", sg.t, sg.t_end, dc::to_string(sg.phase),
                                  sg.belly ? 1 : 0, sg.b.x, sg.b.y, sg.b.z, sg.engines ? 1 : 0, sg.accel);
                    f << line;
                }
            }
            return 0;
        }
        if (mode == "guided-state") {
            // DC-6b: vtvl_orbit guided-state TDB_S --state x y z vx vy vz --target LAT_DEG LON_DEG [--log FILE]
            // The Phase 16 guidance, unchanged, from a given entry state (ECI at TDB_S) to a geodetic ground target;
            // truth = the guidance's nominal vehicle and atmosphere (no aerodynamic or density dispersion).
            std::vector<std::string> raw(argv + 2, argv + argc), st;
            double tdb = std::numeric_limits<double>::quiet_NaN(), lat = 0.0, lon = 0.0;
            bool have_target = false;
            std::string log_file;
            en::GuidanceParams gp;   // Phase 16's values; the options below change them (DC-6: --bank-rate 45, DC6-04-A2)
            bool changed = false;   // a setting differs from Phase 16's
            for (std::size_t k = 0; k < raw.size(); ++k) {
                if (raw[k] == "--state" && k + 6 < raw.size()) {
                    st.assign(raw.begin() + static_cast<long>(k) + 1, raw.begin() + static_cast<long>(k) + 7);
                    k += 6;
                } else if (raw[k] == "--period" && k + 1 < raw.size()) {
                    gp.period = num(raw[++k].c_str());
                    changed = true;
                } else if (raw[k] == "--predictor-sample" && k + 1 < raw.size()) {
                    gp.predictor_sample = num(raw[++k].c_str());
                    changed = true;
                } else if (raw[k] == "--predictor-rtol" && k + 1 < raw.size()) {
                    gp.predictor_rtol = num(raw[++k].c_str());
                    changed = true;
                } else if (raw[k] == "--deadband-low" && k + 1 < raw.size()) {
                    gp.deadband_low_deg = num(raw[++k].c_str());
                    changed = true;
                } else if (raw[k] == "--bank-rate" && k + 1 < raw.size()) {
                    gp.bank_rate_deg = num(raw[++k].c_str());
                    changed = true;
                } else if (raw[k] == "--beta" && k + 1 < raw.size()) {   // DC-6e: the vehicle's (and the guidance's) beta
                    gp.model.ballistic_coefficient = num(raw[++k].c_str());
                } else if (raw[k] == "--target" && k + 2 < raw.size()) {
                    lat = num(raw[k + 1].c_str());
                    lon = num(raw[k + 2].c_str());
                    have_target = true;
                    k += 2;
                } else if (raw[k] == "--log" && k + 1 < raw.size()) {
                    log_file = raw[++k];
                } else {
                    tdb = num(raw[k].c_str());
                }
            }
            if (!std::isfinite(tdb) || st.size() != 6 || !have_target) {
                throw std::invalid_argument("guided-state needs TDB_S --state x y z vx vy vz --target LAT_DEG LON_DEG");
            }
            namespace ts = vtvl::orbit::timescale;
            const double theta0 = ts::earth_rotation_angle(ts::utc_from_tt(tdb));
            const State s0{{num(st[0].c_str()), num(st[1].c_str()), num(st[2].c_str())},
                           {num(st[3].c_str()), num(st[4].c_str()), num(st[5].c_str())}};
            if (!(gp.period > 0.0 && gp.predictor_sample > 0.0 && gp.predictor_rtol > 0.0 && gp.deadband_low_deg >= 0.0 &&
                  gp.bank_rate_deg > 0.0 && gp.model.ballistic_coefficient > 0.0)) {
                throw std::invalid_argument("guided-state: invalid guidance setting");
            }
            const en::GroundTarget tg{lat * std::numbers::pi / 180.0, lon * std::numbers::pi / 180.0};
            const auto r = en::fly_guided(s0, theta0, tg, gp, gp.model, gp.model_options);
            std::printf("{\"theta0\": %.17g, \"max_g_limit\": %.17g, \"max_heat_flux_limit\": %.17g, ", theta0,
                        gp.limit_fraction * gp.limits.max_g, gp.max_heat_flux);
            std::printf("\"settings_changed\": %s, \"period\": %.17g, \"predictor_sample\": %.17g, \"predictor_rtol\": %.17g, "
                        "\"deadband_low_deg\": %.17g, \"bank_rate_deg\": %.17g, \"ballistic_coefficient\": %.17g, ",
                        changed ? "true" : "false", gp.period, gp.predictor_sample, gp.predictor_rtol, gp.deadband_low_deg,
                        gp.bank_rate_deg, gp.model.ballistic_coefficient);
            std::printf("\"guided\": {");
            print_guided_fields(r);
            std::printf(", \"final\": {");
            print_state(r.final_state);
            std::printf("}}}\n");
            if (!log_file.empty()) {
                std::ofstream f(log_file);
                // DC7-05: the inertial state and the heat flux appended (as `guided --log`), for the preview; the first
                // five columns unchanged
                f << "t,bank_deg,g,altitude_m,speed_mps,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,heat_flux_w_m2\n";
                f.precision(10);
                for (const auto& row : r.log) {
                    f << row.t << ',' << row.bank * 180.0 / std::numbers::pi << ',' << row.g << ',' << row.altitude << ','
                      << row.speed;
                    char tail[256];
                    std::snprintf(tail, sizeof tail, ",%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", row.r.x, row.r.y, row.r.z, row.v.x,
                                  row.v.y, row.v.z, row.heat_flux);
                    f << tail;
                }
            }
            return 0;
        }
        if (mode == "guided") {
            std::vector<std::string> raw(argv + 2, argv + argc), rest;
            double dens = 1.0, lds = 1.0, bets = 1.0, cross_km = 0.0;
            std::string log_file;
            for (std::size_t k = 0; k < raw.size(); ++k) {
                if (raw[k] == "--density" && k + 1 < raw.size()) {
                    dens = num(raw[++k].c_str());
                } else if (raw[k] == "--ld-scale" && k + 1 < raw.size()) {
                    lds = num(raw[++k].c_str());
                } else if (raw[k] == "--beta-scale" && k + 1 < raw.size()) {
                    bets = num(raw[++k].c_str());
                } else if (raw[k] == "--log" && k + 1 < raw.size()) {
                    log_file = raw[++k];
                } else if (raw[k] == "--cross" && k + 1 < raw.size()) {   // DC-6: target this far left (north), km
                    cross_km = num(raw[++k].c_str());
                } else {
                    rest.push_back(raw[k]);
                }
            }
            if (rest.size() != 3) {
                return usage();
            }
            constexpr double d = 3.14159265358979323846 / 180.0;
            const State s0 = en::with_flight_path_angle(equatorial_entry(num(rest[0].c_str())), num(rest[1].c_str()) * d);
            const en::GuidanceParams gp;
            en::Vehicle truth = gp.model;
            truth.lift_to_drag *= lds;
            truth.ballistic_coefficient *= bets;
            en::Options to = gp.model_options;
            to.density_scale = dens;
            en::GroundTarget tg = en::target_downrange(s0, 0.0, num(rest[2].c_str()) * 1e3);
            tg.lat += cross_km * 1e3 / vtvl::orbit::earth::kRadius;   // the entry runs east on the equator: left is north
            const auto r = en::fly_guided(s0, 0.0, tg, gp, truth, to);
            print_guided(r);
            if (!log_file.empty()) {
                std::ofstream f(log_file);
                if (!f) {
                    throw std::runtime_error("cannot write " + log_file);
                }
                f << "t_s,bank_rad,command_rad,g,altitude_m,speed_mps,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,heat_flux_w_m2\n";
                char line[512];
                for (const auto& row : r.log) {
                    std::snprintf(line, sizeof line, "%.3f,%.17g,%.17g,%.9g,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n", row.t, row.bank,
                                  row.command, row.g, row.altitude, row.speed, row.r.x, row.r.y, row.r.z, row.v.x, row.v.y, row.v.z,
                                  row.heat_flux);
                    f << line;
                }
            }
            return r.reached ? 0 : 1;
        }
        if (mode == "ascent") {
            return run_ascent(std::vector<std::string>(argv + 2, argv + argc));
        }
        if (mode == "recover") {
            return run_recover(std::vector<std::string>(argv + 2, argv + argc));
        }
        if (mode == "entry-campaign") {
            if (argc != 4 && argc != 7) {
                return usage();
            }
            const int n = static_cast<int>(num(argv[2]));
            const auto seed = static_cast<std::uint64_t>(num(argv[3]));
            const double speed = argc == 7 ? num(argv[4]) : 11000.0;
            const double fpa = argc == 7 ? num(argv[5]) : -6.5;
            const double range = (argc == 7 ? num(argv[6]) : 2500.0) * 1e3;
            const en::GuidanceParams gp;
            const auto runs = en::campaign(equatorial_entry(speed), 0.0, fpa, range, n, seed, {}, gp);
            std::printf("{\"limits\": {\"max_g\": %.17g, \"max_heat_flux\": %.17g, \"label\": \"PLACEHOLDER (P15-02, P16)\"},\n \"runs\": [",
                        gp.limits.max_g, gp.max_heat_flux);
            for (std::size_t k = 0; k < runs.size(); ++k) {
                const auto& r = runs[k];
                std::printf("%s\n  {\"fpa_deg\": %.17g, \"density_scale\": %.17g, \"ld_scale\": %.17g, \"beta_scale\": %.17g, ",
                            k ? "," : "", r.fpa_deg, r.density_scale, r.ld_scale, r.beta_scale);
                print_guided_fields(r.result);
                std::printf("}");
            }
            std::printf("\n]}\n");
            return 0;
        }
        if (mode == "ephemeris") {
            if (argc != 4) {
                return usage();
            }
            const auto e = vtvl::orbit::Ephemeris::load(argv[2]);
            const auto s = e.state(num(argv[3]));
            std::printf("{");
            print_state(s);
            std::printf(", \"target\": \"%s\", \"source\": \"%s\", \"gm\": %.17g, \"start\": %.17g, \"end\": %.17g, "
                        "\"step\": %.17g, \"records\": %zu}\n",
                        e.target().c_str(), e.source().c_str(), e.gm(), e.start(), e.end(), e.step(), e.size());
            return 0;
        }
        if (mode == "moon") {
            if (argc != 3) {
                return usage();
            }
            const auto s = vtvl::orbit::moon::state(num(argv[2]));
            std::printf("{");
            print_state(s);
            std::printf(", \"model\": \"ANALYTIC (mean elements, not an ephemeris)\"}\n");
            return 0;
        }
        if (mode == "mcc" || mode == "evaluate") {
            // DC-5c: vtvl_orbit mcc|evaluate TDB_S --state x y z vx vy vz [--after-perilune] [--g3 MOON SUN]
            std::vector<std::string> raw(argv + 2, argv + argc), st;
            std::string moon_file, sun_file;
            bool before = true;
            double tdb = std::numeric_limits<double>::quiet_NaN();
            vtvl::orbit::mcc::Aim aim;
            bool site_on = false, site_cross_only = false;
            double peri_alt = std::numeric_limits<double>::quiet_NaN();
            vtvl::core::Vec3 site_q{};
            for (std::size_t k = 0; k < raw.size(); ++k) {
                if (raw[k] == "--state" && k + 6 < raw.size()) {
                    st.assign(raw.begin() + static_cast<long>(k) + 1, raw.begin() + static_cast<long>(k) + 7);
                    k += 6;
                } else if (raw[k] == "--after-perilune") {
                    before = false;
                } else if (raw[k] == "--site" && k + 3 < raw.size()) {   // DC-6a: LAT_DEG LON_DEG DOWNRANGE_KM
                    site_on = true;
                    site_q = {num(raw[k + 1].c_str()), num(raw[k + 2].c_str()), num(raw[k + 3].c_str())};
                    k += 3;
                } else if (raw[k] == "--perilune" && k + 1 < raw.size()) {   // DC-6a: the perilune altitude kept (m)
                    peri_alt = num(raw[++k].c_str());
                } else if (raw[k] == "--site-cross-only") {   // DC-6a sensitivity: along-track left free
                    site_cross_only = true;
                } else if (raw[k] == "--aim" && k + 4 < raw.size()) {   // TDB_S x y z: nominal position (first guess)
                    aim.given = true;
                    aim.t_tdb_s = num(raw[k + 1].c_str());
                    aim.r = {num(raw[k + 2].c_str()), num(raw[k + 3].c_str()), num(raw[k + 4].c_str())};
                    k += 4;
                } else if (raw[k] == "--g3" && k + 2 < raw.size()) {
                    moon_file = raw[++k];
                    sun_file = raw[++k];
                } else {
                    tdb = num(raw[k].c_str());
                }
            }
            if (!std::isfinite(tdb) || st.size() != 6) throw std::invalid_argument(mode + " needs TDB_S --state x y z vx vy vz");
            namespace fr = vtvl::orbit::freereturn;
            namespace mc = vtvl::orbit::mcc;
            fr::Spec spec;
            std::optional<vtvl::orbit::Ephemeris> me, se;
            if (!moon_file.empty()) {
                me = vtvl::orbit::Ephemeris::load(moon_file);
                se = vtvl::orbit::Ephemeris::load(sun_file);
                spec.moon_ephemeris = &*me;
                spec.sun_ephemeris = &*se;
            }
            if (site_on) {
                spec.site_given = true;
                spec.site_lat_rad = site_q.x * std::numbers::pi / 180.0;
                spec.site_lon_rad = site_q.y * std::numbers::pi / 180.0;
                spec.site_downrange_m = site_q.z * 1e3;
                spec.site_cross_only = site_cross_only;
            }
            if (std::isfinite(peri_alt)) spec.perilune_altitude = peri_alt;
            const State s0{{num(st[0].c_str()), num(st[1].c_str()), num(st[2].c_str())},
                           {num(st[3].c_str()), num(st[4].c_str()), num(st[5].c_str())}};
            const auto print_outcome = [&](const mc::Outcome& o) {
                std::printf("{\"ok\": %s, \"error\": \"%s\", \"perilune\": {\"found\": %s, \"t_s\": %.17g, \"altitude_m\": %.17g, "
                            "\"out_of_plane_m\": %.17g, \"energy\": %.17g}, \"return_perigee_radius\": %.17g, "
                            "\"entry\": {\"reached\": %s, \"t_s\": %.17g, \"speed\": %.17g, \"fpa_deg\": %.17g, \"state\": {",
                            o.ok ? "true" : "false", o.error.c_str(), o.perilune_found ? "true" : "false", o.perilune_t,
                            o.perilune_altitude, o.perilune_out_of_plane, o.perilune_energy, o.return_perigee_radius,
                            o.entry_reached ? "true" : "false", o.entry_t, o.entry_speed, o.entry_fpa_deg);
                print_state(o.entry_state);
                std::printf("}, \"tdb_s\": %.17g}", o.entry_tdb_s);
                if (site_on && o.entry_reached) {   // DC-6a
                    const auto sg = fr::site_geometry(o.entry_state, o.entry_tdb_s, spec.site_lat_rad, spec.site_lon_rad);
                    std::printf(", \"site\": {\"along_m\": %.17g, \"cross_m\": %.17g, \"entry_lat_deg\": %.17g, "
                                "\"entry_lon_deg\": %.17g, \"entry_heading_deg\": %.17g}",
                                sg.along, sg.cross, sg.entry_lat_rad * 180.0 / std::numbers::pi,
                                sg.entry_lon_rad * 180.0 / std::numbers::pi, sg.heading_rad * 180.0 / std::numbers::pi);
                }
                if (o.entry_reached) {   // ENT-01 as freereturn
                    const en::Vehicle ev;
                    const en::Limits el;
                    const en::Options eo;
                    const auto c = en::corridor(o.entry_state, ev, el, eo);
                    std::printf(", ");
                    print_corridor(c);
                    std::printf(", \"accepted\": %s", c.ok && c.contains(o.entry_fpa_deg) ? "true" : "false");
                }
                std::printf("}");
            };
            std::printf("{\"gravity\": \"%s\", \"before_perilune\": %s, ", me ? "G3" : "G2", before ? "true" : "false");
            if (mode == "evaluate") {
                std::printf("\"outcome\": ");
                print_outcome(mc::evaluate(s0, tdb, spec, before));
                std::printf("}\n");
                return 0;
            }
            const mc::Correction c = mc::solve(s0, tdb, spec, before, {}, aim);
            std::printf("\"converged\": %s, \"message\": \"%s\", \"iterations\": %d, \"used_aim\": %s, "
                        "\"dv\": [%.17g, %.17g, %.17g], \"dv_mag\": %.17g, \"predicted\": ",
                        c.converged ? "true" : "false", c.message.c_str(), c.iterations, c.used_aim ? "true" : "false", c.dv.x,
                        c.dv.y, c.dv.z, vtvl::core::norm(c.dv));
            print_outcome(c.predicted);
            std::printf("}\n");
            return c.converged ? 0 : 2;
        }
        if (mode == "tliburn") {   // DC-5b: the TLI as a finite, throttled burn
            // vtvl_orbit tliburn YYYY MM DD hh mm ss --tli-state x y z vx vy vz --mass M0 [--g3 MOON SUN]
            //            [--engine THRUST ISP GMAX TMIN] [--csv FILE]
            std::vector<std::string> raw(argv + 2, argv + argc), date, st;
            std::string moon_file, sun_file, csv;
            double m0 = -1.0;
            bool fly_given = false, site_given = false;
            std::string fly_trace;   // SEP-05
            std::vector<double> fd_steps{1e-5, 1e-4, 1e-6};
            vtvl::core::Vec3 fly_w{}, site_v{};
            vtvl::orbit::tliburn::Engine eng;
            for (std::size_t k = 0; k < raw.size(); ++k) {
                if (raw[k] == "--tli-state" && k + 6 < raw.size()) {
                    st.assign(raw.begin() + static_cast<long>(k) + 1, raw.begin() + static_cast<long>(k) + 7);
                    k += 6;
                } else if (raw[k] == "--mass" && k + 1 < raw.size()) {
                    m0 = num(raw[++k].c_str());
                } else if (raw[k] == "--g3" && k + 2 < raw.size()) {
                    moon_file = raw[++k];
                    sun_file = raw[++k];
                } else if (raw[k] == "--engine" && k + 4 < raw.size()) {
                    eng.thrust_n = num(raw[++k].c_str());
                    eng.isp_s = num(raw[++k].c_str());
                    eng.accel_limit_g = num(raw[++k].c_str());
                    eng.throttle_min = num(raw[++k].c_str());
                } else if (raw[k] == "--csv" && k + 1 < raw.size()) {
                    csv = raw[++k];
                } else if (raw[k] == "--site" && k + 3 < raw.size()) {   // DC-6a: LAT_DEG LON_DEG DOWNRANGE_KM
                    site_given = true;
                    site_v = {num(raw[k + 1].c_str()), num(raw[k + 2].c_str()), num(raw[k + 3].c_str())};
                    k += 3;
                } else if (raw[k] == "--fd-steps" && k + 1 < raw.size()) {   // test hook: the site stage's difference steps
                    fd_steps.clear();
                    while (k + 1 < raw.size() && raw[k + 1].rfind("--", 0) != 0) fd_steps.push_back(num(raw[++k].c_str()));
                    if (fd_steps.empty()) throw std::invalid_argument("--fd-steps needs at least one step");
                } else if (raw[k] == "--fly-trace" && k + 1 < raw.size()) {   // SEP-05: the flown burn's states, CSV
                    fly_trace = raw[++k];
                } else if (raw[k] == "--fly" && k + 3 < raw.size()) {   // DC-5c: fly this burn vector, no design
                    fly_w = {num(raw[k + 1].c_str()), num(raw[k + 2].c_str()), num(raw[k + 3].c_str())};
                    fly_given = true;
                    k += 3;
                } else {
                    date.push_back(raw[k]);
                }
            }
            if (date.size() != 6 || st.size() != 6 || !(m0 > 0.0)) {
                throw std::invalid_argument("tliburn needs YYYY MM DD hh mm ss --tli-state x y z vx vy vz --mass M0");
            }
            eng.validate();
            namespace fr = vtvl::orbit::freereturn;
            namespace tb = vtvl::orbit::tliburn;
            fr::Spec spec;
            spec.tli_tdb_s = vtvl::orbit::timescale::tdb_from_tt(vtvl::orbit::timescale::tt_from_utc(
                {static_cast<int>(num(date[0].c_str())), static_cast<int>(num(date[1].c_str())),
                 static_cast<int>(num(date[2].c_str())), static_cast<int>(num(date[3].c_str())),
                 static_cast<int>(num(date[4].c_str())), num(date[5].c_str())}));
            std::optional<vtvl::orbit::Ephemeris> me, se;
            if (!moon_file.empty()) {
                me = vtvl::orbit::Ephemeris::load(moon_file);
                se = vtvl::orbit::Ephemeris::load(sun_file);
                spec.moon_ephemeris = &*me;
                spec.sun_ephemeris = &*se;
            }
            spec.state_given = true;
            spec.tli_state.r = {num(st[0].c_str()), num(st[1].c_str()), num(st[2].c_str())};
            spec.tli_state.v = {num(st[3].c_str()), num(st[4].c_str()), num(st[5].c_str())};
            if (site_given) {
                spec.site_given = true;
                spec.site_lat_rad = site_v.x * std::numbers::pi / 180.0;
                spec.site_lon_rad = site_v.y * std::numbers::pi / 180.0;
                spec.site_downrange_m = site_v.z * 1e3;
            }
            if (fly_given) {   // DC-5c: the burn flown as given (for example with execution errors)
                vtvl::orbit::GravityModel gm;
                gm.kind = me ? vtvl::orbit::Gravity::EarthMoonSun : vtvl::orbit::Gravity::EarthMoon;
                gm.epoch_tdb_s = spec.tli_tdb_s;
                gm.moon_ephemeris = spec.moon_ephemeris;
                gm.sun_ephemeris = spec.sun_ephemeris;
                std::vector<std::pair<double, State>> trace;
                const tb::Flown f = tb::fly(gm, eng, spec.tli_state, m0, fly_w, {}, fly_trace.empty() ? nullptr : &trace, 1.0);
                if (!fly_trace.empty()) {   // SEP-05: time from ignition, ECI position and velocity, mass
                    std::ofstream ft(fly_trace);
                    if (!ft) throw std::runtime_error("cannot write " + fly_trace);
                    ft << "t_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,mass_kg\n";
                    char line[512];
                    for (const auto& [tt, s] : trace) {
                        std::snprintf(line, sizeof line, "%.9f,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", tt, s.r.x, s.r.y, s.r.z,
                                      s.v.x, s.v.y, s.v.z, tb::mass(eng, f.profile, tt));
                        ft << line;
                    }
                }
                std::printf("{\"fly\": {\"ok\": %s, \"error\": \"%s\", \"tli_tdb_s\": %.17g, \"t_ignition\": %.17g, "
                            "\"t_cutoff\": %.17g, \"t_burn\": %.17g, \"m_end\": %.17g, \"propellant\": %.17g, \"end\": {",
                            f.ok ? "true" : "false", f.error.c_str(), spec.tli_tdb_s, f.t_ignition, f.t_cutoff,
                            f.profile.t_burn, f.profile.m_end, f.profile.propellant);
                print_state(f.end);
                std::printf("}}}\n");
                return f.ok ? 0 : 2;
            }
            const fr::Design imp = fr::design(spec);
            std::printf("{\"label\": \"ANALYSIS, HYPOTHETICAL VEHICLE (E3): DC-5b finite TLI burn; true states, 3-DoF\", ");
            std::printf("\"gravity\": \"%s\", \"impulsive\": {\"converged\": %s, \"message\": \"%s\", \"dv\": [%.17g, %.17g, %.17g], "
                        "\"dv_mag\": %.17g}",
                        me ? "G3" : "G2", imp.converged ? "true" : "false", imp.message.c_str(), imp.dv.x, imp.dv.y, imp.dv.z,
                        vtvl::core::norm(imp.dv));
            const tb::Design d = tb::design(spec, spec.tli_state, m0, imp.dv, eng, fd_steps);
            const auto& p = d.burn.profile;
            const auto& a = d.analysis;
            std::printf(", \"finite\": {\"converged\": %s, \"message\": \"%s\", \"iterations\": %d, "
                        "\"w\": [%.17g, %.17g, %.17g], \"dv\": %.17g, \"finite_loss\": %.17g, "
                        "\"residual\": [%.17g, %.17g, %.17g], "
                        "\"burn\": {\"ok\": %s, \"error\": \"%s\", \"t_ignition\": %.17g, \"t_cutoff\": %.17g, \"t_burn\": %.17g, "
                        "\"t_full_end\": %.17g, \"t_hold_end\": %.17g, \"m0\": %.17g, \"m_end\": %.17g, \"propellant\": %.17g, "
                        "\"steps\": %ld, \"start\": {",
                        d.converged ? "true" : "false", d.message.c_str(), d.iterations, d.w.x, d.w.y, d.w.z, vtvl::core::norm(d.w),
                        d.finite_loss, d.residual[0], d.residual[1], d.residual[2], d.burn.ok ? "true" : "false",
                        d.burn.error.c_str(), d.burn.t_ignition, d.burn.t_cutoff, p.t_burn, p.t1, p.t2, p.m0, p.m_end, p.propellant,
                        d.burn.steps);
            print_state(d.burn.start);
            std::printf("}, \"end\": {");
            print_state(d.burn.end);
            std::printf("}}, \"perilune\": {\"found\": %s, \"t_s\": %.17g, \"altitude_m\": %.17g, \"out_of_plane_m\": %.17g, "
                        "\"speed\": %.17g, \"energy\": %.17g}, \"entry\": {\"reached\": %s, \"t_s\": %.17g, \"speed\": %.17g, "
                        "\"fpa_deg\": %.17g, \"state\": {",
                        a.perilune.found ? "true" : "false", a.perilune.t, a.perilune.altitude, a.perilune.out_of_plane,
                        a.perilune.speed, a.perilune.energy, a.entry.reached ? "true" : "false", a.entry.t, a.entry.speed,
                        a.entry.fpa_deg);
            print_state(a.entry.state);
            std::printf("}}");
            if (spec.site_given && a.entry.reached) {   // DC-6a
                const auto sg = fr::site_geometry(a.entry.state, spec.tli_tdb_s + d.burn.t_cutoff + a.entry.t,
                                                  spec.site_lat_rad, spec.site_lon_rad);
                std::printf(", \"site\": {\"along_m\": %.17g, \"cross_m\": %.17g, \"entry_lat_deg\": %.17g, "
                            "\"entry_lon_deg\": %.17g, \"entry_heading_deg\": %.17g}",
                            sg.along, sg.cross, sg.entry_lat_rad * 180.0 / std::numbers::pi,
                            sg.entry_lon_rad * 180.0 / std::numbers::pi, sg.heading_rad * 180.0 / std::numbers::pi);
            }
            if (a.entry.reached) {   // ENT-01, exactly as freereturn: the corridor for this entry's own state
                const en::Vehicle ev;
                const en::Limits el;
                const en::Options eo;
                const auto c = en::corridor(a.entry.state, ev, el, eo);
                std::printf(", ");
                print_corridor(c);
                std::printf(", \"accepted\": %s", c.ok && c.contains(a.entry.fpa_deg) ? "true" : "false");
            }
            std::printf("}}\n");
            if (!csv.empty()) {   // the burn: time from ignition, throttle, mass, achieved dv
                // std::ofstream, not fopen: MSVC flags fopen (C4996) and warnings are errors.
                std::ofstream fcsv(csv);
                if (!fcsv) throw std::runtime_error("cannot write " + csv);
                fcsv.precision(9);
                fcsv << "t_s,throttle,mass_kg,dv_mps\n";
                const int n = 400;
                for (int i = 0; i <= n; ++i) {
                    const double t = p.t_burn * i / n;
                    fcsv << t << ',' << tb::throttle(eng, p, t) << ',' << tb::mass(eng, p, t) << ','
                         << tb::achieved_dv(eng, p, t) << '\n';
                }
            }
            return d.converged ? 0 : 2;
        }
        if (mode == "freereturn") {
            std::vector<std::string> raw(argv + 2, argv + argc), args, park_args, tli_state_args, site_args;
            std::string csv, moon_file, sun_file;
            for (std::size_t k = 0; k < raw.size(); ++k) {
                if (raw[k] == "--csv" && k + 1 < raw.size()) {
                    csv = raw[++k];
                } else if (raw[k] == "--g3" && k + 2 < raw.size()) {
                    moon_file = raw[++k];
                    sun_file = raw[++k];
                } else if (raw[k] == "--site") {   // DC-6a: LAT_DEG LON_DEG DOWNRANGE_KM (geodetic, Earth-fixed)
                    if (k + 3 >= raw.size()) throw std::invalid_argument("--site needs LAT_DEG LON_DEG DOWNRANGE_KM");
                    site_args = {raw[k + 1], raw[k + 2], raw[k + 3]};
                    k += 3;
                } else if (raw[k] == "--tli-state") {   // DC-5a: x y z vx vy vz (ECI, m and m/s, at the TLI epoch)
                    if (k + 6 >= raw.size()) throw std::invalid_argument("--tli-state needs x y z vx vy vz");
                    tli_state_args.assign(raw.begin() + static_cast<long>(k) + 1, raw.begin() + static_cast<long>(k) + 7);
                    k += 6;
                } else if (raw[k] == "--park-orbit") {   // DC-4a: INC_DEG NODE LEAD_DEG
                    if (k + 3 >= raw.size()) throw std::invalid_argument("--park-orbit needs INC_DEG NODE LEAD_DEG");
                    park_args = {raw[k + 1], raw[k + 2], raw[k + 3]};
                    k += 3;
                } else {
                    args.push_back(raw[k]);
                }
            }
            if (args.size() != 6 && args.size() != 8) {
                return usage();
            }
            namespace ts = vtvl::orbit::timescale;
            namespace fr = vtvl::orbit::freereturn;
            const ts::UtcDate u{static_cast<int>(num(args[0].c_str())), static_cast<int>(num(args[1].c_str())),
                                static_cast<int>(num(args[2].c_str())), static_cast<int>(num(args[3].c_str())),
                                static_cast<int>(num(args[4].c_str())), num(args[5].c_str())};
            fr::Spec spec;
            spec.tli_tdb_s = ts::tdb_from_tt(ts::tt_from_utc(u));
            std::optional<vtvl::orbit::Ephemeris> moon_eph, sun_eph;
            if (!moon_file.empty()) {
                moon_eph = vtvl::orbit::Ephemeris::load(moon_file);
                sun_eph = vtvl::orbit::Ephemeris::load(sun_file);
                spec.moon_ephemeris = &*moon_eph;
                spec.sun_ephemeris = &*sun_eph;
            }
            if (args.size() == 8) {
                spec.perilune_altitude = num(args[6].c_str());
                spec.entry_fpa_deg = num(args[7].c_str());
            }
            std::vector<double> park_nodes;
            if (!park_args.empty()) {   // NODE is a number (deg) or "a" / "b": the nodes containing the Moon's first guess
                spec.park_given = true;
                spec.park_inclination_deg = num(park_args[0].c_str());
                spec.tli_lead_deg = num(park_args[2].c_str());
                park_nodes = fr::raans_containing(spec.park_inclination_deg, fr::moon_first_guess(spec));
                if (park_args[1] == "a" || park_args[1] == "b") {
                    const std::size_t idx = park_args[1] == "a" ? 0 : 1;
                    if (idx >= park_nodes.size()) {
                        std::printf("{\"converged\": false, \"message\": \"no orbit of this inclination contains the Moon's "
                                    "first-guess arrival direction (its declination exceeds the inclination)\", \"park_nodes\": %zu}\n",
                                    park_nodes.size());
                        return 1;
                    }
                    spec.park_raan_deg = park_nodes[idx];
                } else {
                    spec.park_raan_deg = num(park_args[1].c_str());
                }
            }
            if (!site_args.empty()) {
                spec.site_given = true;
                spec.site_lat_rad = num(site_args[0].c_str()) * std::numbers::pi / 180.0;
                spec.site_lon_rad = num(site_args[1].c_str()) * std::numbers::pi / 180.0;
                spec.site_downrange_m = num(site_args[2].c_str()) * 1e3;
            }
            if (!tli_state_args.empty()) {
                if (!park_args.empty()) throw std::invalid_argument("--tli-state and --park-orbit exclude each other");
                spec.state_given = true;
                spec.tli_state.r = {num(tli_state_args[0].c_str()), num(tli_state_args[1].c_str()), num(tli_state_args[2].c_str())};
                spec.tli_state.v = {num(tli_state_args[3].c_str()), num(tli_state_args[4].c_str()), num(tli_state_args[5].c_str())};
            }
            const fr::Design d = fr::design(spec);
            const auto& a = d.analysis;
            std::printf("{\"converged\": %s, \"message\": \"%s\", \"tli_utc\": \"%s\", \"tli_tdb_s\": %.17g,\n",
                        d.converged ? "true" : "false", d.message.c_str(), ts::format_utc(u).c_str(), spec.tli_tdb_s);
            std::printf(" \"park\": {");
            print_state(d.park);
            std::printf(", \"inclination_deg\": %.10g", d.park_inclination_deg);
            if (spec.park_given) {
                std::printf(", \"given\": true, \"raan_deg\": %.17g, \"tli_lead_deg\": %.17g, \"nodes_containing_moon_deg\": [",
                            spec.park_raan_deg, spec.tli_lead_deg);
                for (std::size_t i = 0; i < park_nodes.size(); ++i) std::printf("%s%.17g", i ? ", " : "", park_nodes[i]);
                std::printf("]");
            } else if (spec.state_given) {
                std::printf(", \"given\": \"state\"");
            } else {
                std::printf(", \"given\": false");
            }
            std::printf("},\n \"dv\": [%.17g, %.17g, %.17g], \"dv_mag\": %.17g,\n", d.dv.x, d.dv.y, d.dv.z, vtvl::core::norm(d.dv));
            if (spec.site_given) {   // DC-6a
                std::printf(" \"site\": {\"lat_deg\": %.17g, \"lon_deg\": %.17g, \"downrange_target_m\": %.17g, "
                            "\"along_m\": %.17g, \"cross_m\": %.17g, \"entry_lat_deg\": %.17g, \"entry_lon_deg\": %.17g, "
                            "\"entry_heading_deg\": %.17g, \"iterations\": %d},\n",
                            spec.site_lat_rad * 180.0 / std::numbers::pi, spec.site_lon_rad * 180.0 / std::numbers::pi,
                            spec.site_downrange_m, d.site.along, d.site.cross, d.site.entry_lat_rad * 180.0 / std::numbers::pi,
                            d.site.entry_lon_rad * 180.0 / std::numbers::pi, d.site.heading_rad * 180.0 / std::numbers::pi,
                            d.site_iterations);
            }
            std::printf(" \"aim_angle_deg\": %.6g, \"newton_iterations\": [%d, %d, %d],\n", d.aim_angle_deg,
                        d.newton_iterations[0], d.newton_iterations[1], d.newton_iterations[2]);
            std::printf(" \"perilune\": {\"t_s\": %.17g, \"altitude_m\": %.17g, \"out_of_plane_m\": %.17g, "
                        "\"speed\": %.17g, \"energy\": %.17g, \"bound\": %s},\n",
                        a.perilune.t, a.perilune.altitude, a.perilune.out_of_plane, a.perilune.speed, a.perilune.energy,
                        a.perilune.energy < 0.0 ? "true" : "false");
            std::printf(" \"entry\": {\"reached\": %s, \"t_s\": %.17g, \"fpa_deg\": %.17g, \"speed\": %.17g, "
                        "\"utc\": \"%s\"},\n",
                        a.entry.reached ? "true" : "false", a.entry.t, a.entry.fpa_deg, a.entry.speed,
                        a.entry.reached ? ts::format_utc(ts::utc_from_tt(spec.tli_tdb_s + a.entry.t)).c_str() : "");
            if (moon_eph) {
                std::printf(" \"gravity\": \"G3\", \"moon\": \"JPL %s (Horizons table)\", \"sun\": \"JPL %s (Horizons table)\", ",
                            moon_eph->source().c_str(), sun_eph->source().c_str());
            } else {
                std::printf(" \"gravity\": \"G2\", \"moon\": \"ANALYTIC (mean elements, not an ephemeris)\", ");
            }
            // ENT-01: accept the return only if its entry angle lies inside the corridor computed
            // for its own entry-interface position, speed and heading.
            if (a.entry.reached) {
                const en::Vehicle ev;
                const en::Limits el;
                const en::Options eo;
                const auto c = en::corridor(a.entry.state, ev, el, eo);
                std::printf("\n ");
                print_vehicle(ev, el, eo);
                std::printf(",\n ");
                print_corridor(c);
                std::printf(",\n \"accepted\": %s, ", c.ok && c.contains(a.entry.fpa_deg) ? "true" : "false");
            }
            std::printf("\"entry_check\": \"ENT-01: entry angle inside the corridor for this entry\"}\n");
            if (!csv.empty()) {
                // std::ofstream, not fopen: MSVC flags fopen (C4996) and warnings are errors.
                std::ofstream f(csv);
                if (!f) {
                    throw std::runtime_error("cannot write " + csv);
                }
                f << "t_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,moon_x_m,moon_y_m,moon_z_m\n";
                char line[400];
                for (const auto& s : fr::trajectory({d.park.r, d.park.v + d.dv}, spec)) {
                    std::snprintf(line, sizeof line, "%.6f,%.6f,%.6f,%.6f,%.9f,%.9f,%.9f,%.3f,%.3f,%.3f\n", s.t,
                                  s.earth.r.x, s.earth.r.y, s.earth.r.z, s.earth.v.x, s.earth.v.y, s.earth.v.z,
                                  s.moon.x, s.moon.y, s.moon.z);
                    f << line;
                }
                if (!f) {
                    throw std::runtime_error("error writing " + csv);
                }
            }
            return d.converged ? 0 : 1;
        }
        return usage();
    } catch (const std::exception& e) {
        std::fprintf(stderr, "vtvl_orbit: %s\n", e.what());
        return 1;
    }
}
