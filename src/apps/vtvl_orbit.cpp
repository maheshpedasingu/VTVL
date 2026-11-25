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
#include <set>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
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
#include "orbit/kepler.hpp"
#include "orbit/moon.hpp"
#include "orbit/propagator.hpp"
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
                 "                        [--g3 MOON_FILE SUN_FILE]\n"
                 "  vtvl_orbit ephemeris FILE tdb_seconds\n"
                 "  vtvl_orbit corridor SPEED [--ld X] [--beta X] [--rn X] [--gmax X] [--vacuum]\n"
                 "  vtvl_orbit entry SPEED FPA_DEG BANK_DEG [same options]\n"
                 "  vtvl_orbit guided SPEED FPA_DEG RANGE_KM [--density X] [--ld-scale X] [--beta-scale X] [--log FILE]\n"
                 "  vtvl_orbit entry-campaign N SEED [SPEED FPA_DEG RANGE_KM]\n"
                 "  vtvl_orbit ascent (every scenario option required; see the header of vtvl_orbit.cpp)\n"
                 "                    --payload KG --booster DRY PROP RESERVE ISP_SL ISP_VAC\n"
                 "                    --ship DRY PROP RESERVE ISP_SL ISP_VAC --booster-tw X --ship-tw X --gmax X\n"
                 "                    [--diameter M] [--cd X | --cd-table M:CD,...] [--throttle-min X] [--throttle-max X]\n"
                 "                    [--q-limit PA] [--latitude DEG] [--altitude M] [--inclination DEG] [--pitchover-speed MPS]\n"
                 "                    [--separation-delay S] [--separation-dv MPS] [--staging-coast S] [--min-clearance M]\n"
                 "                    [--ignition-max-q PA] [--max-ignition-wait S] [--sizing-losses MPS]\n"
                 "                    [--kick DEG | --kick-range MIN MAX STEP] [--steer KICK A B PSI T_CUT] [--log FILE]\n"
                 "propagate models: pointmass | j2 | earthmoon:<epoch TDB s since J2000>\n");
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

}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc < 2) {
            return usage();
        }
        const std::string mode = argv[1];
        if (mode == "propagate") {
            if (argc < 13) {
                return usage();
            }
            vtvl::orbit::GravityModel g;
            const std::string model = argv[2];
            if (model == "pointmass") {
                g.kind = vtvl::orbit::Gravity::PointMass;
            } else if (model == "j2") {
                g.kind = vtvl::orbit::Gravity::J2;
            } else if (model.rfind("earthmoon:", 0) == 0) {
                g.kind = vtvl::orbit::Gravity::EarthMoon;
                g.epoch_tdb_s = num(model.c_str() + 10);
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
                        g.kind == vtvl::orbit::Gravity::EarthMoon ? ", \"moon\": \"ANALYTIC (mean elements, not an ephemeris)\"" : "");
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
        if (mode == "guided") {
            std::vector<std::string> raw(argv + 2, argv + argc), rest;
            double dens = 1.0, lds = 1.0, bets = 1.0;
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
            const auto r = en::fly_guided(s0, 0.0, en::target_downrange(s0, 0.0, num(rest[2].c_str()) * 1e3), gp, truth, to);
            print_guided(r);
            if (!log_file.empty()) {
                std::ofstream f(log_file);
                if (!f) {
                    throw std::runtime_error("cannot write " + log_file);
                }
                f << "t_s,bank_rad,command_rad,g,altitude_m,speed_mps\n";
                char line[256];
                for (const auto& row : r.log) {
                    std::snprintf(line, sizeof line, "%.3f,%.17g,%.17g,%.9g,%.6f,%.6f\n", row.t, row.bank, row.command,
                                  row.g, row.altitude, row.speed);
                    f << line;
                }
            }
            return r.reached ? 0 : 1;
        }
        if (mode == "ascent") {
            return run_ascent(std::vector<std::string>(argv + 2, argv + argc));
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
        if (mode == "freereturn") {
            std::vector<std::string> raw(argv + 2, argv + argc), args;
            std::string csv, moon_file, sun_file;
            for (std::size_t k = 0; k < raw.size(); ++k) {
                if (raw[k] == "--csv" && k + 1 < raw.size()) {
                    csv = raw[++k];
                } else if (raw[k] == "--g3" && k + 2 < raw.size()) {
                    moon_file = raw[++k];
                    sun_file = raw[++k];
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
            const fr::Design d = fr::design(spec);
            const auto& a = d.analysis;
            std::printf("{\"converged\": %s, \"message\": \"%s\", \"tli_utc\": \"%s\", \"tli_tdb_s\": %.17g,\n",
                        d.converged ? "true" : "false", d.message.c_str(), ts::format_utc(u).c_str(), spec.tli_tdb_s);
            std::printf(" \"park\": {");
            print_state(d.park);
            std::printf(", \"inclination_deg\": %.10g},\n \"dv\": [%.17g, %.17g, %.17g], \"dv_mag\": %.17g,\n",
                        d.park_inclination_deg, d.dv.x, d.dv.y, d.dv.z, vtvl::core::norm(d.dv));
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
