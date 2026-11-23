// vtvl_sim - headless simulation runner (requirement SIM-01).
//
// Usage:
//   vtvl_sim <scenario.toml> --out <run_dir>     run, write telemetry.csv + run.json
//   vtvl_sim <scenario.toml> --mass-properties   print model M-7 at 11 propellant loads (V-09)
//   vtvl_sim <scenario.toml> --imu-static [s]     IMU record standing on the pad (V-15)
//   vtvl_sim <scenario.toml> --monte-carlo N --out DIR   navigation consistency campaign (NAV-02)
//   vtvl_sim <scenario.toml> --stream [--out DIR]   Phase 10c: the live stream (one JSON
//                                                  object per line) on standard output;
//                                                  the summary goes to standard error
//   Option for --out and --monte-carlo (Phase 9b, software in the loop):
//     --fsw-process <vtvl_fsw>   run the flight software as that program
//     --fsw-deadline <s>         wall-clock command deadline (default 2 s, FM-08)
//   vtvl_sim <scenario.toml> --print-config      print every parsed value (used by the
//                                                  Python test that checks the parser
//                                                  against Python's tomllib)
// Exit codes: 0 success, 1 configuration error, 2 usage error, 3 other error.

#include <cstddef>
#include <cstdio>
#include <cstdlib>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

#include "sim/executive.hpp"
#include "sim/scenario.hpp"
#include "sim/telemetry.hpp"
#include "sim/toml_subset.hpp"

namespace {

void print_document(const vtvl::sim::TomlDocument& doc, const std::string& label) {
    using Kind = vtvl::sim::TomlValue::Kind;
    for (const auto& [key, v] : doc.entries()) {
        std::cout << label << '|' << key << '|';
        char buf[40];
        switch (v.kind) {
            case Kind::Number:
                std::snprintf(buf, sizeof buf, "%.17g", v.number);
                std::cout << (v.is_integer ? "int|" : "float|") << buf;
                break;
            case Kind::String:
                std::cout << "string|" << v.text;
                break;
            case Kind::Bool:
                std::cout << "bool|" << (v.boolean ? "true" : "false");
                break;
            case Kind::NumberArray:
                std::cout << "array|";
                for (std::size_t i = 0; i < v.array.size(); ++i) {
                    std::snprintf(buf, sizeof buf, "%.17g", v.array[i]);
                    std::cout << (i ? "," : "") << buf;
                }
                break;
        }
        std::cout << '\n';
    }
}

int usage() {
    std::cerr << "usage: vtvl_sim <scenario.toml> --out <run_dir>\n"
                 "       vtvl_sim <scenario.toml> --print-config\n"
                 "       vtvl_sim <scenario.toml> --mass-properties\n"
                 "       vtvl_sim <scenario.toml> --imu-static [seconds]\n"
                 "       vtvl_sim <scenario.toml> --monte-carlo N --out DIR\n"
                 "       vtvl_sim <scenario.toml> --stream [--out DIR]\n"
                 "  with --out or --monte-carlo: [--fsw-process <vtvl_fsw>] [--fsw-deadline <s>]\n";
    return 2;
}

// Software-in-the-loop options, taken out of the argument list wherever they are.
struct SilOptions {
    std::filesystem::path process;
    double deadline_s{-1.0};
    void apply(vtvl::sim::Scenario& sc) const {
        sc.fsw_process = process;
        if (deadline_s > 0.0) {
            sc.fsw_deadline_s = deadline_s;
        }
    }
};

}  // namespace

int main(int argc_in, char** argv_in) {
    SilOptions sil;
    bool stream = false;
    std::vector<char*> args;
    for (int i = 0; i < argc_in; ++i) {
        const std::string a = argv_in[i];
        if (a == "--stream") {  // Phase 10c: live stream on standard output
            stream = true;
            continue;
        }
        if ((a == "--fsw-process" || a == "--fsw-deadline") && i + 1 < argc_in) {
            if (a == "--fsw-process") {
                sil.process = argv_in[i + 1];
            } else {
                sil.deadline_s = std::atof(argv_in[i + 1]);
            }
            ++i;
            continue;
        }
        args.push_back(argv_in[i]);
    }
    if (stream && args.size() == 2) {
        args.push_back(nullptr);  // `vtvl_sim <scenario> --stream`: no files written
    }
    const int argc = static_cast<int>(args.size());
    char** argv = args.data();
    if (argc < 3) {
        return usage();
    }
    const std::filesystem::path scenario_file = argv[1];
    const std::string mode = argv[2] != nullptr ? argv[2] : "--stream-only";
    try {
        if (mode == "--print-config") {
            const auto scenario_doc = vtvl::sim::TomlDocument::parse_file(scenario_file);
            print_document(scenario_doc, "scenario");
            const auto vehicle_path = scenario_file.parent_path() / scenario_doc.string("vehicle_file");
            print_document(vtvl::sim::TomlDocument::parse_file(vehicle_path), "vehicle");
            return 0;
        }
        if (mode == "--monte-carlo") {
            // NAV-02: N runs with seeds seed, seed+1, ..., seed+N-1 (only the sensor
            // noise realisations change). Writes nees.csv (10 Hz) and nis.csv to --out,
            // and runs.csv: one line per run with the apogee and the guided cutoff
            // (GDN-02).
            if (argc < 6 || std::string(argv[4]) != "--out") {
                std::cerr << "usage: vtvl_sim <scenario.toml> --monte-carlo N --out DIR\n";
                return 2;
            }
            vtvl::sim::Scenario sc = vtvl::sim::load_scenario(scenario_file);
            sil.apply(sc);
            const int n = std::stoi(argv[3]);
            const std::filesystem::path dir = argv[5];
            std::filesystem::create_directories(dir);
            std::ofstream nis_file(dir / "nis.csv", std::ios::binary);
            std::ofstream err_file(dir / "nees.csv", std::ios::binary);
            std::ofstream runs_file(dir / "runs.csv", std::ios::binary);
            runs_file << "run,seed,termination,t_end_s,apogee_m,rejected_commands,cutoff_t_s,cutoff_reason,"
                         "td_vertical_m_s,td_horizontal_m_s,td_tilt_deg,td_rate_deg_s,td_miss_m,td_max_compression_m,"
                         "td_bottomed,td_within_limits,usable_propellant_end_kg,fault_detected,fault_latency_s,fault_class,"
                         "false_alarms,dispersion_detections\n";
            const std::int64_t seed0 = sc.seed;
            for (int i = 0; i < n; ++i) {
                sc.seed = seed0 + i;
                // Headers only once: later runs write rows without them.
                std::ostringstream nis_buf, err_buf;
                vtvl::sim::CsvNavigation nav(nullptr, &nis_buf, &err_buf, i, 10);
                const auto res = vtvl::sim::run_simulation(sc, nullptr, nullptr, &nav);
                double cutoff_t = -1.0;
                const char* reason = "none";
                for (const auto& e : res.events) {
                    if (e.name.find("-> Coast:") != std::string::npos && cutoff_t < 0.0) {
                        cutoff_t = e.t_s;
                        reason = e.name.find("reserve") != std::string::npos ? "reserve" : "apogee";
                    }
                }
                const auto& td = res.touchdown;
                const double deg = 180.0 / std::numbers::pi;
                const double usable_end = res.final_state.m_kg - sc.vehicle.dry_mass_kg - sc.vehicle.propellant_residual_kg;
                const auto fs = vtvl::sim::summarize_faults(sc, res.events);
                // The class only (before the first ':'), safe for CSV.
                std::string fclass = fs.classification.substr(0, fs.classification.find(':'));
                char line[640];
                std::snprintf(line, sizeof line,
                              "%d,%lld,%s,%.17g,%.17g,%d,%.17g,%s,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d,%d,%.9g,%d,%.9g,%s,%d,%d\n", i,
                              static_cast<long long>(sc.seed), res.termination.c_str(), res.t_end_s, res.apogee_m,
                              res.rejected_commands, cutoff_t, reason, td.vertical_speed_m_s, td.horizontal_speed_m_s,
                              td.tilt_rad * deg, td.body_rate_rad_s * deg, td.miss_distance_m(), td.max_compression_m,
                              td.bottomed_out ? 1 : 0, td.within_limits ? 1 : 0, usable_end, fs.detected ? 1 : 0,
                              fs.latency_s(), fclass.empty() ? "none" : fclass.c_str(), fs.false_alarms,
                              fs.dispersion_detections);
                runs_file << line;
                const auto strip = [i](const std::string& text) {
                    return i == 0 ? text : text.substr(text.find('\n') + 1);
                };
                nis_file << strip(nis_buf.str());
                err_file << strip(err_buf.str());
            }
            std::printf("monte carlo: %d runs, seeds %lld..%lld, written to %s\n", n,
                        static_cast<long long>(seed0), static_cast<long long>(seed0 + n - 1), dir.string().c_str());
            return 0;
        }
        if (mode == "--imu-static") {
            // V-15: IMU output for a vehicle standing still on the pad for the given
            // number of seconds (default 3600). Same sensor model code as a run.
            const vtvl::sim::Scenario sc = vtvl::sim::load_scenario(scenario_file);
            const double seconds = (argc >= 4) ? std::stod(argv[3]) : 3600.0;
            const double h = static_cast<double>(sc.tick_us) / 1.0e6;
            vtvl::sensors::SensorSuite suite(sc.vehicle.sensors, static_cast<std::uint64_t>(sc.seed));
            vtvl::world::VehicleState y = sc.initial;
            vtvl::world::DynamicsContext ctx;
            ctx.gravity = &sc.gravity;
            ctx.atmosphere = &sc.atmosphere;
            ctx.aero = &sc.vehicle.aero;
            ctx.engine = &sc.vehicle.engine;
            ctx.mass_model = &sc.vehicle.mass_model;
            ctx.dry_mass_kg = sc.vehicle.dry_mass_kg;
            ctx.on_pad = true;
            struct Imu : vtvl::sensors::MeasurementSink {
                void record(const vtvl::sensors::MeasurementRecord& m) override {
                    if (m.sensor == "imu") {
                        std::printf("%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", m.t_meas_s, m.values[0],
                                    m.values[1], m.values[2], m.values[3], m.values[4], m.values[5]);
                    }
                }
            } out;
            std::printf("t_meas_s,dv_x,dv_y,dv_z,dtheta_x,dtheta_y,dtheta_z\n");
            const auto n = static_cast<std::int64_t>(std::llround(seconds / h));
            const vtvl::world::ForceReport f = vtvl::world::evaluate_forces(y, ctx);
            const vtvl::core::Vec3 g = vtvl::world::gravity_L(sc.gravity, y.r_L);
            for (std::int64_t k = 0; k <= n; ++k) {
                suite.sample(k, static_cast<double>(k) * h, y, f, 0.0, 0.0, &out);
                suite.accumulate(y, y, g, g, h);
            }
            return 0;
        }
        if (mode == "--mass-properties") {
            // Model M-7 at 11 propellant loads, for V-09 (compared by
            // python/tests/test_mass_properties.py with python/vtvl/vehicle_h1.py).
            const vtvl::sim::Scenario sc = vtvl::sim::load_scenario(scenario_file);
            std::printf("propellant_kg,mass_kg,x_cm_m,j_roll,j_transverse,dx_cm_dm,dj_roll_dm,dj_transverse_dm\n");
            for (int i = 0; i <= 10; ++i) {
                const double mp = sc.vehicle.propellant_capacity_kg * i / 10.0;
                const auto p = vtvl::world::mass_properties(sc.vehicle.mass_model, mp);
                std::printf("%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", mp, p.mass_kg, p.x_cm_m, p.j_roll,
                            p.j_transverse, p.dx_cm_dm, p.dj_roll_dm, p.dj_transverse_dm);
            }
            return 0;
        }
        const bool files = mode == "--out" && argc >= 4;
        if (!files && mode != "--stream-only") {
            return usage();
        }
        if (!files && !stream) {
            return usage();
        }
        const std::filesystem::path run_dir = files ? argv[3] : "";
        vtvl::sim::Scenario scenario = vtvl::sim::load_scenario(scenario_file);
        sil.apply(scenario);
        // Phase 10c: with --stream, standard output carries the stream only, so the
        // summary goes to standard error.
        std::FILE* info = stream ? stderr : stdout;
        if (stream) {
#ifdef _WIN32
            _setmode(_fileno(stdout), _O_BINARY);  // no newline translation in the stream
#endif
        }
        if (!files) {
            vtvl::sim::StreamWriter live(stdout, scenario, nullptr, nullptr);
            const vtvl::sim::RunResult result = vtvl::sim::run_simulation(scenario, &live, nullptr, &live);
            live.finish(result);
            std::fprintf(info, "termination   %s at t = %.3f s (streamed, no files)\n", result.termination.c_str(),
                         result.t_end_s);
            return 0;
        }
        std::filesystem::create_directories(run_dir);

        std::ofstream csv(run_dir / "telemetry.csv", std::ios::binary);
        vtvl::sim::CsvTelemetry sink(csv);
        const bool realistic = scenario.sensor_mode == vtvl::sim::SensorMode::Realistic;
        std::ofstream meas_file, nav_file, nis_file, err_file;
        std::unique_ptr<vtvl::sim::CsvMeasurements> meas;
        std::unique_ptr<vtvl::sim::CsvNavigation> nav;
        if (realistic) {
            meas_file.open(run_dir / "measurements.csv", std::ios::binary);
            meas = std::make_unique<vtvl::sim::CsvMeasurements>(meas_file);
            nav_file.open(run_dir / "navigation.csv", std::ios::binary);
            nis_file.open(run_dir / "nis.csv", std::ios::binary);
            err_file.open(run_dir / "nav_errors.csv", std::ios::binary);
            nav = std::make_unique<vtvl::sim::CsvNavigation>(&nav_file, &nis_file, &err_file);
        }
        // Phase 10a: the replay file for the viewer, recorded alongside the CSV files.
        vtvl::sim::ReplayRecorder replay(&sink, nav.get());
        std::unique_ptr<vtvl::sim::StreamWriter> live;
        if (stream) {
            live = std::make_unique<vtvl::sim::StreamWriter>(stdout, scenario, &replay, &replay);
        }
        vtvl::sim::TelemetrySink* tel_sink = live ? static_cast<vtvl::sim::TelemetrySink*>(live.get()) : &replay;
        vtvl::sim::NavigationSink* nav_sink = live ? static_cast<vtvl::sim::NavigationSink*>(live.get()) : &replay;
        const vtvl::sim::RunResult result = vtvl::sim::run_simulation(scenario, tel_sink, meas.get(), nav_sink);
        if (live) {
            live->finish(result);
        }
        std::ofstream json(run_dir / "run.json", std::ios::binary);
        vtvl::sim::write_run_json(json, scenario, result);
        std::ofstream replay_file(run_dir / "replay.json", std::ios::binary);
        replay.write(replay_file, scenario, result);

        std::fprintf(info, "scenario      %s (vehicle %s)\n", scenario.name.c_str(), scenario.vehicle.name.c_str());
        std::fprintf(info, "termination   %s at t = %.3f s\n", result.termination.c_str(), result.t_end_s);
        std::fprintf(info, "apogee        %.1f m\n", result.apogee_m);
        std::fprintf(info, "final speed   %.2f m/s (vertical %.2f m/s)\n", vtvl::core::norm(result.final_state.v_L),
                    result.final_state.v_L.z);
        std::fprintf(info, "final tilt    %.2f deg; horizontal position (%.2f, %.2f) m\n",
                    vtvl::core::tilt_from_vertical(result.final_state.q_LB) * 180.0 / std::numbers::pi,
                    result.final_state.r_L.x, result.final_state.r_L.y);
        if (result.touchdown.occurred) {
            const auto& td = result.touchdown;
            std::fprintf(info, "touchdown     t %.3f s: descent %.2f m/s, horizontal %.2f m/s, tilt %.2f deg, rate %.2f deg/s, "
                        "miss %.2f m\n",
                        td.t_s, td.vertical_speed_m_s, td.horizontal_speed_m_s, td.tilt_rad * 180.0 / std::numbers::pi,
                        td.body_rate_rad_s * 180.0 / std::numbers::pi, td.miss_distance_m());
            if (!td.outcome.empty()) {
                std::fprintf(info, "landing       %s; max leg compression %.3f m%s; %s\n", td.outcome.c_str(),
                            td.max_compression_m, td.bottomed_out ? " (BOTTOMED OUT)" : "",
                            td.within_limits ? "within touchdown limits" : "OUTSIDE touchdown limits");
            }
        }
        std::fprintf(info, "events        ");
        for (const auto& e : result.events) {
            std::fprintf(info, "%s@%.3fs  ", e.name.c_str(), e.t_s);
        }
        std::fprintf(info, "\ntruth_access  %s (%s sensors)\n", scenario.truth_access ? "true" : "false",
                    realistic ? "realistic" : "ideal test-mode");
        std::fprintf(info, "output        %s\n", run_dir.string().c_str());
        return 0;
    } catch (const vtvl::sim::ConfigError& e) {
        std::cerr << "configuration error: " << e.what() << '\n';
        return 1;
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << '\n';
        return 3;
    }
}
