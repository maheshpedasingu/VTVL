// vtvl_sim - headless simulation runner (requirement SIM-01).
//
// Usage:
//   vtvl_sim <scenario.toml> --out <run_dir>     run, write telemetry.csv + run.json
//   vtvl_sim <scenario.toml> --print-config      print every parsed value (used by the
//                                                  Python test that checks the parser
//                                                  against Python's tomllib)
// Exit codes: 0 success, 1 configuration error, 2 usage error, 3 other error.

#include <cstddef>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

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
                 "       vtvl_sim <scenario.toml> --print-config\n";
    return 2;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        return usage();
    }
    const std::filesystem::path scenario_file = argv[1];
    const std::string mode = argv[2];
    try {
        if (mode == "--print-config") {
            const auto scenario_doc = vtvl::sim::TomlDocument::parse_file(scenario_file);
            print_document(scenario_doc, "scenario");
            const auto vehicle_path = scenario_file.parent_path() / scenario_doc.string("vehicle_file");
            print_document(vtvl::sim::TomlDocument::parse_file(vehicle_path), "vehicle");
            return 0;
        }
        if (mode != "--out" || argc < 4) {
            return usage();
        }
        const std::filesystem::path run_dir = argv[3];
        const vtvl::sim::Scenario scenario = vtvl::sim::load_scenario(scenario_file);
        std::filesystem::create_directories(run_dir);

        std::ofstream csv(run_dir / "telemetry.csv", std::ios::binary);
        vtvl::sim::CsvTelemetry sink(csv);
        const vtvl::sim::RunResult result = vtvl::sim::run_simulation(scenario, &sink);
        std::ofstream json(run_dir / "run.json", std::ios::binary);
        vtvl::sim::write_run_json(json, scenario, result);

        std::printf("scenario      %s (vehicle %s)\n", scenario.name.c_str(), scenario.vehicle.name.c_str());
        std::printf("termination   %s at t = %.3f s\n", result.termination.c_str(), result.t_end_s);
        std::printf("apogee        %.1f m\n", result.apogee_m);
        std::printf("final speed   %.2f m/s (vertical %.2f m/s)\n", vtvl::core::norm(result.final_state.v_L),
                    result.final_state.v_L.z);
        std::printf("events        ");
        for (const auto& e : result.events) {
            std::printf("%s@%.3fs  ", e.name.c_str(), e.t_s);
        }
        std::printf("\ntruth_access  %s (Phase 2: ideal test-mode sensor)\n",
                    scenario.truth_access ? "true" : "false");
        std::printf("output        %s\n", run_dir.string().c_str());
        return 0;
    } catch (const vtvl::sim::ConfigError& e) {
        std::cerr << "configuration error: " << e.what() << '\n';
        return 1;
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << '\n';
        return 3;
    }
}
