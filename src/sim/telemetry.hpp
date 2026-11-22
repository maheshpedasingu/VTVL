// telemetry.hpp - telemetry output (requirement TLM-01).
//
// Two files per run:
//   telemetry.csv  one row per telemetry period, full double precision (%.17g)
//                  so the file is a bit-exact record (needed for V-13)
//   measurements.csv  (realistic sensors only) one row per sensor measurement, kept
//                  separate from the truth in telemetry.csv (requirement SEN-06)
//   navigation.csv (realistic sensors) the flight software's estimate and its
//                  1-sigma uncertainties, at the flight-software rate
//   nis.csv        (realistic sensors) every measurement update: NIS, dof, accepted
//   nav_errors.csv (realistic sensors) estimate minus truth and NEES; an ANALYSIS
//                  file (it needs the truth), kept apart from the estimate itself
//   run.json       metadata: schema, versions, file hashes, seed, the truth-access
//                  flag, termination and events. No wall-clock time is written,
//                  so two identical runs produce identical files.
#pragma once

#include <ostream>
#include <string>

#include "sim/executive.hpp"
#include "sim/scenario.hpp"

namespace vtvl::sim {

class CsvTelemetry : public TelemetrySink {
public:
    explicit CsvTelemetry(std::ostream& out);
    void row(const TelemetryRow& r) override;

private:
    std::ostream& out_;
};

class CsvMeasurements : public sensors::MeasurementSink {
public:
    explicit CsvMeasurements(std::ostream& out);
    void record(const sensors::MeasurementRecord& m) override;

private:
    std::ostream& out_;
};

// Writes navigation.csv, nis.csv and nav_errors.csv. `run` is prefixed to every
// row when >= 0 (Monte Carlo campaigns); `decimate` keeps every n-th frame.
class CsvNavigation : public NavigationSink {
public:
    CsvNavigation(std::ostream* estimates, std::ostream* nis, std::ostream* errors, int run = -1, int decimate = 1);
    void record(const NavRecord& r) override;

private:
    std::ostream* est_;
    std::ostream* nis_;
    std::ostream* err_;
    int run_;
    int decimate_;
    long count_{0};
};

void write_run_json(std::ostream& out, const Scenario& sc, const RunResult& res);

}  // namespace vtvl::sim
