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

#include <array>
#include <ostream>
#include <vector>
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

// Phase 10a (P10-02): the replay file for the viewer. Records every telemetry row
// (the logging rate, 50 Hz) and the navigation estimate, forwarding both to the
// sinks it wraps (either may be null), then writes replay.json: schema
// "vtvl-replay" version 1, the vehicle geometry from the vehicle file, events,
// touchdown, and one array per quantity. The viewer only interpolates between these
// samples (VIS-01). Schema: docs/MATHEMATICAL_MODEL.md section 24.
class ReplayRecorder : public TelemetrySink, public NavigationSink {
public:
    ReplayRecorder(TelemetrySink* telemetry, NavigationSink* navigation)
        : telemetry_(telemetry), navigation_(navigation) {}
    void row(const TelemetryRow& r) override;
    void record(const NavRecord& r) override;
    void write(std::ostream& out, const Scenario& sc, const RunResult& res) const;
    [[nodiscard]] std::size_t samples() const { return rows_.size(); }

private:
    struct Sample {
        double t_s, x_cm_m, eta, thrust_n, gimbal_pitch_rad, gimbal_yaw_rad, propellant_kg, tilt_deg;
        int phase, engine_mode, legs_in_contact;
        core::Vec3 r_L, v_L, wind_L;
        core::Quaternion q_LB;
        std::array<double, world::kMaxLegs> compression_m;
    };
    struct Estimate {
        double t_s;
        core::Vec3 r_L;
        core::Quaternion q_LB;
    };
    TelemetrySink* telemetry_;
    NavigationSink* navigation_;
    std::vector<Sample> rows_;
    std::vector<Estimate> estimates_;
};

}  // namespace vtvl::sim
