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
#include <cstdio>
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

// Phase 10a/10c: one logged sample as the viewer sees it, and a navigation estimate.
struct ReplaySample {
    double t_s{0}, x_cm_m{0}, eta{0}, thrust_n{0}, gimbal_pitch_rad{0}, gimbal_yaw_rad{0}, propellant_kg{0},
        tilt_deg{0};
    int phase{0}, engine_mode{0}, legs_in_contact{0};
    core::Vec3 r_L{}, v_L{}, wind_L{};
    core::Quaternion q_LB{};
    std::array<double, world::kMaxLegs> compression_m{};
};
struct ReplayEstimate {
    double t_s{0};
    core::Vec3 r_L{};
    core::Quaternion q_LB{};
};
[[nodiscard]] ReplaySample replay_sample(const TelemetryRow& r);
// The series names of the replay (and the column order of the live stream).
[[nodiscard]] std::vector<std::string> replay_columns(int legs);
// One sample's values in that order, written as JSON numbers (null for no estimate).
void replay_values(const ReplaySample& s, const ReplayEstimate* e, int legs, std::vector<std::string>& out);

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
    void event(const SimEvent& e) override;
    void record(const NavRecord& r) override;
    void write(std::ostream& out, const Scenario& sc, const RunResult& res) const;
    [[nodiscard]] std::size_t samples() const { return rows_.size(); }

private:
    TelemetrySink* telemetry_;
    NavigationSink* navigation_;
    std::vector<ReplaySample> rows_;
    std::vector<ReplayEstimate> estimates_;
};

// Phase 10c (P10-06): the live stream, one JSON object per line ("vtvl-stream" v1):
// a header (as replay.json without the series, plus the column names), then each
// sample and each event as the simulation produces them, then an end record.
// A sample is written once the next one arrives (or at the end), so its estimate is
// the same as in replay.json. Forwards everything to the sinks it wraps. Writing only:
// if the reader is slow the write blocks, which delays but never changes the run
// (VIS-07).
class StreamWriter : public TelemetrySink, public NavigationSink {
public:
    StreamWriter(std::FILE* out, const Scenario& sc, TelemetrySink* telemetry, NavigationSink* navigation);
    void row(const TelemetryRow& r) override;
    void event(const SimEvent& e) override;
    void record(const NavRecord& r) override;
    void finish(const RunResult& res);  // the last sample and the end record

private:
    void emit_pending();
    void line(const std::string& s);
    std::FILE* out_;
    int legs_;
    TelemetrySink* telemetry_;
    NavigationSink* navigation_;
    bool pending_{false};
    ReplaySample pending_sample_{};
    ReplayEstimate estimate_{};
    bool have_estimate_{false};
    std::vector<ReplayEstimate> queue_;  // estimates newer than the pending sample
    std::vector<std::string> values_;
};

}  // namespace vtvl::sim
