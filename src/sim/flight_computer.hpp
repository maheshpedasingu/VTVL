// flight_computer.hpp - the simulator's view of the flight computer (Phase 9b).
//
// The executive hands over a sensor packet and gets back the flight software's reply
// (command and telemetry), or a failure. Two implementations, the same messages:
//
//   InProcessComputer  the flight software runs in this process; every packet and
//                      reply is encoded and decoded (the loopback of Phase 9a).
//   ProcessComputer    the flight software runs in its own program (vtvl_fsw),
//                      started with the scenario file and fed through pipes
//                      (software in the loop, SIL).
//
// In both, a flight-software error becomes a failure with the error's text, so the
// two give the same events (FM-12). ProcessComputer adds the command deadline
// (FM-08): no valid reply within the deadline is a failure too, and the process is
// stopped.
#pragma once

#include <chrono>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "fsw/flight_software.hpp"
#include "interfaces/packets.hpp"
#include "interfaces/wire.hpp"

namespace vtvl::sim {

struct Scenario;
class ChildProcess;

struct FlightComputerStep {
    bool failed{false};
    std::string failure;  // why, when failed
    fsw::FswOutput out;
};

class FlightComputer {
public:
    virtual ~FlightComputer() = default;
    [[nodiscard]] virtual FlightComputerStep step(const interfaces::SensorPacket& packet) = 0;
    // A test command (FM-11); its events are in out.events (the command is unused).
    [[nodiscard]] virtual FlightComputerStep test_command(const interfaces::TestCommand& command) = 0;
};

class InProcessComputer final : public FlightComputer {
public:
    explicit InProcessComputer(const Scenario& sc);
    [[nodiscard]] FlightComputerStep step(const interfaces::SensorPacket& packet) override;
    [[nodiscard]] FlightComputerStep test_command(const interfaces::TestCommand& command) override;

private:
    fsw::FlightSoftware fsw_;
};

class ProcessComputer final : public FlightComputer {
public:
    // Starts `program` with the scenario's file and waits (startup deadline) for its
    // Hello; throws std::runtime_error if it cannot start, does not answer, or loaded
    // a different scenario or vehicle file than `sc`.
    ProcessComputer(const Scenario& sc, const std::filesystem::path& program,
                    const std::vector<std::string>& extra_args = {});
    ~ProcessComputer() override;
    [[nodiscard]] FlightComputerStep step(const interfaces::SensorPacket& packet) override;
    [[nodiscard]] FlightComputerStep test_command(const interfaces::TestCommand& command) override;

private:
    FlightComputerStep exchange(const std::vector<std::uint8_t>& request, interfaces::MessageType expected);
    std::unique_ptr<ChildProcess> child_;
    std::chrono::duration<double> deadline_;
    bool dead_{false};
};

// The flight computer for a scenario: a process if sc.fsw_process is set, else in-process.
[[nodiscard]] std::unique_ptr<FlightComputer> make_flight_computer(const Scenario& sc);

}  // namespace vtvl::sim
