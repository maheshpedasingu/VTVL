// flight_computer.cpp - see flight_computer.hpp.
#include "sim/flight_computer.hpp"

#include <cstdio>
#include <exception>
#include <stdexcept>
#include <vector>

#include "fsw/fsw_wire.hpp"
#include "interfaces/wire.hpp"
#include "sim/child_process.hpp"
#include "sim/scenario.hpp"

namespace vtvl::sim {

InProcessComputer::InProcessComputer(const Scenario& sc)
    : fsw_(sc.program, sc.vehicle.navigation, sc.fsw_options()) {}

FlightComputerStep InProcessComputer::step(const interfaces::SensorPacket& packet) {
    FlightComputerStep s;
    const auto up = interfaces::decode_sensor(interfaces::encode(packet));
    if (!up.ok) {
        throw std::logic_error("sensor packet failed its own wire round trip: " + up.error);
    }
    fsw::FswOutput out;
    try {
        out = fsw_.step(up.value);
    } catch (const std::exception& ex) {
        s.failed = true;
        s.failure = ex.what();
        return s;
    }
    auto down = fsw::decode_reply(fsw::encode_reply(out));
    if (!down.ok) {
        throw std::logic_error("reply failed its own wire round trip: " + down.error);
    }
    s.out = std::move(down.value);
    return s;
}

FlightComputerStep InProcessComputer::test_command(const interfaces::TestCommand& command) {
    FlightComputerStep s;
    const auto up = interfaces::decode_test_command(interfaces::encode(command));
    if (!up.ok) {
        throw std::logic_error("test command failed its own wire round trip: " + up.error);
    }
    const auto down = interfaces::decode_test_ack(interfaces::encode_test_ack(fsw_.test_command(up.value)));
    if (!down.ok) {
        throw std::logic_error("test acknowledgement failed its own wire round trip: " + down.error);
    }
    s.out.events = down.value;
    return s;
}

namespace {

constexpr std::chrono::duration<double> kStartupDeadline{20.0};

// Reads one whole frame; on success `frame` holds it and the result is empty.
std::string read_frame(ChildProcess& child, std::chrono::duration<double> deadline,
                       std::vector<std::uint8_t>& frame, interfaces::MessageType& type) {
    const auto end = std::chrono::steady_clock::now() + deadline;
    std::vector<std::uint8_t> header;
    switch (child.read_exact(12, deadline, header)) {
        case ChildProcess::ReadStatus::Timeout:
            return "deadline";
        case ChildProcess::ReadStatus::Closed:
            return "closed";
        case ChildProcess::ReadStatus::Ok:
            break;
    }
    const auto h = interfaces::wire::read_header(header.data());
    if (!h.error.empty()) {
        return "bad message: " + h.error;
    }
    std::vector<std::uint8_t> rest;
    const std::chrono::duration<double> left = end - std::chrono::steady_clock::now();
    switch (child.read_exact(h.rest, left.count() > 0.0 ? left : std::chrono::duration<double>(0.0), rest)) {
        case ChildProcess::ReadStatus::Timeout:
            return "deadline";
        case ChildProcess::ReadStatus::Closed:
            return "closed";
        case ChildProcess::ReadStatus::Ok:
            break;
    }
    frame = std::move(header);
    frame.insert(frame.end(), rest.begin(), rest.end());
    type = h.type;
    return {};
}

}  // namespace

ProcessComputer::ProcessComputer(const Scenario& sc, const std::filesystem::path& program,
                                 const std::vector<std::string>& extra_args)
    : deadline_(sc.fsw_deadline_s) {
    std::vector<std::string> args{sc.scenario_path.string()};
    args.insert(args.end(), extra_args.begin(), extra_args.end());
    child_ = std::make_unique<ChildProcess>(program, args);
    std::vector<std::uint8_t> frame;
    interfaces::MessageType type{};
    const std::string err = read_frame(*child_, kStartupDeadline, frame, type);
    if (!err.empty()) {
        child_->kill();
        throw std::runtime_error("flight-software process did not start (" + err + "): " + program.string());
    }
    if (type == interfaces::MessageType::Failure) {
        const auto f = interfaces::decode_failure(frame);
        throw std::runtime_error("flight-software process could not load the scenario: " +
                                 (f.ok ? f.value : f.error));
    }
    const auto hello = interfaces::decode_hello(frame);
    if (!hello.ok) {
        child_->kill();
        throw std::runtime_error("flight-software process sent a bad hello: " + hello.error);
    }
    if (hello.value.scenario_hash != sc.scenario_hash || hello.value.vehicle_hash != sc.vehicle_hash) {
        child_->kill();
        throw std::runtime_error(
            "flight-software process loaded a different scenario or vehicle file than the simulator (the "
            "files changed, or the simulator's scenario was modified in memory)");
    }
}

ProcessComputer::~ProcessComputer() = default;

FlightComputerStep ProcessComputer::step(const interfaces::SensorPacket& packet) {
    return exchange(interfaces::encode(packet), interfaces::MessageType::Reply);
}

FlightComputerStep ProcessComputer::test_command(const interfaces::TestCommand& command) {
    return exchange(interfaces::encode(command), interfaces::MessageType::TestAck);
}

// Sends one request and waits (command deadline) for the expected answer, or a Failure.
FlightComputerStep ProcessComputer::exchange(const std::vector<std::uint8_t>& request,
                                             interfaces::MessageType expected) {
    FlightComputerStep s;
    if (dead_) {
        s.failed = true;
        s.failure = "flight-software process already stopped";
        return s;
    }
    const auto fail = [&](std::string why) {
        dead_ = true;
        child_->kill();
        s.failed = true;
        s.failure = std::move(why);
        return s;
    };
    if (!child_->write(request)) {
        return fail("flight-software process ended (its input is closed)");
    }
    std::vector<std::uint8_t> frame;
    interfaces::MessageType type{};
    const std::string err = read_frame(*child_, deadline_, frame, type);
    if (err == "deadline") {
        char buf[96];
        std::snprintf(buf, sizeof buf, "no reply within the %.3f s command deadline (process stopped)",
                      deadline_.count());
        return fail(buf);
    }
    if (err == "closed") {
        const int code = child_->wait(std::chrono::seconds(1));
        return fail("flight-software process ended without a reply (exit code " + std::to_string(code) + ")");
    }
    if (!err.empty()) {
        return fail(err);
    }
    if (type == interfaces::MessageType::Failure) {
        const auto f = interfaces::decode_failure(frame);
        return fail(f.ok ? f.value : "bad failure message: " + f.error);
    }
    if (expected == interfaces::MessageType::TestAck) {
        auto ack = interfaces::decode_test_ack(frame);
        if (!ack.ok) {
            return fail("bad test acknowledgement: " + ack.error);
        }
        s.out.events = std::move(ack.value);
        return s;
    }
    auto reply = fsw::decode_reply(frame);
    if (!reply.ok) {
        return fail("bad reply: " + reply.error);
    }
    s.out = std::move(reply.value);
    return s;
}

std::unique_ptr<FlightComputer> make_flight_computer(const Scenario& sc) {
    if (!sc.fsw_process.empty()) {
        return std::make_unique<ProcessComputer>(sc, sc.fsw_process, sc.fsw_process_args);
    }
    return std::make_unique<InProcessComputer>(sc);
}

}  // namespace vtvl::sim
