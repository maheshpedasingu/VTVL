// vtvl_fsw - the flight software as its own program (Phase 9b, software in the loop).
//
// Usage: vtvl_fsw <scenario.toml> [--test-hang-at N] [--test-exit-at N] [--test-throw-at N]
//
// Started by the simulator (vtvl_sim --fsw-process). It loads the scenario, builds the
// flight software from its flight-software parts only (program, navigation settings,
// flight-software options: the same call as the in-process executive), and sends a
// Hello with the hashes of the files it loaded. Then, for each sensor packet on
// standard input, it sends one reply (command and telemetry) on standard output. End
// of input: it exits with code 0. A flight-software error: it sends a Failure with the
// error's text and exits with code 3. A test command (Phase 9c, FM-11) is answered with
// a TestAck carrying the events it caused; the flight software decides whether to
// accept it (test mode).
//
// Test hooks of this program only, for requirement FM-08 (they never reach the flight
// software): --test-hang-at N stops answering at the N-th packet (as a hung flight
// computer); --test-exit-at N exits with code 4 at the N-th packet without a reply (a
// crashed one); --test-throw-at N throws an exception where the flight software runs,
// at the N-th packet (its error path: a Failure with the text).
//
// Standard output carries only frames; diagnostics go to standard error.

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif

#include "fsw/flight_software.hpp"
#include "fsw/fsw_wire.hpp"
#include "interfaces/wire.hpp"
#include "sim/scenario.hpp"

namespace {

bool read_exact(std::uint8_t* p, std::size_t n) {
    return n == 0 || std::fread(p, 1, n, stdin) == n;
}

bool send(const std::vector<std::uint8_t>& bytes) {
    return std::fwrite(bytes.data(), 1, bytes.size(), stdout) == bytes.size() && std::fflush(stdout) == 0;
}

long long arg_value(int argc, char** argv, const char* name) {
    for (int i = 2; i + 1 < argc; ++i) {
        if (std::strcmp(argv[i], name) == 0) {
            return std::atoll(argv[i + 1]);
        }
    }
    return -1;
}

}  // namespace

int main(int argc, char** argv) {
#ifdef _WIN32
    // Frames are binary: no newline translation on the pipes.
    _setmode(_fileno(stdin), _O_BINARY);
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    if (argc < 2) {
        std::fprintf(stderr, "usage: vtvl_fsw <scenario.toml> [--test-hang-at N] [--test-exit-at N] [--test-throw-at N]\n");
        return 2;
    }
    const long long hang_at = arg_value(argc, argv, "--test-hang-at");
    const long long exit_at = arg_value(argc, argv, "--test-exit-at");
    const long long throw_at = arg_value(argc, argv, "--test-throw-at");

    vtvl::sim::Scenario sc;
    try {
        sc = vtvl::sim::load_scenario(argv[1]);
    } catch (const std::exception& ex) {
        (void)send(vtvl::interfaces::encode_failure(std::string("configuration: ") + ex.what()));
        return 1;
    }
    // Only these three parts reach the flight software (as in the in-process executive).
    vtvl::fsw::FlightSoftware fsw(sc.program, sc.vehicle.navigation, sc.fsw_options());
    if (!send(vtvl::interfaces::encode(vtvl::interfaces::Hello{sc.scenario_hash, sc.vehicle_hash}))) {
        return 3;
    }

    long long count = 0;
    for (;;) {
        std::vector<std::uint8_t> frame(12);
        if (!read_exact(frame.data(), 12)) {
            return 0;  // end of input: the simulator is done
        }
        const auto h = vtvl::interfaces::wire::read_header(frame.data());
        if (!h.error.empty()) {
            (void)send(vtvl::interfaces::encode_failure("bad message from the simulator: " + h.error));
            return 3;
        }
        frame.resize(12 + h.rest);
        if (!read_exact(frame.data() + 12, h.rest)) {
            return 0;
        }
        if (h.type == vtvl::interfaces::MessageType::TestCommand) {  // FM-11
            const auto tc = vtvl::interfaces::decode_test_command(frame);
            if (!tc.ok) {
                (void)send(vtvl::interfaces::encode_failure("bad test command: " + tc.error));
                return 3;
            }
            if (!send(vtvl::interfaces::encode_test_ack(fsw.test_command(tc.value)))) {
                return 3;
            }
            continue;
        }
        const auto packet = vtvl::interfaces::decode_sensor(frame);
        if (!packet.ok) {
            (void)send(vtvl::interfaces::encode_failure("bad sensor packet: " + packet.error));
            return 3;
        }
        ++count;
        if (count == exit_at) {
            return 4;
        }
        if (count == hang_at) {
            for (;;) {
                std::this_thread::sleep_for(std::chrono::seconds(1));
            }
        }
        vtvl::fsw::FswOutput out;
        try {
            if (count == throw_at) {
                throw std::runtime_error("test exception (--test-throw-at)");
            }
            out = fsw.step(packet.value);
        } catch (const std::exception& ex) {
            (void)send(vtvl::interfaces::encode_failure(ex.what()));
            return 3;
        }
        if (!send(vtvl::fsw::encode_reply(out))) {
            return 3;
        }
    }
}
