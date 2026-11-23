// child_process.hpp - start a program with pipes to its standard input and output,
// read from it with a deadline, and stop it (Phase 9b, software in the loop).
//
// Platform layer: POSIX (posix_spawn, pipes) and Windows (CreateProcessW, anonymous
// pipes). The child's standard error is the parent's. Reading runs on a background
// thread that moves bytes into a buffer, so a read can wait with a wall-clock
// deadline on every platform (anonymous pipes on Windows have no timeouts).
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace vtvl::sim {

class ChildProcess {
public:
    enum class ReadStatus { Ok, Timeout, Closed };

    // Starts `program` with `args` (not including the program itself). Throws
    // std::runtime_error if it cannot be started.
    ChildProcess(const std::filesystem::path& program, const std::vector<std::string>& args);
    ~ChildProcess();  // closes the pipes, waits up to 2 s for the child, then kills it
    ChildProcess(const ChildProcess&) = delete;
    ChildProcess& operator=(const ChildProcess&) = delete;

    // Writes all bytes; false if the child has closed its input (e.g. it ended).
    [[nodiscard]] bool write(const std::vector<std::uint8_t>& bytes);
    // Reads exactly n bytes into out, waiting at most `timeout` in total.
    [[nodiscard]] ReadStatus read_exact(std::size_t n, std::chrono::duration<double> timeout,
                                        std::vector<std::uint8_t>& out);
    // Stops the child at once (used after a missed deadline).
    void kill();
    // Waits up to `timeout` for the child to end; its exit code, or -1 if still running.
    int wait(std::chrono::duration<double> timeout);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    std::thread reader_;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<std::uint8_t> buffer_;
    bool closed_{false};
    void read_loop();
};

}  // namespace vtvl::sim
