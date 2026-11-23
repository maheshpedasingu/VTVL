// child_process.cpp - see child_process.hpp.
#include "sim/child_process.hpp"

#include <stdexcept>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <cerrno>
#include <csignal>
#include <fcntl.h>
#include <spawn.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
extern char** environ;
#endif

namespace vtvl::sim {

#ifdef _WIN32

namespace {

// Quotes one argument for CreateProcessW's command line (the rules of
// CommandLineToArgvW: backslashes are literal except before a quote).
std::wstring quote(const std::wstring& arg) {
    std::wstring out = L"\"";
    std::size_t backslashes = 0;
    for (wchar_t ch : arg) {
        if (ch == L'\\') {
            ++backslashes;
            continue;
        }
        if (ch == L'"') {
            out.append(backslashes * 2 + 1, L'\\');
        } else {
            out.append(backslashes, L'\\');
        }
        backslashes = 0;
        out.push_back(ch);
    }
    out.append(backslashes * 2, L'\\');
    out.push_back(L'"');
    return out;
}

std::wstring widen(const std::string& s) {
    return std::filesystem::path(s).wstring();  // UTF-8 / ANSI to UTF-16 via the library
}

}  // namespace

struct ChildProcess::Impl {
    HANDLE process{nullptr};
    HANDLE to_child{nullptr};    // parent writes: child's stdin
    HANDLE from_child{nullptr};  // parent reads: child's stdout
};

ChildProcess::ChildProcess(const std::filesystem::path& program, const std::vector<std::string>& args)
    : impl_(std::make_unique<Impl>()) {
    SECURITY_ATTRIBUTES sa{};
    sa.nLength = sizeof sa;
    sa.bInheritHandle = TRUE;
    HANDLE child_in_read = nullptr, child_out_write = nullptr;
    if (!CreatePipe(&child_in_read, &impl_->to_child, &sa, 0) ||
        !CreatePipe(&impl_->from_child, &child_out_write, &sa, 0)) {
        throw std::runtime_error("cannot create pipes for the flight-software process");
    }
    // Only the child's ends are inherited.
    SetHandleInformation(impl_->to_child, HANDLE_FLAG_INHERIT, 0);
    SetHandleInformation(impl_->from_child, HANDLE_FLAG_INHERIT, 0);

    std::wstring cmd = quote(program.wstring());
    for (const auto& a : args) {
        cmd += L" " + quote(widen(a));
    }
    STARTUPINFOW si{};
    si.cb = sizeof si;
    si.dwFlags = STARTF_USESTDHANDLES;
    si.hStdInput = child_in_read;
    si.hStdOutput = child_out_write;
    si.hStdError = GetStdHandle(STD_ERROR_HANDLE);
    PROCESS_INFORMATION pi{};
    const BOOL ok = CreateProcessW(program.wstring().c_str(), cmd.data(), nullptr, nullptr, TRUE, 0, nullptr,
                                   nullptr, &si, &pi);
    CloseHandle(child_in_read);
    CloseHandle(child_out_write);
    if (!ok) {
        CloseHandle(impl_->to_child);
        CloseHandle(impl_->from_child);
        throw std::runtime_error("cannot start the flight-software process: " + program.string());
    }
    CloseHandle(pi.hThread);
    impl_->process = pi.hProcess;
    reader_ = std::thread([this] { read_loop(); });
}

void ChildProcess::read_loop() {
    std::uint8_t chunk[8192];
    for (;;) {
        DWORD got = 0;
        if (!ReadFile(impl_->from_child, chunk, static_cast<DWORD>(sizeof chunk), &got, nullptr) || got == 0) {
            break;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            buffer_.insert(buffer_.end(), chunk, chunk + got);
        }
        cv_.notify_all();
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        closed_ = true;
    }
    cv_.notify_all();
}

bool ChildProcess::write(const std::vector<std::uint8_t>& bytes) {
    std::size_t done = 0;
    while (done < bytes.size()) {
        DWORD put = 0;
        if (!WriteFile(impl_->to_child, bytes.data() + done, static_cast<DWORD>(bytes.size() - done), &put,
                       nullptr)) {
            return false;
        }
        done += put;
    }
    return true;
}

void ChildProcess::kill() {
    if (impl_->process != nullptr) {
        TerminateProcess(impl_->process, 9);
    }
}

int ChildProcess::wait(std::chrono::duration<double> timeout) {
    const auto ms = static_cast<DWORD>(timeout.count() * 1000.0);
    if (WaitForSingleObject(impl_->process, ms) != WAIT_OBJECT_0) {
        return -1;
    }
    DWORD code = 0;
    GetExitCodeProcess(impl_->process, &code);
    return static_cast<int>(code);
}

ChildProcess::~ChildProcess() {
    if (impl_->to_child != nullptr) {
        CloseHandle(impl_->to_child);  // end of input: a well-behaved child exits
        impl_->to_child = nullptr;
    }
    if (wait(std::chrono::seconds(2)) < 0) {
        kill();
        wait(std::chrono::seconds(5));
    }
    // The child has ended, so its end of the output pipe is closed and the reader
    // thread sees end of file.
    if (reader_.joinable()) {
        reader_.join();
    }
    CloseHandle(impl_->from_child);
    CloseHandle(impl_->process);
}

#else  // POSIX

struct ChildProcess::Impl {
    pid_t pid{-1};
    int to_child{-1};
    int from_child{-1};
    bool reaped{false};
    int exit_code{-1};
};

ChildProcess::ChildProcess(const std::filesystem::path& program, const std::vector<std::string>& args)
    : impl_(std::make_unique<Impl>()) {
    // A write to a child that has ended must fail with EPIPE, not stop the simulator.
    std::signal(SIGPIPE, SIG_IGN);
    int in_pipe[2], out_pipe[2];
    if (pipe(in_pipe) != 0) {
        throw std::runtime_error("cannot create pipes for the flight-software process");
    }
    if (pipe(out_pipe) != 0) {
        close(in_pipe[0]);
        close(in_pipe[1]);
        throw std::runtime_error("cannot create pipes for the flight-software process");
    }
    // The parent's ends must not leak into the child (or into later children).
    fcntl(in_pipe[1], F_SETFD, FD_CLOEXEC);
    fcntl(out_pipe[0], F_SETFD, FD_CLOEXEC);

    posix_spawn_file_actions_t fa;
    posix_spawn_file_actions_init(&fa);
    posix_spawn_file_actions_adddup2(&fa, in_pipe[0], STDIN_FILENO);
    posix_spawn_file_actions_adddup2(&fa, out_pipe[1], STDOUT_FILENO);
    posix_spawn_file_actions_addclose(&fa, in_pipe[0]);
    posix_spawn_file_actions_addclose(&fa, out_pipe[1]);

    const std::string prog = program.string();
    std::vector<std::string> all;
    all.push_back(prog);
    all.insert(all.end(), args.begin(), args.end());
    std::vector<char*> argv;
    for (auto& a : all) {
        argv.push_back(a.data());
    }
    argv.push_back(nullptr);
    const int rc = posix_spawn(&impl_->pid, prog.c_str(), &fa, nullptr, argv.data(), environ);
    posix_spawn_file_actions_destroy(&fa);
    close(in_pipe[0]);
    close(out_pipe[1]);
    if (rc != 0) {
        close(in_pipe[1]);
        close(out_pipe[0]);
        throw std::runtime_error("cannot start the flight-software process: " + prog);
    }
    impl_->to_child = in_pipe[1];
    impl_->from_child = out_pipe[0];
    reader_ = std::thread([this] { read_loop(); });
}

void ChildProcess::read_loop() {
    std::uint8_t chunk[8192];
    for (;;) {
        const ssize_t got = ::read(impl_->from_child, chunk, sizeof chunk);
        if (got < 0 && errno == EINTR) {
            continue;
        }
        if (got <= 0) {
            break;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            buffer_.insert(buffer_.end(), chunk, chunk + got);
        }
        cv_.notify_all();
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        closed_ = true;
    }
    cv_.notify_all();
}

bool ChildProcess::write(const std::vector<std::uint8_t>& bytes) {
    std::size_t done = 0;
    while (done < bytes.size()) {
        const ssize_t put = ::write(impl_->to_child, bytes.data() + done, bytes.size() - done);
        if (put < 0 && errno == EINTR) {
            continue;
        }
        if (put <= 0) {
            return false;
        }
        done += static_cast<std::size_t>(put);
    }
    return true;
}

void ChildProcess::kill() {
    if (impl_->pid > 0 && !impl_->reaped) {
        ::kill(impl_->pid, SIGKILL);
    }
}

int ChildProcess::wait(std::chrono::duration<double> timeout) {
    if (impl_->reaped) {
        return impl_->exit_code;
    }
    const auto end = std::chrono::steady_clock::now() + timeout;
    for (;;) {
        int status = 0;
        const pid_t r = waitpid(impl_->pid, &status, WNOHANG);
        if (r == impl_->pid) {
            impl_->reaped = true;
            impl_->exit_code = WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
            return impl_->exit_code;
        }
        if (r < 0 || std::chrono::steady_clock::now() >= end) {
            return -1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
}

ChildProcess::~ChildProcess() {
    if (impl_->to_child >= 0) {
        close(impl_->to_child);  // end of input: a well-behaved child exits
        impl_->to_child = -1;
    }
    if (wait(std::chrono::seconds(2)) < 0) {
        kill();
        wait(std::chrono::seconds(5));
    }
    if (reader_.joinable()) {
        reader_.join();
    }
    close(impl_->from_child);
}

#endif

ChildProcess::ReadStatus ChildProcess::read_exact(std::size_t n, std::chrono::duration<double> timeout,
                                                  std::vector<std::uint8_t>& out) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(timeout);
    std::unique_lock<std::mutex> lock(mutex_);
    const bool ready = cv_.wait_until(lock, deadline, [&] { return buffer_.size() >= n || closed_; });
    if (buffer_.size() >= n) {
        out.assign(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(n));
        buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(n));
        return ReadStatus::Ok;
    }
    return ready ? ReadStatus::Closed : ReadStatus::Timeout;
}

}  // namespace vtvl::sim
