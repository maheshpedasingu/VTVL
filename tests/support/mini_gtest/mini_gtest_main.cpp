// Test runner for the offline shim. Real GoogleTest builds use GTest::gtest_main.
//
// Supports the part of GoogleTest's command line VTVL's CMake uses: --gtest_filter=POS[-NEG],
// where POS and NEG are ':'-separated wildcard patterns ('*' any text, '?' one character), with
// GoogleTest's meaning (a test runs if it matches POS, or POS is empty, and does not match NEG).
// Prints each test's time, like GoogleTest, and the number of tests the filter left out.
#include <chrono>
#include <cstdio>
#include <iostream>
#include <string>
#include <vector>

#include "gtest/gtest.h"

namespace {

bool glob(const char* p, const char* s) {
    if (*p == '\0') return *s == '\0';
    if (*p == '*') return glob(p + 1, s) || (*s != '\0' && glob(p, s + 1));
    if (*s == '\0') return false;
    return (*p == '?' || *p == *s) && glob(p + 1, s + 1);
}

std::vector<std::string> split(const std::string& text) {
    std::vector<std::string> out;
    std::size_t pos = 0;
    while (pos <= text.size()) {
        const std::size_t colon = text.find(':', pos);
        const std::size_t end = colon == std::string::npos ? text.size() : colon;
        if (end > pos) out.push_back(text.substr(pos, end - pos));
        if (colon == std::string::npos) break;
        pos = colon + 1;
    }
    return out;
}

bool any(const std::vector<std::string>& patterns, const std::string& name) {
    for (const auto& p : patterns) {
        if (glob(p.c_str(), name.c_str())) return true;
    }
    return false;
}

}  // namespace

int main(int argc, char** argv) {
    std::vector<std::string> pos;
    std::vector<std::string> neg;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        const std::string key = "--gtest_filter=";
        if (a.rfind(key, 0) == 0) {
            const std::string f = a.substr(key.size());
            const std::size_t dash = f.find('-');
            pos = split(f.substr(0, dash));
            if (dash != std::string::npos) neg = split(f.substr(dash + 1));
        } else {
            std::cerr << "mini_gtest: unknown argument " << a << "\n";
            return 2;
        }
    }
    using clock = std::chrono::steady_clock;
    const auto start = clock::now();
    int failed_tests = 0;
    int run = 0;
    int filtered = 0;
    for (const auto& t : ::mini_gtest::registry()) {
        if ((!pos.empty() && !any(pos, t.name)) || any(neg, t.name)) {
            ++filtered;
            continue;
        }
        ++run;
        const int before = ::mini_gtest::failure_count();
        const auto t0 = clock::now();
        t.body();
        const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(clock::now() - t0).count();
        const bool ok = ::mini_gtest::failure_count() == before;
        std::cout << (ok ? "[  PASSED  ] " : "[  FAILED  ] ") << t.name << " (" << ms << " ms)\n";
        if (!ok) ++failed_tests;
    }
    const auto total = std::chrono::duration_cast<std::chrono::milliseconds>(clock::now() - start).count();
    std::cout << run << " tests, " << failed_tests << " failed, " << filtered << " not selected by the filter ("
              << total << " ms)\n";
    return failed_tests == 0 ? 0 : 1;
}
