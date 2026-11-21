// Test runner for the offline shim. Real GoogleTest builds use GTest::gtest_main.
#include <iostream>

#include "gtest/gtest.h"

int main() {
    int failed_tests = 0;
    for (const auto& t : ::mini_gtest::registry()) {
        const int before = ::mini_gtest::failure_count();
        t.body();
        const bool ok = ::mini_gtest::failure_count() == before;
        std::cout << (ok ? "[  PASSED  ] " : "[  FAILED  ] ") << t.name << "\n";
        if (!ok) {
            ++failed_tests;
        }
    }
    std::cout << ::mini_gtest::registry().size() << " tests, " << failed_tests << " failed\n";
    return failed_tests == 0 ? 0 : 1;
}
