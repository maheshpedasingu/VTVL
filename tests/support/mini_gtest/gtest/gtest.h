// mini_gtest - a tiny, GoogleTest-COMPATIBLE stand-in used ONLY when the real
// GoogleTest cannot be downloaded (CMake option VTVL_USE_TEST_SHIM=ON).
//
// It implements just the macros VTVL's tests use: TEST, EXPECT_TRUE,
// EXPECT_FALSE, EXPECT_NEAR, EXPECT_LT, EXPECT_LE, EXPECT_GT, EXPECT_GE, each
// accepting `<< "extra message"`. Test files are written against the real
// GoogleTest API, so they compile unchanged with either. Normal builds and CI
// use real GoogleTest. See ../README.md and docs/DECISIONS.md (P1-04).
#pragma once

#include <cmath>
#include <functional>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace mini_gtest {

struct TestCase {
    std::string name;
    std::function<void()> body;
};

inline std::vector<TestCase>& registry() {
    static std::vector<TestCase> tests;
    return tests;
}

inline int& failure_count() {
    static int failures = 0;
    return failures;
}

struct Registrar {
    Registrar(const char* suite, const char* name, std::function<void()> body) {
        registry().push_back({std::string(suite) + "." + name, std::move(body)});
    }
};

// Collects an optional streamed message and reports on destruction if failed.
class Check {
public:
    Check(bool ok, const char* file, int line, std::string what)
        : ok_(ok), file_(file), line_(line), what_(std::move(what)) {}
    Check(const Check&) = delete;
    Check& operator=(const Check&) = delete;
    ~Check() {
        if (!ok_) {
            ++failure_count();
            std::cerr << file_ << ":" << line_ << ": Failure: " << what_;
            const std::string extra = msg_.str();
            if (!extra.empty()) {
                std::cerr << " | " << extra;
            }
            std::cerr << "\n";
        }
    }
    template <typename T>
    Check& operator<<(const T& v) {
        msg_ << v;
        return *this;
    }

private:
    bool ok_;
    const char* file_;
    int line_;
    std::string what_;
    std::ostringstream msg_;
};

inline std::string near_text(double a, double b, double tol, const char* ea, const char* eb) {
    std::ostringstream s;
    s.precision(17);
    s << ea << " = " << a << " vs " << eb << " = " << b << ", |diff| = " << std::fabs(a - b)
      << " > tol " << tol;
    return s.str();
}

}  // namespace mini_gtest

#define MINI_GTEST_CONCAT_(a, b) a##b
#define MINI_GTEST_CONCAT(a, b) MINI_GTEST_CONCAT_(a, b)

#define TEST(suite, name)                                                                 \
    static void MINI_GTEST_CONCAT(mini_test_, MINI_GTEST_CONCAT(suite, name))();          \
    static const ::mini_gtest::Registrar MINI_GTEST_CONCAT(mini_reg_,                     \
                                                           MINI_GTEST_CONCAT(suite, name))( \
        #suite, #name, &MINI_GTEST_CONCAT(mini_test_, MINI_GTEST_CONCAT(suite, name)));   \
    static void MINI_GTEST_CONCAT(mini_test_, MINI_GTEST_CONCAT(suite, name))()

#define EXPECT_TRUE(c) ::mini_gtest::Check(static_cast<bool>(c), __FILE__, __LINE__, "EXPECT_TRUE(" #c ")")
#define EXPECT_FALSE(c) ::mini_gtest::Check(!static_cast<bool>(c), __FILE__, __LINE__, "EXPECT_FALSE(" #c ")")
#define EXPECT_NEAR(a, b, tol)                                                                    \
    ::mini_gtest::Check(std::fabs(static_cast<double>(a) - static_cast<double>(b)) <= (tol),      \
                        __FILE__, __LINE__,                                                       \
                        ::mini_gtest::near_text(static_cast<double>(a), static_cast<double>(b), \
                                                (tol), #a, #b))
#define ADD_FAILURE() ::mini_gtest::Check(false, __FILE__, __LINE__, "ADD_FAILURE()")
#define EXPECT_LT(a, b) ::mini_gtest::Check((a) < (b), __FILE__, __LINE__, "EXPECT_LT(" #a ", " #b ")")
#define EXPECT_LE(a, b) ::mini_gtest::Check((a) <= (b), __FILE__, __LINE__, "EXPECT_LE(" #a ", " #b ")")
#define EXPECT_GT(a, b) ::mini_gtest::Check((a) > (b), __FILE__, __LINE__, "EXPECT_GT(" #a ", " #b ")")
// Fatal assertions: record the failure and leave the test function.
#define ASSERT_EQ(a, b)                                                                  \
    if (!((a) == (b))) {                                                                 \
        ::mini_gtest::Check(false, __FILE__, __LINE__, "ASSERT_EQ(" #a ", " #b ")");     \
        return;                                                                          \
    }
#define ASSERT_TRUE(c)                                                                   \
    if (!(c)) {                                                                          \
        ::mini_gtest::Check(false, __FILE__, __LINE__, "ASSERT_TRUE(" #c ")");           \
        return;                                                                          \
    }
#define ASSERT_NEAR(a, b, tol)                                                           \
    if (!(std::fabs(static_cast<double>(a) - static_cast<double>(b)) <= (tol))) {        \
        ::mini_gtest::Check(false, __FILE__, __LINE__, "ASSERT_NEAR(" #a ", " #b ")");   \
        return;                                                                          \
    }
#define ASSERT_GT(a, b)                                                                  \
    if (!((a) > (b))) {                                                                  \
        ::mini_gtest::Check(false, __FILE__, __LINE__, "ASSERT_GT(" #a ", " #b ")");     \
        return;                                                                          \
    }
#define EXPECT_GE(a, b) ::mini_gtest::Check((a) >= (b), __FILE__, __LINE__, "EXPECT_GE(" #a ", " #b ")")
