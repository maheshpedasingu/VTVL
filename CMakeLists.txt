# VTVL - Vertical Take-Off and Vertical Landing simulation platform
# Top-level build. Phase 1 builds only the core math library and its tests.

cmake_minimum_required(VERSION 3.25)  # 3.25: FetchContent SYSTEM
project(VTVL VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(VTVL_BUILD_TESTS "Build the unit tests" ON)
option(VTVL_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" ON)
# Offline fallback only. When ON, tests compile against a tiny GoogleTest-compatible
# shim in tests/support instead of real GoogleTest. Normal builds (your laptop, CI)
# leave this OFF and fetch GoogleTest. See tests/support/README.md.
option(VTVL_USE_TEST_SHIM "Use the offline GoogleTest shim instead of GoogleTest" OFF)

# ---------------------------------------------------------------------------
# Warning policy (requirement QA-03). Applied to every VTVL target through
# this interface target, never to third-party code.
add_library(vtvl_warnings INTERFACE)
if(MSVC)
  target_compile_options(vtvl_warnings INTERFACE /W4 /permissive- /utf-8)
  if(VTVL_WARNINGS_AS_ERRORS)
    target_compile_options(vtvl_warnings INTERFACE /WX)
  endif()
else()
  target_compile_options(vtvl_warnings INTERFACE
    -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion
    -Wdouble-promotion -Wold-style-cast -Wnon-virtual-dtor)
  if(VTVL_WARNINGS_AS_ERRORS)
    target_compile_options(vtvl_warnings INTERFACE -Werror)
  endif()
endif()

# ---------------------------------------------------------------------------
# Core math library (header-only for now). Depends on nothing but the standard
# library. Everything else in VTVL will depend on it.
add_library(vtvl_core INTERFACE)
target_include_directories(vtvl_core INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_features(vtvl_core INTERFACE cxx_std_20)

# Small program that prints core-math results so the independent Python
# reference can check them (cross-language validation, requirement QA-02).
add_executable(vtvl_core_crosscheck src/apps/core_crosscheck.cpp)
target_link_libraries(vtvl_core_crosscheck PRIVATE vtvl_core vtvl_warnings)

if(VTVL_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
