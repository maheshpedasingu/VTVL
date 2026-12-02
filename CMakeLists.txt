# VTVL - Vertical Take-Off and Vertical Landing simulation platform
# Top-level build.

cmake_minimum_required(VERSION 3.25)  # 3.25: FetchContent SYSTEM
project(VTVL VERSION 0.2.0 LANGUAGES CXX)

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
# Build information recorded in every telemetry header (TLM-01).
find_package(Git QUIET)
set(VTVL_GIT_COMMIT "unknown")
set(VTVL_GIT_DIRTY "false")
if(GIT_FOUND)
  execute_process(COMMAND ${GIT_EXECUTABLE} rev-parse --short=12 HEAD
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE _commit OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET RESULT_VARIABLE _rc)
  if(_rc EQUAL 0 AND _commit)
    set(VTVL_GIT_COMMIT "${_commit}")
  endif()
  execute_process(COMMAND ${GIT_EXECUTABLE} status --porcelain --untracked-files=no
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE _status OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
  if(_status)
    set(VTVL_GIT_DIRTY "true")
  endif()
endif()
configure_file(src/sim/build_info.hpp.in ${CMAKE_CURRENT_BINARY_DIR}/generated/sim/build_info.hpp @ONLY)

# ---------------------------------------------------------------------------
# Libraries. Dependency direction (Architecture tab): core <- world <- sim;
# fsw depends on core + interfaces ONLY (checked by test V-14).

# Core math (header-only, standard library only).
add_library(vtvl_core INTERFACE)
target_include_directories(vtvl_core INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_features(vtvl_core INTERFACE cxx_std_20)
# Floating-point reproducibility (NUM-05): never fuse a*b + c into one FMA
# instruction behind the code's back. Whether a compiler fuses depends on the CPU
# it targets, so allowing it made results (and two exact tests) differ between
# machines (CI, 2026-11-22). MSVC's default /fp:precise does not contract.
if(MSVC)
  target_compile_options(vtvl_core INTERFACE /fp:precise)
else()
  target_compile_options(vtvl_core INTERFACE -ffp-contract=off)
endif()

# Flight software: sees only interfaces/packets.hpp and core.
add_library(vtvl_fsw STATIC src/fsw/open_loop_hop.cpp src/fsw/navigation.cpp src/fsw/attitude_control.cpp src/fsw/guidance.cpp)
target_link_libraries(vtvl_fsw PUBLIC vtvl_core PRIVATE vtvl_warnings)
# Phase 9c (FM-11): a flight build compiles the flight software's test commands out.
option(VTVL_FLIGHT_BUILD "Build the flight software without test commands (flight build)" OFF)
if(VTVL_FLIGHT_BUILD)
  target_compile_definitions(vtvl_fsw PUBLIC VTVL_FLIGHT_BUILD)
endif()

# Simulation: world models, sensors, executive, configuration, telemetry.
add_library(vtvl_simlib STATIC
  src/sim/toml_subset.cpp
  src/sim/scenario.cpp
  src/sim/executive.cpp
  src/sim/telemetry.cpp
  src/sim/flight_computer.cpp
  src/sim/child_process.cpp
  src/sensors/sensor_suite.cpp
)
target_include_directories(vtvl_simlib PUBLIC ${CMAKE_CURRENT_BINARY_DIR}/generated)
find_package(Threads REQUIRED)
target_link_libraries(vtvl_simlib PUBLIC vtvl_core vtvl_fsw Threads::Threads PRIVATE vtvl_warnings)

# ---------------------------------------------------------------------------
# Programs.
add_executable(vtvl_sim_cli src/apps/vtvl_sim.cpp)
set_target_properties(vtvl_sim_cli PROPERTIES OUTPUT_NAME vtvl_sim)
target_link_libraries(vtvl_sim_cli PRIVATE vtvl_simlib vtvl_warnings)

# The flight software as its own program (Phase 9b, software in the loop): reads
# sensor packets on standard input, writes replies on standard output.
add_executable(vtvl_fsw_cli src/apps/vtvl_fsw.cpp)
set_target_properties(vtvl_fsw_cli PROPERTIES OUTPUT_NAME vtvl_fsw)
target_link_libraries(vtvl_fsw_cli PRIVATE vtvl_simlib vtvl_warnings)

# Phase 12: the orbital module (expansion; decisions E1, E4, E5, F1). Depends on core only.
add_library(vtvl_orbit
  src/orbit/elements.cpp
  src/orbit/kepler.cpp
  src/orbit/propagator.cpp
  src/orbit/frames.cpp
  src/orbit/transfer.cpp
  src/orbit/cr3bp.cpp
  src/orbit/time.cpp
  src/orbit/moon.cpp
  src/orbit/freereturn.cpp
  src/orbit/tliburn.cpp
  src/orbit/mcc.cpp
  src/orbit/ephemeris.cpp
  src/orbit/entry.cpp
  src/orbit/entry_guidance.cpp
  src/orbit/ascent.cpp
  src/orbit/recovery.cpp
  src/orbit/descent.cpp
  src/orbit/refuel.cpp
  src/orbit/rendezvous.cpp
  src/orbit/booster6dof.cpp
  src/orbit/booster6dof_guided.cpp
)
target_link_libraries(vtvl_orbit PUBLIC vtvl_core PRIVATE vtvl_warnings)

# Orbit propagation from the command line (Phase 12): JSON in, JSON out; used by the
# Python cross-check (ORB-V10) and for demonstrations.
add_executable(vtvl_orbit_cli src/apps/vtvl_orbit.cpp)
set_target_properties(vtvl_orbit_cli PROPERTIES OUTPUT_NAME vtvl_orbit)
target_link_libraries(vtvl_orbit_cli PRIVATE vtvl_orbit vtvl_warnings)

# DC-1: the catch tower and capture mechanics (docs/specs/DC1_TOWER_CAPTURE.md). Depends on core only.
add_library(vtvl_tower src/tower/tower.cpp src/tower/capture.cpp src/tower/sequence.cpp)
target_link_libraries(vtvl_tower PUBLIC vtvl_core PRIVATE vtvl_warnings)
add_executable(vtvl_tower_cli src/apps/vtvl_tower.cpp)
set_target_properties(vtvl_tower_cli PROPERTIES OUTPUT_NAME vtvl_tower)
target_link_libraries(vtvl_tower_cli PRIVATE vtvl_tower vtvl_warnings)

# Prints core-math results for the independent Python reference (QA-02).
add_executable(vtvl_core_crosscheck src/apps/core_crosscheck.cpp)
target_link_libraries(vtvl_core_crosscheck PRIVATE vtvl_core vtvl_warnings)

# Headless physics benchmark (PER-01).
add_executable(vtvl_bench benchmarks/bench_point_mass.cpp)
target_link_libraries(vtvl_bench PRIVATE vtvl_simlib vtvl_warnings)

# ---------------------------------------------------------------------------
# Source manifests (decision H-T4): after each link, the programs the Python tests run get a
# `<program>.sources` file next to them listing the SHA-256 of every project source and header
# they are built from. The tests re-hash those files and fail, naming them, when the program was
# not rebuilt after a change: staleness is judged by content, not by file timestamps.
function(_vtvl_collect_sources target out_var)
  set(result "")
  set(pending "${target}")
  set(visited "")
  while(pending)
    list(POP_FRONT pending t)
    if(NOT TARGET ${t} OR t IN_LIST visited)
      continue()
    endif()
    list(APPEND visited ${t})
    get_target_property(type ${t} TYPE)
    if(NOT type STREQUAL "INTERFACE_LIBRARY")
      get_target_property(dir ${t} SOURCE_DIR)
      get_target_property(srcs ${t} SOURCES)
      foreach(s IN LISTS srcs)
        if(s MATCHES "\\.(cpp|cc|cxx)$")
          get_filename_component(abs "${s}" ABSOLUTE BASE_DIR "${dir}")
          list(APPEND result "${abs}")
        endif()
      endforeach()
      get_target_property(libs ${t} LINK_LIBRARIES)
      if(libs)
        list(APPEND pending ${libs})
      endif()
    endif()
  endwhile()
  set(${out_var} "${result}" PARENT_SCOPE)
endfunction()

function(vtvl_source_manifest target)
  _vtvl_collect_sources(${target} seeds)
  list(JOIN seeds "|" seed_text)
  add_custom_command(TARGET ${target} POST_BUILD
    COMMAND ${CMAKE_COMMAND} -DREPO_ROOT=${PROJECT_SOURCE_DIR} -DSRC_ROOT=${PROJECT_SOURCE_DIR}/src
            "-DSEEDS=${seed_text}" -DOUT=$<TARGET_FILE:${target}>.sources
            -P ${PROJECT_SOURCE_DIR}/tools/cmake/source_manifest.cmake
    COMMENT "Source manifest for ${target}"
    VERBATIM)
endfunction()

foreach(program IN ITEMS vtvl_sim_cli vtvl_fsw_cli vtvl_orbit_cli vtvl_tower_cli vtvl_core_crosscheck)
  vtvl_source_manifest(${program})
endforeach()

if(VTVL_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
