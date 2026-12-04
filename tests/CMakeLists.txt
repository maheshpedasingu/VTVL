# Unit and verification tests (requirements QA-01, V&V Plan).

set(VTVL_UNIT_TEST_SOURCES
  unit/test_vec3.cpp
  unit/test_mat3.cpp
  unit/test_quaternion.cpp
  unit/test_frames.cpp
  unit/test_phase2_verification.cpp
  unit/test_config_and_fsw.cpp
  unit/test_phase3_verification.cpp
  unit/test_phase4_verification.cpp
  unit/test_phase5_sensors.cpp
  unit/test_phase5_navigation.cpp
  unit/test_phase6_actuators.cpp
  unit/test_phase6_control.cpp
  unit/test_phase6_guidance.cpp
  unit/test_phase7_landing_gear.cpp
  unit/test_phase7_landing.cpp
  unit/test_phase8_wind.cpp
  unit/test_phase8_conditions.cpp
  unit/test_phase8c_faults.cpp
  unit/test_phase9a_link.cpp
  unit/test_phase9b_sil.cpp
  unit/test_phase9c_faults.cpp
  unit/test_phase10a_replay.cpp
  unit/test_phase12_orbit.cpp
  unit/test_phase12b_transfer.cpp
  unit/test_phase12c_moon_time.cpp
  unit/test_phase13_freereturn.cpp
  unit/test_phase14_ephemeris.cpp
  unit/test_phase15_entry.cpp
  unit/test_phase16_entry_guidance.cpp
  unit/test_phase18_ascent.cpp
  unit/test_phase18c_config.cpp
  unit/test_phase19_recovery.cpp
  unit/test_phase20_downrange.cpp
  unit/test_phaseRB_booster6dof.cpp
  unit/test_dc1_tower.cpp
  unit/test_dc4_freereturn_park.cpp
  unit/test_dc4_refuel.cpp
  unit/test_dc4_rendezvous.cpp
  unit/test_dc5_tliburn.cpp
  unit/test_dc5_mcc.cpp
  unit/test_dc6_site.cpp
  unit/test_dc6_descent.cpp
  unit/test_dc6_catch.cpp
  unit/test_dc3a_tracking.cpp
)

add_executable(vtvl_unit_tests ${VTVL_UNIT_TEST_SOURCES})
target_link_libraries(vtvl_unit_tests PRIVATE vtvl_simlib vtvl_orbit vtvl_tower vtvl_warnings)
target_include_directories(vtvl_unit_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
# Lets tests find config/ files regardless of the working directory.
target_compile_definitions(vtvl_unit_tests PRIVATE VTVL_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
# Phase 9b: the SIL tests start the flight-software program built with them.
target_compile_definitions(vtvl_unit_tests PRIVATE VTVL_FSW_EXE="$<TARGET_FILE:vtvl_fsw_cli>")
add_dependencies(vtvl_unit_tests vtvl_fsw_cli)

if(VTVL_USE_TEST_SHIM)
  # Offline fallback only (DECISIONS P1-04). Never the sole test run for a release.
  message(WARNING "VTVL: building tests against the offline GoogleTest shim, not GoogleTest.")
  target_sources(vtvl_unit_tests PRIVATE support/mini_gtest/mini_gtest_main.cpp)
  target_include_directories(vtvl_unit_tests PRIVATE support/mini_gtest)
  # Fast and full-validation groups (T-01): tests named Full_* are campaigns and sweeps.
  add_test(NAME vtvl_unit_tests_fast COMMAND vtvl_unit_tests --gtest_filter=-*.Full_*)
  add_test(NAME vtvl_unit_tests_full COMMAND vtvl_unit_tests --gtest_filter=*.Full_*)
  set_tests_properties(vtvl_unit_tests_fast PROPERTIES LABELS "fast")
  set_tests_properties(vtvl_unit_tests_full PROPERTIES LABELS "full")
else()
  include(FetchContent)
  # GoogleTest v1.17.0 (DECISIONS P1-03). After the first successful download,
  # add URL_HASH SHA256=<hash> here so the dependency cannot change silently.
  FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.17.0.zip
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    SYSTEM
  )
  # Use the same C runtime as our code on MSVC; do not install GoogleTest.
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
  target_link_libraries(vtvl_unit_tests PRIVATE GTest::gtest_main)
  include(GoogleTest)
  # Fast and full-validation groups (T-01): tests named Full_* are campaigns and sweeps, labelled
  # "full"; every other test is labelled "fast". `ctest -LE full` is the everyday run; plain
  # `ctest` (as CI) runs both.
  gtest_discover_tests(vtvl_unit_tests TEST_FILTER "-*.Full_*" PROPERTIES LABELS "fast")
  gtest_discover_tests(vtvl_unit_tests TEST_FILTER "*.Full_*" PROPERTIES LABELS "full")
endif()

# V-14: flight software isolation, checked on the source files themselves.
add_test(NAME V14_fsw_isolation
  COMMAND ${CMAKE_COMMAND} -DSRC_DIR=${PROJECT_SOURCE_DIR}/src -P ${CMAKE_CURRENT_SOURCE_DIR}/check_fsw_isolation.cmake)
set_tests_properties(V14_fsw_isolation PROPERTIES LABELS "fast")
