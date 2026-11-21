# Unit tests (requirement QA-01).

set(VTVL_UNIT_TEST_SOURCES
  unit/test_vec3.cpp
  unit/test_mat3.cpp
  unit/test_quaternion.cpp
  unit/test_frames.cpp
)

add_executable(vtvl_unit_tests ${VTVL_UNIT_TEST_SOURCES})
target_link_libraries(vtvl_unit_tests PRIVATE vtvl_core vtvl_warnings)
target_include_directories(vtvl_unit_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

if(VTVL_USE_TEST_SHIM)
  # Offline fallback only (DECISIONS P1-04). Never the sole test run for a release.
  message(WARNING "VTVL: building tests against the offline GoogleTest shim, not GoogleTest.")
  target_sources(vtvl_unit_tests PRIVATE support/mini_gtest/mini_gtest_main.cpp)
  target_include_directories(vtvl_unit_tests PRIVATE support/mini_gtest)
  add_test(NAME vtvl_unit_tests COMMAND vtvl_unit_tests)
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
  gtest_discover_tests(vtvl_unit_tests)
endif()
