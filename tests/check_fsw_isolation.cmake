# V-14: the flight software must not see the simulated world (FSW-01, MVS-02).
#
# Fails if any file under src/fsw includes a header from src/world, src/sim or
# src/sensors. The fsw library may include only core/ and interfaces/.
# Run by ctest as:  cmake -DSRC_DIR=<repo>/src -P check_fsw_isolation.cmake

if(NOT SRC_DIR)
  message(FATAL_ERROR "SRC_DIR not set")
endif()
file(GLOB_RECURSE fsw_files "${SRC_DIR}/fsw/*.hpp" "${SRC_DIR}/fsw/*.cpp")
if(NOT fsw_files)
  message(FATAL_ERROR "V-14: no flight-software files found under ${SRC_DIR}/fsw")
endif()
set(violations "")
foreach(f IN LISTS fsw_files)
  file(STRINGS "${f}" lines REGEX "^[ \t]*#[ \t]*include")
  foreach(line IN LISTS lines)
    if(line MATCHES "[<\"](world|sim|sensors)/")
      string(APPEND violations "\n  ${f}: ${line}")
    endif()
  endforeach()
endforeach()
if(violations)
  message(FATAL_ERROR "V-14 FAILED: flight software includes simulation headers:${violations}")
endif()
list(LENGTH fsw_files n)
message(STATUS "V-14 passed: ${n} flight-software files include only core/ and interfaces/")
