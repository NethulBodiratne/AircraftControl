# Host (PC) build: unit tests + the shared library used by the simulator.
#   cmake -S . -B build && cmake --build build && ctest --test-dir build
cmake_minimum_required(VERSION 3.13)
project(AircraftControl CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

set(FW_SRC ${CMAKE_SOURCE_DIR}/firmware/AircraftControl/src)
file(GLOB CORE_SOURCES CONFIGURE_DEPENDS ${FW_SRC}/core/*.cpp ${FW_SRC}/link/*.cpp)

if(MSVC)
  set(WARN /W4)
else()
  set(WARN -Wall -Wextra -Wshadow -Wdouble-promotion)
endif()

# Flight core as a static library (exactly the files the firmware uses).
add_library(flightcore STATIC ${CORE_SOURCES})
target_include_directories(flightcore PUBLIC ${FW_SRC})
target_compile_options(flightcore PRIVATE ${WARN})
set_target_properties(flightcore PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Shared library loaded by sim/sil.py (ctypes).
add_library(fcsil SHARED sim/native/sil_api.cpp)
target_link_libraries(fcsil PRIVATE flightcore)
target_compile_options(fcsil PRIVATE ${WARN})
set_target_properties(fcsil PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/sim/native/lib
  RUNTIME_OUTPUT_DIRECTORY ${CMAKE_SOURCE_DIR}/sim/native/lib
  CXX_VISIBILITY_PRESET hidden)

# Unit tests.
enable_testing()
add_executable(core_tests tests/test_main.cpp)
target_link_libraries(core_tests PRIVATE flightcore)
target_compile_options(core_tests PRIVATE ${WARN})
add_test(NAME core_tests COMMAND core_tests)

# Prints sample telemetry frames; tests/test_protocol.py checks that the
# Python ground station decodes exactly what the firmware encodes.
add_executable(telemetry_sample tests/telemetry_sample.cpp)
target_link_libraries(telemetry_sample PRIVATE flightcore)
target_compile_options(telemetry_sample PRIVATE ${WARN})

# Replay profiler (tests/profile): times the flight core on a recorded flight.
add_executable(profile_replay tests/profile/profile_replay.cpp sim/native/sil_api.cpp)
target_link_libraries(profile_replay PRIVATE flightcore)
target_include_directories(profile_replay PRIVATE ${FW_SRC} sim/native)
