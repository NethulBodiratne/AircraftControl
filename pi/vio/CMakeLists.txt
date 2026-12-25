cmake_minimum_required(VERSION 3.16)
project(aircraft_vio CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(WITH_LIBCAMERA "Camera through libcamera (needed on the Pi)" ON)
option(WITH_BASALT "Basalt VIO (otherwise the program records but does not navigate)" OFF)
option(BUILD_TESTS "Unit tests" ON)

set(CORE ${CMAKE_CURRENT_SOURCE_DIR}/../../firmware/AircraftControl/src)

add_library(viocore STATIC
  src/app.cpp src/blade_mask.cpp src/camera.cpp src/config.cpp src/encoder.cpp src/live.cpp
  src/recorder.cpp src/runway_map.cpp src/runway_outline.cpp src/runway_task.cpp src/runway_watch.cpp src/session.cpp src/system.cpp src/uart.cpp src/backend_null.cpp src/backend_basalt.cpp
  ${CORE}/core/pilink.cpp)
target_include_directories(viocore PUBLIC src ${CORE})
target_compile_options(viocore PRIVATE -Wall -Wextra -Wno-unused-parameter)
find_package(Threads REQUIRED)
target_link_libraries(viocore PUBLIC Threads::Threads)

if(WITH_LIBCAMERA)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(LIBCAMERA REQUIRED IMPORTED_TARGET libcamera)
  target_link_libraries(viocore PUBLIC PkgConfig::LIBCAMERA)
  target_compile_definitions(viocore PUBLIC WITH_LIBCAMERA)
endif()

if(WITH_BASALT)
  # Basalt from pinned sources, only the parts used (basalt/). Get them with
  # basalt/fetch.sh. For the Pi: scripts/build-pi.sh or the "pi-binary" job of
  # the CI (the Pi Zero's 512 MB is too little to compile it).
  add_subdirectory(basalt)
  target_link_libraries(viocore PUBLIC basalt)
  target_compile_definitions(viocore PUBLIC WITH_BASALT)
  add_executable(replay tools/replay.cpp)       # a recording through the same code
  target_link_libraries(replay viocore)
endif()
add_executable(synth tools/synth.cpp)           # recordings with a known answer
target_compile_options(synth PRIVATE -O3 -ffast-math)
target_link_libraries(synth Threads::Threads)

add_executable(aircraft-vio src/main.cpp)
target_link_libraries(aircraft-vio viocore)
install(TARGETS aircraft-vio DESTINATION bin)

if(BUILD_TESTS)
  enable_testing()
  add_executable(test_pi tests/test_pi.cpp)
  target_link_libraries(test_pi viocore)
  target_compile_definitions(test_pi PRIVATE SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  add_test(NAME test_pi COMMAND test_pi)
endif()
