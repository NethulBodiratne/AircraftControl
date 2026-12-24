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
  src/recorder.cpp src/runway_map.cpp src/runway_outline.cpp src/runway_task.cpp src/runway_watch.cpp src/system.cpp src/uart.cpp src/backend_null.cpp src/backend_basalt.cpp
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
  # Basalt has no installed CMake package: build its core library from a
  # source checkout (scripts/build-pi-image.sh does this in an arm64
  # container on a PC; the Pi Zero's 512 MB is too little to compile it).
  set(BASALT_DIR "" CACHE PATH "Basalt source checkout")
  if(NOT BASALT_DIR)
    message(FATAL_ERROR "WITH_BASALT needs -DBASALT_DIR=/path/to/basalt")
  endif()
  set(BASALT_BUILD_SHARED_LIB OFF CACHE BOOL "" FORCE)
  # Only the float estimator is used: skipping the double templates halves
  # Basalt's compile time and the program size.
  set(BASALT_INSTANTIATIONS_FLOAT ON CACHE BOOL "" FORCE)
  set(BASALT_INSTANTIATIONS_DOUBLE OFF CACHE BOOL "" FORCE)
  add_subdirectory(${BASALT_DIR} basalt EXCLUDE_FROM_ALL)
  target_link_libraries(viocore PUBLIC basalt)
  target_compile_definitions(viocore PUBLIC WITH_BASALT)
endif()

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
