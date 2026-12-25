# The part of Basalt the plane needs, built from pinned sources (fetch.sh)
# against the distribution's own libraries: no vcpkg, no rosbag, minutes
# instead of hours. Two parts:
#   basalt          the VIO library (optical flow + estimator, float)
#   calibrate       camera and camera-IMU calibration (BASALT_TOOLS=ON)
#
# BASALT_ARCH picks the CPU. Basalt's own build compiles for "whatever
# machine this is", which on a build server gives code the Pi cannot run.
cmake_minimum_required(VERSION 3.16)
project(basalt_plane CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
option(BASALT_TOOLS "Build the calibration tool (tools/calibrate.cpp)" OFF)
option(BASALT_DOUBLE "Also build the double-precision estimator (for comparisons)" OFF)
set(BASALT_ARCH "" CACHE STRING "compiler flags that pick the CPU, e.g. -mcpu=cortex-a53")
set(EXT ${CMAKE_CURRENT_SOURCE_DIR}/../ext CACHE PATH "where fetch.sh put the sources")
set(B ${EXT}/basalt)
foreach(d basalt basalt-headers sophus magic_enum opengv)
  if(NOT EXISTS ${EXT}/${d})
    message(FATAL_ERROR "${EXT}/${d} is missing: run pi/vio/basalt/fetch.sh first")
  endif()
endforeach()

find_package(Eigen3 REQUIRED)
find_package(TBB REQUIRED)
find_package(fmt REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc features2d imgcodecs calib3d)
find_package(Threads REQUIRED)

add_library(basalt_deps INTERFACE)
target_include_directories(basalt_deps SYSTEM INTERFACE
  ${B}/include ${EXT}/basalt-headers/include ${EXT}/sophus ${EXT}/magic_enum/include
  ${EXT}/opengv/include ${EIGEN3_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR}/unsupported ${OpenCV_INCLUDE_DIRS})
# 16-byte alignment everywhere: with AVX Eigen asks for more than TBB's maps give.
target_compile_definitions(basalt_deps INTERFACE EIGEN_DONT_PARALLELIZE EIGEN_MAX_ALIGN_BYTES=16 SOPHUS_USE_BASIC_LOGGING BASALT_INSTANTIATIONS_FLOAT)
if(BASALT_DOUBLE)
  target_compile_definitions(basalt_deps INTERFACE BASALT_INSTANTIATIONS_DOUBLE)
endif()
separate_arguments(ARCH_FLAGS UNIX_COMMAND "${BASALT_ARCH}")
target_compile_options(basalt_deps INTERFACE ${ARCH_FLAGS})
target_link_libraries(basalt_deps INTERFACE Eigen3::Eigen TBB::tbb fmt::fmt nlohmann_json::nlohmann_json Threads::Threads)

# keypoints.cpp mentions opengv only for Basalt's offline mapper; the
# linker drops both (gc-sections) from the plane's program.
add_library(basalt STATIC
  ${B}/src/linearization/landmark_block.cpp
  ${B}/src/linearization/linearization_abs_qr.cpp
  ${B}/src/linearization/linearization_abs_sc.cpp
  ${B}/src/linearization/linearization_base.cpp
  ${B}/src/linearization/linearization_rel_sc.cpp
  ${B}/src/optical_flow/optical_flow.cpp
  ${B}/src/utils/keypoints.cpp
  ${B}/src/utils/system_utils.cpp
  ${B}/src/utils/time_utils.cpp
  ${B}/src/utils/vio_config.cpp
  ${B}/src/vi_estimator/ba_base.cpp
  ${B}/src/vi_estimator/landmark_database.cpp
  ${B}/src/vi_estimator/marg_helper.cpp
  ${B}/src/vi_estimator/sc_ba_base.cpp
  ${B}/src/vi_estimator/sqrt_ba_base.cpp
  ${B}/src/vi_estimator/sqrt_keypoint_vio.cpp
  ${B}/src/vi_estimator/sqrt_keypoint_vo.cpp
  ${B}/src/vi_estimator/vio_estimator.cpp)
target_compile_options(basalt PRIVATE -O3 -w -ffunction-sections -fdata-sections)
target_link_libraries(basalt PUBLIC basalt_deps opencv_core opencv_imgproc opencv_features2d)
target_link_options(basalt INTERFACE -Wl,--gc-sections)

if(BASALT_TOOLS)
  # Only what finds the camera's pose from the grid.
  file(GLOB OPENGV_SRC ${EXT}/opengv/src/absolute_pose/*.cpp ${EXT}/opengv/src/absolute_pose/modules/*.cpp
       ${EXT}/opengv/src/absolute_pose/modules/*/*.cpp ${EXT}/opengv/src/math/*.cpp
       ${EXT}/opengv/src/sac_problems/absolute_pose/*.cpp)
  add_library(opengv STATIC ${OPENGV_SRC})
  target_compile_options(opengv PRIVATE -O1 -w -include cassert)
  target_link_libraries(opengv PUBLIC basalt_deps)

  file(GLOB APRILTAG_SRC ${B}/thirdparty/apriltag/ethz_apriltag2/src/*.cc)
  add_library(apriltag STATIC ${APRILTAG_SRC} ${B}/thirdparty/apriltag/src/apriltag.cpp)
  target_include_directories(apriltag PRIVATE ${B}/thirdparty/apriltag/ethz_apriltag2/include
                             PUBLIC ${B}/thirdparty/apriltag/include)
  target_compile_options(apriltag PRIVATE -O3 -w)
  target_link_libraries(apriltag PUBLIC basalt_deps opencv_core opencv_imgproc opencv_calib3d)

  add_executable(calibrate ${CMAKE_CURRENT_SOURCE_DIR}/../tools/calibrate.cpp
    ${B}/src/calibration/aprilgrid.cpp ${B}/src/calibration/calibraiton_helper.cpp)
  target_compile_options(calibrate PRIVATE -O2 -w -ffunction-sections)
  target_link_libraries(calibrate basalt apriltag opengv opencv_calib3d)
endif()
