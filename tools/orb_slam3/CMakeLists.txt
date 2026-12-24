# Builds ORB-SLAM3 as one library, without its viewer, examples and Pangolin.
# Used by tools/setup_orb_slam3.sh; ORB-SLAM3's own CMakeLists.txt is not used.
#
#   ORB_SLAM3_DIR   the downloaded ORB-SLAM3 repository
cmake_minimum_required(VERSION 3.20)
project(orb_slam3 C CXX)

set(ORB_SLAM3_DIR "" CACHE PATH "Downloaded ORB-SLAM3 repository")
if(NOT EXISTS "${ORB_SLAM3_DIR}/include/System.h")
  message(FATAL_ERROR "ORB_SLAM3_DIR does not contain ORB-SLAM3: '${ORB_SLAM3_DIR}'")
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# The same standard as the ROS node: Eigen's memory alignment depends on it.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs features2d calib3d)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization)
find_package(OpenSSL REQUIRED COMPONENTS Crypto)
find_package(Threads REQUIRED)

file(GLOB SOURCES
  ${ORB_SLAM3_DIR}/src/*.cc
  ${ORB_SLAM3_DIR}/src/*.cpp
  ${ORB_SLAM3_DIR}/src/CameraModels/*.cpp
  ${ORB_SLAM3_DIR}/Thirdparty/DBoW2/DBoW2/*.cpp
  ${ORB_SLAM3_DIR}/Thirdparty/DBoW2/DUtils/*.cpp
  ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/types/*.cpp
  ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/*.cpp
  ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/stuff/*.cpp
  ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/stuff/*.c)
list(REMOVE_ITEM SOURCES
  ${ORB_SLAM3_DIR}/src/Viewer.cc
  ${ORB_SLAM3_DIR}/src/MapDrawer.cc
  ${ORB_SLAM3_DIR}/Thirdparty/g2o/g2o/core/sparse_block_matrix_test.cpp)

# g2o includes this file by a relative path, so it has to be next to its sources.
set(G2O_CXX_COMPILER "${CMAKE_CXX_COMPILER_ID}")
configure_file(${ORB_SLAM3_DIR}/Thirdparty/g2o/config.h.in
  ${ORB_SLAM3_DIR}/Thirdparty/g2o/config.h)

add_library(orb_slam3 SHARED ${SOURCES} no_viewer.cc)
target_include_directories(orb_slam3 PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}          # the pangolin stand-in
  ${ORB_SLAM3_DIR}
  ${ORB_SLAM3_DIR}/include
  ${ORB_SLAM3_DIR}/include/CameraModels
  ${ORB_SLAM3_DIR}/Thirdparty/Sophus)
# -march=native is left out on purpose: it changes how Eigen aligns its types, so
# every program that uses the library would have to be built with it too.
target_compile_options(orb_slam3 PRIVATE -O3 -w)
target_link_libraries(orb_slam3 PUBLIC
  ${OpenCV_LIBS} Eigen3::Eigen Boost::serialization OpenSSL::Crypto Threads::Threads)

# For src/uav_slam/CMakeLists.txt.
export(TARGETS orb_slam3 FILE ${CMAKE_BINARY_DIR}/orb_slam3-targets.cmake)
