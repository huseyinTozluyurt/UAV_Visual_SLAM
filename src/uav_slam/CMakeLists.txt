cmake_minimum_required(VERSION 3.20)
project(uav_slam)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)

# ORB-SLAM3 is built once by tools/setup_orb_slam3.sh, outside of colcon.
set(ORB_SLAM3_BUILD "${CMAKE_CURRENT_SOURCE_DIR}/../../external/ORB_SLAM3/build_uav"
  CACHE PATH "Where tools/setup_orb_slam3.sh built ORB-SLAM3")

if(EXISTS "${ORB_SLAM3_BUILD}/orb_slam3-targets.cmake")
  find_package(geometry_msgs REQUIRED)
  find_package(message_filters REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(std_srvs REQUIRED)
  find_package(tf2_eigen REQUIRED)
  find_package(tf2_ros REQUIRED)
  # What the ORB-SLAM3 library itself was linked with.
  find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs features2d calib3d)
  find_package(Eigen3 REQUIRED)
  find_package(Boost REQUIRED COMPONENTS serialization)
  find_package(OpenSSL REQUIRED COMPONENTS Crypto)
  find_package(Threads REQUIRED)
  include("${ORB_SLAM3_BUILD}/orb_slam3-targets.cmake")

  add_executable(orb_slam3_node src/orb_slam3_node.cpp)
  target_compile_features(orb_slam3_node PRIVATE cxx_std_17)
  target_link_libraries(orb_slam3_node
    orb_slam3
    message_filters::message_filters
    rclcpp::rclcpp
    tf2_eigen::tf2_eigen
    tf2_ros::tf2_ros
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${std_srvs_TARGETS})
  # The installed program must still find the library in external/.
  set_target_properties(orb_slam3_node PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
  install(TARGETS orb_slam3_node DESTINATION lib/${PROJECT_NAME})
else()
  # Do not stop here: the rest of the workspace works without SLAM.
  message(WARNING "ORB-SLAM3 is not built, so the SLAM node is left out. "
    "Run: bash tools/setup_orb_slam3.sh   and then colcon build again.")
endif()

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/check_slam.py
  scripts/map_route.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
