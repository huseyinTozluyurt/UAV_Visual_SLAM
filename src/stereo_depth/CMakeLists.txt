cmake_minimum_required(VERSION 3.20)
project(stereo_depth)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(stereo_msgs REQUIRED)

add_library(depth_image_node SHARED src/depth_image_node.cpp)
target_compile_features(depth_image_node PUBLIC cxx_std_17)
target_compile_options(depth_image_node PRIVATE -Wall -Wextra)
target_link_libraries(depth_image_node
  rclcpp::rclcpp
  rclcpp_components::component
  ${sensor_msgs_TARGETS}
  ${stereo_msgs_TARGETS}
)
rclcpp_components_register_nodes(depth_image_node "stereo_depth::DepthImageNode")

install(TARGETS depth_image_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_depth_image_node test/test_depth_image_node.py)
endif()

ament_package()
