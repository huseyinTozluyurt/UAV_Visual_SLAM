cmake_minimum_required(VERSION 3.20)
project(uav_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch models worlds
  DESTINATION share/${PROJECT_NAME}
)

# Lets Gazebo find model:// URIs once the workspace has been sourced.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/resource_path.dsv.in")

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_lab_layout test/test_lab_layout.py)
  ament_add_pytest_test(test_world test/test_world.py)
endif()

ament_package()
