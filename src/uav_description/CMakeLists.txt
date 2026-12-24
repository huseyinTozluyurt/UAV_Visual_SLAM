cmake_minimum_required(VERSION 3.20)
project(uav_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch meshes urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_robot_model test/test_robot_model.py)
endif()

ament_package()
