cmake_minimum_required(VERSION 3.20)
project(stereo_camera)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch urdf
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
