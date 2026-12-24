cmake_minimum_required(VERSION 3.20)
project(uav_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/check_milestone_1.py
  scripts/check_milestone_2.py
  scripts/check_milestone_3.py
  scripts/check_milestone_4.py
  scripts/check_robustness.py
  scripts/check_stereo_depth.py
  scripts/export_map_to_png.py
  scripts/fly_route.py
  DESTINATION lib/${PROJECT_NAME}
)

# Imported by the checks, not run by itself.
install(FILES
  scripts/sensor_monitor.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_project test/test_project.py)
endif()

ament_package()
