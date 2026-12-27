cmake_minimum_required(VERSION 3.20)
project(coffee_robot_navigation)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})  # the shared code
install(DIRECTORY behavior_trees config launch maps rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/auto_tour.py scripts/save_map.py scripts/check_map.py scripts/make_zones.py scripts/go_to.py scripts/make_markers.py scripts/position_memory.py
  DESTINATION lib/${PROJECT_NAME})
ament_package()
