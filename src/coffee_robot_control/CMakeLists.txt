cmake_minimum_required(VERSION 3.20)
project(coffee_robot_control)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
