cmake_minimum_required(VERSION 3.22)

project(fan_robot_msg VERSION 0.1.0 LANGUAGES NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY msg DESTINATION share/${PROJECT_NAME})

ament_package()
