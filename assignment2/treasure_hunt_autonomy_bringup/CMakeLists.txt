cmake_minimum_required(VERSION 3.8)
project(treasure_hunt_autonomy_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config map DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/generate_map.py DESTINATION lib/${PROJECT_NAME})

ament_package()
