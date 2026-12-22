cmake_minimum_required(VERSION 3.8)
project(treasure_hunt_autonomy)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(aruco_hunt_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(plansys2_domain_expert REQUIRED)
find_package(plansys2_executor REQUIRED)
find_package(plansys2_msgs REQUIRED)
find_package(plansys2_planner REQUIRED)
find_package(plansys2_problem_expert REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(treasure_hunt_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc aruco)
find_package(sensor_msgs REQUIRED)

include_directories(include)

add_executable(action_executors
  src/action_executors.cpp
  src/locations.cpp
  src/move_to_executor.cpp
)
ament_target_dependencies(action_executors
  aruco_hunt_interfaces geometry_msgs lifecycle_msgs nav2_msgs plansys2_executor
  plansys2_problem_expert rclcpp rclcpp_action std_msgs treasure_hunt_interfaces
)
target_link_libraries(action_executors ${YAML_CPP_LIBRARIES})

add_executable(mission_controller src/mission_controller.cpp)
ament_target_dependencies(mission_controller
  plansys2_domain_expert plansys2_executor plansys2_msgs plansys2_planner plansys2_problem_expert
  rclcpp
)

add_executable(search_marker_executor src/search_marker_executor.cpp)
ament_target_dependencies(search_marker_executor cv_bridge geometry_msgs lifecycle_msgs plansys2_executor rclcpp sensor_msgs std_msgs)
target_link_libraries(search_marker_executor ${OpenCV_LIBS})

add_executable(read_clue_executor src/read_clue_executor.cpp)
ament_target_dependencies(read_clue_executor lifecycle_msgs plansys2_executor plansys2_problem_expert rclcpp std_msgs treasure_hunt_interfaces)

add_executable(key_treasure_executor src/key_treasure_executor.cpp)
ament_target_dependencies(key_treasure_executor lifecycle_msgs plansys2_executor rclcpp treasure_hunt_interfaces)

install(TARGETS action_executors mission_controller search_marker_executor read_clue_executor key_treasure_executor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/run_mission_when_ready.py DESTINATION lib/${PROJECT_NAME})

ament_package()
