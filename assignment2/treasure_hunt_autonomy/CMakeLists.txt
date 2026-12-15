cmake_minimum_required(VERSION 3.8)
project(treasure_hunt_autonomy)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(plansys2_executor REQUIRED)
find_package(plansys2_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)

add_executable(move_to_executor src/move_to_executor.cpp)

ament_target_dependencies(move_to_executor
  rclcpp
  rclcpp_action
  nav2_msgs
  lifecycle_msgs
  plansys2_executor
  plansys2_msgs
)

install(TARGETS
  move_to_executor
  DESTINATION lib/${PROJECT_NAME}
)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()


find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc aruco)

add_executable(
  search_marker_executor
  src/search_marker_executor.cpp
)

ament_target_dependencies(
  search_marker_executor
  rclcpp
  sensor_msgs
  geometry_msgs
  cv_bridge
  lifecycle_msgs
  plansys2_executor
  std_msgs
)

target_include_directories(
  search_marker_executor PRIVATE ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(
  search_marker_executor ${OpenCV_LIBS}
)

install(
  TARGETS search_marker_executor
  DESTINATION lib/${PROJECT_NAME}
)


find_package(plansys2_problem_expert REQUIRED)
find_package(treasure_hunt_interfaces REQUIRED)

add_executable(
  read_clue_executor
  src/read_clue_executor.cpp
)

ament_target_dependencies(
  read_clue_executor
  rclcpp
  lifecycle_msgs
  plansys2_executor
  plansys2_problem_expert
  treasure_hunt_interfaces
  std_msgs
)

install(
  TARGETS read_clue_executor
  DESTINATION lib/${PROJECT_NAME}
)


add_executable(
  key_treasure_executor
  src/key_treasure_executor.cpp
)

ament_target_dependencies(
  key_treasure_executor
  rclcpp
  lifecycle_msgs
  plansys2_executor
  treasure_hunt_interfaces
)

install(
  TARGETS key_treasure_executor
  DESTINATION lib/${PROJECT_NAME}
)


find_package(plansys2_domain_expert REQUIRED)
find_package(plansys2_planner REQUIRED)
find_package(plansys2_msgs REQUIRED)

add_executable(
  mission_controller
  src/mission_controller.cpp
)

ament_target_dependencies(
  mission_controller
  rclcpp
  plansys2_domain_expert
  plansys2_problem_expert
  plansys2_planner
  plansys2_executor
  plansys2_msgs
)

install(
  TARGETS mission_controller
  DESTINATION lib/${PROJECT_NAME}
)


install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/run_mission_when_ready.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
