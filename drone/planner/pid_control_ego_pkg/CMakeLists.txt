cmake_minimum_required(VERSION 3.8)
project(pid_control_ego_pkg)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(angles REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(drone_task_interfaces REQUIRED)

add_executable(position_pid_controller src/pid_controller.cpp)
ament_target_dependencies(position_pid_controller
  rclcpp
  nav_msgs
  std_msgs
  geometry_msgs
  tf2
  angles
  quadrotor_msgs
  visualization_msgs
)
target_include_directories(position_pid_controller PRIVATE include)
target_compile_options(position_pid_controller PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS position_pid_controller
  DESTINATION lib/${PROJECT_NAME})

# Standalone VisionPIDController test node (bbox-only, no odom/height)
add_executable(vision_pid_test_node
  src/vision_pid_test_node.cpp
  src/vision_pid_controller.cpp)
ament_target_dependencies(vision_pid_test_node
  rclcpp
  quadrotor_msgs
  drone_task_interfaces
)
target_include_directories(vision_pid_test_node PRIVATE include)
target_compile_options(vision_pid_test_node PRIVATE -Wall -Wextra)

install(TARGETS vision_pid_test_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.launch.py")

ament_export_include_directories(include/${PROJECT_NAME})

ament_package()
