cmake_minimum_required(VERSION 3.8)
project(global_pcd_planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(pcl_conversions REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(traj_utils REQUIRED)
find_package(drone_task_interfaces REQUIRED)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

# --- global_pcd_planner_node ---
add_executable(global_pcd_planner_node src/global_pcd_planner_node.cpp)

target_include_directories(global_pcd_planner_node SYSTEM PRIVATE
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)

target_link_libraries(global_pcd_planner_node
  ${PCL_LIBRARIES}
)

ament_target_dependencies(global_pcd_planner_node
  geometry_msgs
  nav_msgs
  pcl_conversions
  rclcpp
  sensor_msgs
  std_msgs
  traj_utils
  drone_task_interfaces
)

# --- goal_type_panel (RViz plugin) ---
add_library(goal_type_panel SHARED
  src/goal_type_panel.cpp
  include/global_pcd_planner/goal_type_panel.hpp
)

target_include_directories(goal_type_panel PRIVATE
  include
)

ament_target_dependencies(goal_type_panel
  geometry_msgs
  rclcpp
  rviz_common
  std_msgs
  traj_utils
  drone_task_interfaces
)

target_link_libraries(goal_type_panel
  Qt5::Widgets
)

# --- install ---
install(TARGETS global_pcd_planner_node goal_type_panel
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(FILES plugin_description.xml
  DESTINATION share/${PROJECT_NAME}
)

pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

ament_package()
