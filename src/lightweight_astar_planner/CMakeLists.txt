cmake_minimum_required(VERSION 3.8)
project(lightweight_astar_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(astar_planner_node src/astar_planner_node.cpp)
ament_target_dependencies(
  astar_planner_node
  rclcpp
  nav_msgs
  geometry_msgs
  visualization_msgs
)

target_compile_features(astar_planner_node PUBLIC cxx_std_17)

install(TARGETS
  astar_planner_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
