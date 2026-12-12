cmake_minimum_required(VERSION 3.8)
project(patrol_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(patrol_msgs REQUIRED)

include_directories(include)

add_library(patrol_planner src/patrol_planner.cpp)

add_executable(patrol_controller_node src/patrol_controller_node.cpp)
target_link_libraries(patrol_controller_node patrol_planner)
ament_target_dependencies(patrol_controller_node
  rclcpp
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  patrol_msgs
)

install(TARGETS
  patrol_planner
  patrol_controller_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_patrol_planner test/test_patrol_planner.cpp)
  target_link_libraries(test_patrol_planner patrol_planner)
endif()

ament_package()
