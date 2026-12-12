cmake_minimum_required(VERSION 3.8)
project(patrol_sensors)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(patrol_msgs REQUIRED)

include_directories(include)

add_library(sensor_fusion src/sensor_fusion.cpp)
add_library(esp32_protocol src/esp32_protocol.cpp)

add_executable(tof_ultrasonic_fusion_node src/tof_ultrasonic_fusion_node.cpp)
target_link_libraries(tof_ultrasonic_fusion_node sensor_fusion)
ament_target_dependencies(tof_ultrasonic_fusion_node
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  patrol_msgs
)

add_executable(domestic_sensor_sim_node src/domestic_sensor_sim_node.cpp)
ament_target_dependencies(domestic_sensor_sim_node
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

add_executable(esp32_serial_bridge_node src/esp32_serial_bridge_node.cpp)
target_link_libraries(esp32_serial_bridge_node esp32_protocol)
ament_target_dependencies(esp32_serial_bridge_node
  rclcpp
  sensor_msgs
  patrol_msgs
)

install(TARGETS
  sensor_fusion
  esp32_protocol
  tof_ultrasonic_fusion_node
  domestic_sensor_sim_node
  esp32_serial_bridge_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_sensor_fusion test/test_sensor_fusion.cpp)
  target_link_libraries(test_sensor_fusion sensor_fusion)
  ament_add_gtest(test_esp32_protocol test/test_esp32_protocol.cpp)
  target_link_libraries(test_esp32_protocol esp32_protocol)
endif()

ament_package()
