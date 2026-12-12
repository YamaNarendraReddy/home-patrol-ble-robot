cmake_minimum_required(VERSION 3.8)
project(patrol_vision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(include ${OpenCV_INCLUDE_DIRS})

add_library(v4l2_capture src/v4l2_capture.cpp)
target_link_libraries(v4l2_capture ${OpenCV_LIBS})

add_executable(v4l2_camera_node src/v4l2_camera_node.cpp)
target_link_libraries(v4l2_camera_node v4l2_capture ${OpenCV_LIBS})
ament_target_dependencies(v4l2_camera_node
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
  image_transport
)

install(TARGETS
  v4l2_capture
  v4l2_camera_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_v4l2_capture test/test_v4l2_capture.cpp)
  target_link_libraries(test_v4l2_capture v4l2_capture ${OpenCV_LIBS})
endif()

ament_package()
