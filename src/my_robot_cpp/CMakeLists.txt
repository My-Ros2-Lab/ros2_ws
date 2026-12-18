cmake_minimum_required(VERSION 3.8)
project(my_robot_cpp)

# C++ versions of the Phase 2 mission nodes.
# They live in their own ament_cmake package because my_robot_pkg is a
# Python (ament_python) package and cannot compile C++.

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED) 
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

# ---- colour_detector ----
add_executable(colour_detector src/colour_detector.cpp)
ament_target_dependencies(colour_detector
  rclcpp sensor_msgs geometry_msgs cv_bridge)
target_link_libraries(colour_detector ${OpenCV_LIBS})

# ---- mission_controller ----
add_executable(mission_controller src/mission_controller.cpp)
ament_target_dependencies(mission_controller
  rclcpp rclcpp_action nav2_msgs geometry_msgs sensor_msgs lifecycle_msgs tf2_ros)

install(TARGETS colour_detector mission_controller
  DESTINATION lib/${PROJECT_NAME})

ament_package()
