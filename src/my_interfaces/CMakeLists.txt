cmake_minimum_required(VERSION 3.8)
project(my_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# Tell ROS 2 to generate Python + C++ code from your .msg and .srv files 
rosidl_generate_interfaces(${PROJECT_NAME} 
    "msg/RobotStatus.msg" 
    "srv/SetSpeed.srv" 
    DEPENDENCIES std_msgs 
) 
  
ament_export_dependencies(rosidl_default_runtime) 

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()