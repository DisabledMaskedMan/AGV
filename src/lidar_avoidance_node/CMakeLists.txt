cmake_minimum_required(VERSION 3.8)
project(lidar_avoidance_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters io segmentation visualization)
find_package(livox_ros_driver2 REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Plcmsg.msg"
  DEPENDENCIES std_msgs
)

add_executable(lidar_avoidance_node_exe
  src/main.cpp
  src/utils.cpp
)

ament_target_dependencies(lidar_avoidance_node_exe
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  pcl_conversions
  livox_ros_driver2
)

target_include_directories(lidar_avoidance_node_exe PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${PCL_INCLUDE_DIRS}
)

target_link_libraries(lidar_avoidance_node_exe
  ${PCL_LIBRARIES}
)

rosidl_get_typesupport_target(cpp_typesupport_target "${PROJECT_NAME}" "rosidl_typesupport_cpp")
target_link_libraries(lidar_avoidance_node_exe "${cpp_typesupport_target}")

install(TARGETS lidar_avoidance_node_exe
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
