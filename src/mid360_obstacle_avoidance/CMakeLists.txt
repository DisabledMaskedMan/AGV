cmake_minimum_required(VERSION 3.8)
project(mid360_obstacle_avoidance)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ObstacleStatus.msg"
  "msg/RoiState.msg"
  "msg/RoiCollection.msg"
  "msg/LoadingRoiContext.msg"
  "msg/VehiclePoseInput.msg"
  "msg/SecondBoxMotion.msg"
  "msg/SecondBoxDetectionState.msg"
  "msg/DynamicRoiState.msg"
  "srv/SetDynamicRoiMode.srv"
  "msg/DetectorConfig.msg"
  "srv/SetRoiBoundary.srv"
  "srv/ManageRois.srv"
  "srv/ApplyDetectorConfig.srv"
  DEPENDENCIES std_msgs
)

add_executable(mid360_obstacle_node src/mid360_obstacle_node.cpp)
target_compile_features(mid360_obstacle_node PRIVATE cxx_std_17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(mid360_obstacle_node PRIVATE -Wall -Wextra -Wpedantic)
endif()
ament_target_dependencies(mid360_obstacle_node rclcpp rcl_interfaces std_msgs std_srvs
  geometry_msgs sensor_msgs visualization_msgs interactive_markers livox_ros_driver2)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(mid360_obstacle_node "${cpp_typesupport_target}")

install(TARGETS mid360_obstacle_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/mid360_web_editor.py scripts/mid360_dynamic_input.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz web docs DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  add_executable(test_second_box_motion test/test_second_box_motion.cpp)
  target_include_directories(test_second_box_motion PRIVATE src)
  target_compile_features(test_second_box_motion PRIVATE cxx_std_17)
  target_compile_options(test_second_box_motion PRIVATE -UNDEBUG)
  add_test(NAME second_box_motion_math COMMAND test_second_box_motion)
  add_executable(test_dynamic_roi test/test_dynamic_roi.cpp)
  target_include_directories(test_dynamic_roi PRIVATE src)
  target_compile_features(test_dynamic_roi PRIVATE cxx_std_17)
  target_compile_options(test_dynamic_roi PRIVATE -UNDEBUG)
  add_test(NAME dynamic_roi_math COMMAND test_dynamic_roi)
  add_executable(test_cluster_detection test/test_cluster_detection.cpp)
  target_include_directories(test_cluster_detection PRIVATE src)
  target_compile_features(test_cluster_detection PRIVATE cxx_std_17)
  add_test(NAME cluster_detection COMMAND test_cluster_detection)
  set_tests_properties(cluster_detection PROPERTIES TIMEOUT 30)
  add_executable(test_roi_editor test/test_roi_editor.cpp)
  target_include_directories(test_roi_editor PRIVATE src)
  target_compile_features(test_roi_editor PRIVATE cxx_std_17)
  add_test(NAME roi_editor COMMAND test_roi_editor)
  set_tests_properties(roi_editor PROPERTIES TIMEOUT 30)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(obstacle_integration test/test_obstacle_node.py TIMEOUT 300
    ENV "MID360_NODE_EXECUTABLE=$<TARGET_FILE:mid360_obstacle_node>")
  ament_add_pytest_test(web_integration test/test_web_editor.py TIMEOUT 180
    ENV "MID360_NODE_EXECUTABLE=$<TARGET_FILE:mid360_obstacle_node>"
        "MID360_WEB_SCRIPT=${CMAKE_CURRENT_SOURCE_DIR}/scripts/mid360_web_editor.py")
  ament_add_pytest_test(multi_roi_integration test/test_multi_roi.py TIMEOUT 180
    ENV "MID360_NODE_EXECUTABLE=$<TARGET_FILE:mid360_obstacle_node>")
  ament_add_pytest_test(dynamic_roi_integration test/test_dynamic_roi.py TIMEOUT 180
    ENV "MID360_NODE_EXECUTABLE=$<TARGET_FILE:mid360_obstacle_node>")
  ament_add_pytest_test(second_box_motion_integration test/test_motion_integration.py TIMEOUT 90
    ENV "MID360_NODE_EXECUTABLE=$<TARGET_FILE:mid360_obstacle_node>")
  ament_add_pytest_test(dynamic_roi_display test/test_dynamic_display.py TIMEOUT 30)
  ament_add_pytest_test(roi_diagnostics_integration test/test_roi_diagnostics.py TIMEOUT 90
    ENV "MID360_NODE_EXECUTABLE=$<TARGET_FILE:mid360_obstacle_node>")
  ament_add_pytest_test(pipeline_timing test/test_pipeline_timing.py TIMEOUT 60
    ENV "MID360_WEB_SCRIPT=${CMAKE_CURRENT_SOURCE_DIR}/scripts/mid360_web_editor.py"
        "MID360_NODE_EXECUTABLE=$<TARGET_FILE:mid360_obstacle_node>")
  ament_add_pytest_test(lazy_display test/test_lazy_cloud.py TIMEOUT 45
    ENV "MID360_WEB_SCRIPT=${CMAKE_CURRENT_SOURCE_DIR}/scripts/mid360_web_editor.py")
  ament_add_pytest_test(web_transport test/test_web_transport.py TIMEOUT 60
    ENV "MID360_WEB_SCRIPT=${CMAKE_CURRENT_SOURCE_DIR}/scripts/mid360_web_editor.py")
  ament_add_pytest_test(public_display test/test_public_display.py TIMEOUT 90
    ENV "MID360_WEB_SCRIPT=${CMAKE_CURRENT_SOURCE_DIR}/scripts/mid360_web_editor.py")
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
