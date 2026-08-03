cmake_minimum_required(VERSION 3.8)
project(apriltag_pose)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies.
find_package(ament_cmake REQUIRED)
find_package(apriltag_pose_msgs REQUIRED)
find_package(apriltag_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core calib3d)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)

#
# Component library
#

add_library(apriltag_pose_component
  SHARED
    src/apriltag_pose/apriltag_pose_component.cpp
)

target_compile_features(apriltag_pose_component PUBLIC cxx_std_17)

target_include_directories(apriltag_pose_component
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${OpenCV_INCLUDE_DIRS}
)

ament_target_dependencies(apriltag_pose_component
  apriltag_pose_msgs
  apriltag_msgs
  builtin_interfaces
  geometry_msgs
  rcl_interfaces
  rclcpp
  rclcpp_action
  rclcpp_components
  sensor_msgs
  std_msgs
  tf2
  yaml_cpp_vendor
)

target_link_libraries(apriltag_pose_component
  ${OpenCV_LIBRARIES}
  yaml-cpp
)

rclcpp_components_register_nodes(apriltag_pose_component
  "apriltag_pose::AprilTagPoseComponent"
)

#
# Standalone executable
#

add_executable(apriltag_pose_node
  src/apriltag_pose_node.cpp
)

target_link_libraries(apriltag_pose_node
  apriltag_pose_component
)

ament_target_dependencies(apriltag_pose_node
  rclcpp
)

#
# Installation
#

install(
  TARGETS apriltag_pose_component
  EXPORT export_apriltag_pose
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  TARGETS apriltag_pose_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY
    launch
    config
  DESTINATION
    share/${PROJECT_NAME}
)

ament_export_targets(
  export_apriltag_pose
  HAS_LIBRARY_TARGET
)

ament_export_dependencies(
  apriltag_pose_msgs
  apriltag_msgs
  builtin_interfaces
  geometry_msgs
  rcl_interfaces
  rclcpp
  rclcpp_action
  rclcpp_components
  sensor_msgs
  std_msgs
  tf2
  yaml_cpp_vendor
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
