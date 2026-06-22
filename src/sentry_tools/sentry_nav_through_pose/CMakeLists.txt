cmake_minimum_required(VERSION 3.10)
project(sentry_nav_through_pose)

## Use C++17 (ROS 2 Humble 推荐标准)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Find dependencies 
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# Find yaml-cpp
find_package(yaml-cpp QUIET)
if(NOT yaml-cpp_FOUND)
  # Try alternative name
  find_package(yaml_cpp QUIET)
endif()
if(NOT yaml-cpp_FOUND AND NOT yaml_cpp_FOUND)
  message(FATAL_ERROR "yaml-cpp not found. Please install it: sudo apt-get install libyaml-cpp-dev")
endif()

# Include directories
include_directories(include)

# ==============================================================
# 1. Pose collector executable (原有模块)
# ==============================================================
add_executable(pose_collector_node src/pose_collector.cpp)
ament_target_dependencies(pose_collector_node
  ament_index_cpp
  rclcpp
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  std_srvs
)

if(yaml-cpp_FOUND)
  target_link_libraries(pose_collector_node yaml-cpp)
elseif(yaml_cpp_FOUND)
  target_link_libraries(pose_collector_node yaml_cpp)
endif()

# ==============================================================
# 2. Nav through pose executable (原有模块)
# ==============================================================
add_executable(nav_through_pose_node src/nav_through_pose.cpp)
ament_target_dependencies(nav_through_pose_node
  ament_index_cpp
  rclcpp
  rclcpp_action
  nav2_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

if(yaml-cpp_FOUND)
  target_link_libraries(nav_through_pose_node yaml-cpp)
elseif(yaml_cpp_FOUND)
  target_link_libraries(nav_through_pose_node yaml_cpp)
endif()

# ==============================================================
# 3. Sequence Navigator executable
# ==============================================================
add_executable(sequence_navigator src/sequence_navigator.cpp)
ament_target_dependencies(sequence_navigator
  rclcpp
  rclcpp_action
  geometry_msgs
  nav2_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

add_executable(qifu src/qifu.cpp)
ament_target_dependencies(qifu
  rclcpp
  rclcpp_action
  geometry_msgs
  nav2_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# --- 重点修改 spin_ 部分 ---
add_executable(spin_node src/spin_.cpp)
ament_target_dependencies(spin_node
  rclcpp
  rclcpp_action
  geometry_msgs
  nav2_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

# ==============================================================
# 安装规则
# ==============================================================
# Install executables
install(TARGETS
  pose_collector_node
  nav_through_pose_node
  sequence_navigator
  qifu
  spin_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install config files
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()