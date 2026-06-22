#!/bin/bash
# 强制关闭所有ROS2相关进程

echo "正在强制关闭所有ROS2进程..."

# 先尝试正常关闭ROS2守护进程
ros2 daemon stop 2>/dev/null

# 强制关闭所有ROS2相关进程（按优先级）
pkill -9 -f "ares_sentry_start_sim_launch" 2>/dev/null
pkill -9 -f "ros2 launch" 2>/dev/null
pkill -9 -f "ros2_launch" 2>/dev/null
pkill -9 -f "component_container" 2>/dev/null
pkill -9 -f "nav2_container" 2>/dev/null

# 关闭所有ROS2节点进程
pkill -9 -f "terrainAnalysis" 2>/dev/null
pkill -9 -f "terrain_analysis" 2>/dev/null
pkill -9 -f "point_lio" 2>/dev/null
pkill -9 -f "loam_interface" 2>/dev/null
pkill -9 -f "sensor_scan_generation" 2>/dev/null
pkill -9 -f "fake_vel_transform" 2>/dev/null
pkill -9 -f "small_gicp_relocalization" 2>/dev/null
pkill -9 -f "controller_server" 2>/dev/null
pkill -9 -f "planner_server" 2>/dev/null
pkill -9 -f "smoother_server" 2>/dev/null
pkill -9 -f "behavior_server" 2>/dev/null
pkill -9 -f "bt_navigator" 2>/dev/null
pkill -9 -f "waypoint_follower" 2>/dev/null
pkill -9 -f "velocity_smoother" 2>/dev/null
pkill -9 -f "lifecycle_manager" 2>/dev/null

# 关闭RViz
pkill -9 -f rviz2 2>/dev/null
pkill -9 -f rviz 2>/dev/null

# 关闭Gazebo/仿真相关进程
pkill -9 -f "gz" 2>/dev/null
pkill -9 -f "gazebo" 2>/dev/null
pkill -9 -f "ign" 2>/dev/null
pkill -9 -f "ign_sim" 2>/dev/null

# 关闭所有Python进程（ROS2节点通常用Python）
# 注意：这会关闭所有Python进程，谨慎使用
# pkill -9 -f python3 2>/dev/null
# pkill -9 -f python 2>/dev/null

# 清理ROS2相关临时文件
rm -rf /tmp/launch_params_* 2>/dev/null

echo "所有ROS2进程已强制关闭！"
