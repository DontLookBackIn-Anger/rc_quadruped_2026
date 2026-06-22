# 采集节点 launch 文件
# 用于启动采集导航点功能

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Get the package share directory
    pkg_share = get_package_share_directory("sentry_nav_through_pose")
    
    # Create the launch configuration variables
    params_file = LaunchConfiguration("params_file")
    collector_mode = LaunchConfiguration("collector_mode")
    collector_distance = LaunchConfiguration("collector_distance")
    
    # Declare the launch arguments
    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(pkg_share, "config", "pose_collector.yaml"),
        description="Full path to the ROS2 parameters file to use for pose collector",
    )
    
    declare_collector_mode_cmd = DeclareLaunchArgument(
        "collector_mode",
        default_value="manual",
        description="Collection mode: 'manual' or 'auto'",
    )
    
    declare_collector_distance_cmd = DeclareLaunchArgument(
        "collector_distance",
        default_value="0.8",
        description="Auto record distance threshold in meters (only used when mode is 'auto')",
    )
    
    # Pose Collector Node - 采集节点
    pose_collector_cmd = Node(
        package="sentry_nav_through_pose",
        executable="pose_collector_node",
        name="pose_collector",
        output="screen",
        parameters=[
            params_file,
            {
                "mode": collector_mode,
                "auto_record_distance": collector_distance,
            },
        ],
        remappings=[
            ("/goal_pose", "/goal_pose"),
        ],
    )
    
    # Create the launch description and add all actions
    ld = LaunchDescription()
    
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_collector_mode_cmd)
    ld.add_action(declare_collector_distance_cmd)
    
    ld.add_action(pose_collector_cmd)
    
    return ld

