# 导航节点 launch 文件
# 用于启动多点导航功能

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
    waypoints_file = LaunchConfiguration("waypoints_file")
    loop = LaunchConfiguration("loop")
    goal_tolerance = LaunchConfiguration("goal_tolerance")
    
    # Declare the launch arguments
    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(pkg_share, "config", "nav_through_pose.yaml"),
        description="Full path to the ROS2 parameters file to use for nav through pose",
    )
    
    declare_waypoints_file_cmd = DeclareLaunchArgument(
        "waypoints_file",
        default_value="waypoints.yaml",
        description="Path to the waypoints file",
    )
    
    declare_loop_cmd = DeclareLaunchArgument(
        "loop",
        default_value="false",
        description="Whether to loop through waypoints",
    )
    
    declare_goal_tolerance_cmd = DeclareLaunchArgument(
        "goal_tolerance",
        default_value="0.5",
        description="Goal tolerance in meters",
    )
    
    # Nav Through Pose Node - 导航节点
    nav_through_pose_cmd = Node(
        package="sentry_nav_through_pose",
        executable="nav_through_pose_node",
        name="nav_through_pose",
        output="screen",
        parameters=[
            params_file,
            {
                "waypoints_file": waypoints_file,
                "loop": loop,
                "goal_tolerance": goal_tolerance,
            },
        ],
    )
    
    # Create the launch description and add all actions
    ld = LaunchDescription()
    
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_waypoints_file_cmd)
    ld.add_action(declare_loop_cmd)
    ld.add_action(declare_goal_tolerance_cmd)
    
    ld.add_action(nav_through_pose_cmd)
    
    return ld

