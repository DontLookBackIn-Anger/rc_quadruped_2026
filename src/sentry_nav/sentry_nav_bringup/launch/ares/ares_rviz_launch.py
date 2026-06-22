# project name: ares_senrty_2026
# file name:    ares_rviz_launch.py
# date:         2025-12-25
# 哨兵Rviz2启动文件

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # 获取启动目录
    bringup_dir = get_package_share_directory("sentry_nav_bringup")
    # 创建启动配置变量
    namespace           = LaunchConfiguration("namespace")
    rviz_config_file    = LaunchConfiguration("rviz_config")
    # 声明启动参数
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description=(
            "Top-level namespace. The value will be used to replace the "
            "<robot_namespace> keyword on the RViz config file."
        ),
    )
    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config",
        default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
        description="Full path to the RViz config file to use",
    )
    # Launch rviz
    start_rviz_cmd = Node(
        package="rviz2",
        executable="rviz2",
        namespace=namespace,
        arguments=["-d", rviz_config_file],
        output="screen",
        remappings=[
            ("/tf", "tf"),
            ("/tf_static", "tf_static"),
        ],
    )
    exit_event_handler = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=start_rviz_cmd,
            on_exit=EmitEvent(event=Shutdown(reason="rviz exited")),
        ),
    )

    # 创建启动描述并填充
    ld = LaunchDescription()
    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    # 声明启动选项
    ld.add_action(start_rviz_cmd)
    # 添加我们需要的其他节点和流程
    ld.add_action(exit_event_handler)
    return ld
