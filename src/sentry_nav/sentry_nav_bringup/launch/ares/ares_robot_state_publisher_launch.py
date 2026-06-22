# project name: ares_senrty_2026
# file name:    ares_robot_state_publisher_launch.py
# date:         2025-12-25
# 哨兵机器人状态启动文件

# NOTE：这个启动文件仅在导航模块单独运行时使用
# 它用于启动机器人状态发布器（robot state publisher）和关节状态发布器（joint state publisher）
# 但在完整的机器人系统中，这部分功能应由独立的机器人启动模块完成

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import PushRosNamespace, SetRemap

def generate_launch_description():
    # 获取启动目录
    pkg_sentry_robot_description_dir = get_package_share_directory("sentry_robot_description")
    # 声明输入参数
    namespace    = LaunchConfiguration("namespace")
    use_sim_time = LaunchConfiguration("use_sim_time")
    robot_name   = LaunchConfiguration("robot_name")
    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Top-level namespace",
    )
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock if true",
    )
    declare_robot_name_cmd = DeclareLaunchArgument(
        "robot_name",
        # default_value="pb2025_sentry_robot",
        default_value="ares2026_sentry_robot",
        description="The file name of the robot xmacro to be used",
    )
    bringup_cmd_group = GroupAction(
        [
            PushRosNamespace(namespace=namespace),
            SetRemap("/tf", "tf"),
            SetRemap("/tf_static", "tf_static"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(pkg_sentry_robot_description_dir,"launch","robot_description_launch.py",)),
                launch_arguments={
                    "namespace": namespace,
                    "use_sim_time": use_sim_time,
                    "robot_name": robot_name,
                    "use_rviz": "False",
                }.items(),
            ),
        ]
    )
    # 创建启动描述并填充
    ld = LaunchDescription()
    # 声明启动选项
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_robot_name_cmd)
    # 添加启动所有节点的操作
    ld.add_action(bringup_cmd_group)
    return ld
