# project name: ares_senrty_2026
# file name:    ares_slam_launch.py
# date:         2025-12-25
# 哨兵slam启动文件

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

def generate_launch_description():
    # 获取启动目录
    bringup_dir = get_package_share_directory("sentry_nav_bringup")
    # 输入参数声明
    namespace       = LaunchConfiguration("namespace")
    params_file     = LaunchConfiguration("params_file")
    use_sim_time    = LaunchConfiguration("use_sim_time")
    autostart       = LaunchConfiguration("autostart")
    use_respawn     = LaunchConfiguration("use_respawn")
    log_level       = LaunchConfiguration("log_level")
    # 变量
    lifecycle_nodes = ["map_saver"]
    # 创建我们自己的包含替换（substitutions）的临时 YAML 文件
    param_substitutions = {"use_sim_time": use_sim_time}
    # 配置参数
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )
    # 声明启动参数
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Top-level namespace"
        # 声明命名空间
    )
    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(bringup_dir, "params", "nav2_params.yaml"),
        # 声明参数文件
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="True",
        # 声明是否使用仿真时间
        description="Use simulation (Gazebo) clock if true",
    )
    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="True",
        # 声明是否自动启动nav2导航栈
        description="Automatically startup the nav2 stack", 
    )
    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        # 声明当节点发生崩溃时是否自动重启（respawn）。该选项仅在未启用组件化（composition）时生效。
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )
    declare_log_level_cmd = DeclareLaunchArgument(
        "log_level", default_value="info", description="log level"
        # 声明一个名为log_level的启动参数，默认值为 info，用于设置日志输出等级。
    )
    # 地图保存服务器
    start_map_saver_server_cmd = Node(
        package="nav2_map_server",
        executable="map_saver_server",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[configured_params],
    )
    # 生命周期管理
    start_lifecycle_manager_cmd = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_slam",
        output="screen",
        arguments=["--ros-args", "--log-level", log_level],
        parameters=[
            {"use_sim_time": use_sim_time},
            {"autostart": autostart},
            {"node_names": lifecycle_nodes},
        ],
    )
    # pointcloud到laserscan
    start_pointcloud_to_laserscan_node = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[configured_params],
        arguments=["--ros-args", "--log-level", log_level],
        remappings=[
            ("cloud_in", "terrain_map_ext"),
            ("scan", "obstacle_scan"),
        ],
    )
    # SLAM同步建图
    start_sync_slam_toolbox_node = Node(
        package="slam_toolbox",
        executable="sync_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[configured_params],
        arguments=["--ros-args", "--log-level", log_level],
        remappings=[
            ("/map", "map"),
            ("/map_metadata", "map_metadata"),
            ("/map_updates", "map_updates"),
        ],
    )
    # point_lio里程计
    start_point_lio_node = Node(
        package="point_lio",
        executable="pointlio_mapping",
        name="point_lio",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[
            configured_params,
            {"prior_pcd.enable": False},
            {"pcd_save.pcd_save_en": True},
        ],
        arguments=["--ros-args", "--log-level", log_level],
    )
    # 静态坐标转换
    start_static_transform_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher_map2odom",
        output="screen",
        arguments=
        [
            "--x","0.0",
            "--y","0.0",
            "--z","0.0",
            "--roll","0.0",
            "--pitch","0.0",
            "--yaw","0.0",
            "--frame-id","map",
            "--child-frame-id","odom",
        ],
    )

    ld = LaunchDescription()
    # 声明启动选项
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    # 运行地图保存程序服务器
    ld.add_action(start_map_saver_server_cmd)
    ld.add_action(start_lifecycle_manager_cmd)
    # 
    ld.add_action(start_pointcloud_to_laserscan_node)
    ld.add_action(start_sync_slam_toolbox_node)
    ld.add_action(start_point_lio_node)
    ld.add_action(start_static_transform_node)

    return ld