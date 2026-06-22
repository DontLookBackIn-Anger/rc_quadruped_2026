# project name: ares_senrty_2026
# file name:    ares_bringup_launch.py
# date:         2025-12-25
# description:  ares启动文件(实车)--通过修改slam决定建图还是导航
# 哨兵bringup启动文件

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument,GroupAction,IncludeLaunchDescription,SetEnvironmentVariable)
from launch.conditions import (IfCondition,LaunchConfigurationEquals,LaunchConfigurationNotEquals)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import ReplaceString, RewrittenYaml

def generate_launch_description():
    # 获取启动目录
    bringup_dir = get_package_share_directory("sentry_nav_bringup")
    launch_dir  = os.path.join(bringup_dir, "launch")
    # 声明输入参数
    namespace       = LaunchConfiguration("namespace")
    slam            = LaunchConfiguration("slam")
    map_yaml_file   = LaunchConfiguration("map")
    prior_pcd_file  = LaunchConfiguration("prior_pcd_file")
    use_sim_time    = LaunchConfiguration("use_sim_time")
    params_file     = LaunchConfiguration("params_file")
    autostart       = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn     = LaunchConfiguration("use_respawn")
    log_level       = LaunchConfiguration("log_level")

    # 创建我们自己的包含替换（substitutions）的临时 YAML 文件
    param_substitutions = {"use_sim_time": use_sim_time, "yaml_filename": map_yaml_file}
    # 当系统运行于多机器人场景时，通过在参数文件中引入 <robot_namespace> 占位符，
    # 并在 launch 阶段根据传入的命名空间参数进行动态替换，实现了对多机器人配置的统一管理与灵活部署。
    params_file = ReplaceString(
        source_file=params_file,
        replacements={"<robot_namespace>": ("")},
        condition=LaunchConfigurationEquals("namespace", ""),
    )
    params_file = ReplaceString(
        source_file=params_file,
        replacements={"<robot_namespace>": ("/", namespace)},
        condition=LaunchConfigurationNotEquals("namespace", ""),
    )
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )
    stdout_linebuf_envvar = SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1")
    colorized_output_envvar = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Top-level namespace"
    )
    declare_slam_cmd = DeclareLaunchArgument(
        "slam",
        default_value="False",
        description="Whether run a SLAM"
    )
    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map",
        description="Full path to map yaml file to load"
    )
    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file",
        description="Full path to prior PCD file to load"
    )
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock if true",
    )
    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(bringup_dir, "params", "nav2_params.yaml"),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )
    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically startup the nav2 stack",
    )
    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="True",
        description="Whether to use composed bringup",
    )
    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )
    declare_log_level_cmd = DeclareLaunchArgument(
        "log_level",
        default_value="info",
        description="log level"
    )
    # 指定要执行的动作
    bringup_cmd_group = GroupAction(
        [
            PushRosNamespace(namespace=namespace), # 把下面所有节点放到指定的 ROS 命名空间下
            # TF话题重映射、保证TF仍然是“全局共享”的，而不是被namespace影响
            SetRemap("/tf", "tf"),
            SetRemap("/tf_static", "tf_static"),
            # 启动组件容器（仅在 composition 模式下）
            Node(
                condition=IfCondition(use_composition),
                name="nav2_container",
                package="rclcpp_components",
                executable="component_container_isolated",
                parameters=[configured_params, {"autostart": autostart}],
                arguments=["--ros-args", "--log-level", log_level],
                output="screen",
            ),
            # 包含 SLAM 启动文件
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, "ares","ares_slam_launch.py")),
                condition=IfCondition(slam),
                launch_arguments={
                    "namespace": namespace,
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "use_respawn": use_respawn,
                    "params_file": params_file,
                }.items(),
            ),
            # 包含 Localization 启动文件（和 SLAM 互斥）
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, "ares","ares_localization_launch.py")),
                condition=IfCondition(PythonExpression(["not ", slam])),
                launch_arguments={
                    "namespace": namespace,
                    "map": map_yaml_file,
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "params_file": params_file,
                    "prior_pcd_file": prior_pcd_file,
                    "use_composition": use_composition,
                    "use_respawn": use_respawn,
                    "container_name": "nav2_container",
                }.items(),
            ),
            # 包含 Navigation 启动文件（始终启动）
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, "ares","ares_navigation_launch.py")),
                launch_arguments={
                    "namespace": namespace,
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "params_file": params_file,
                    "use_composition": use_composition,
                    "use_respawn": use_respawn,
                    "container_name": "nav2_container",
                }.items(),
            ),
        ]
    )
    # 创建启动描述并填充
    ld = LaunchDescription()
    # 设置环境变量
    ld.add_action(stdout_linebuf_envvar)
    ld.add_action(colorized_output_envvar)
    # 声明启动选项
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    # 添加操作以启动所有导航节点
    ld.add_action(bringup_cmd_group)
    return ld
