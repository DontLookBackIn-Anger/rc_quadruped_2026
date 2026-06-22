import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, SetEnvironmentVariable)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # 1. 获取功能包目录
    pkg_decision_dir = get_package_share_directory("decision")

    # 2. 创建 Launch 配置变量
    namespace = LaunchConfiguration("namespace")
    params_file = LaunchConfiguration("params_file")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")
    use_sim_time = LaunchConfiguration("use_sim_time")

    # 3. 使用 RewrittenYaml 动态重写 YAML 文件
    # 这样可以自动将 yaml 中的参数挂载到指定的 namespace 下
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    # 4. 设置环境变量（优化终端日志输出）
    stdout_linebuf_envvar = SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1")
    colorized_output_envvar = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")

    # 5. 声明 Launch 参数
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Top-level namespace",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(pkg_decision_dir, "config", "rc_decision.yaml"),
        description="Full path to the ROS 2 parameters file to use for all launched nodes",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="True",
        description="Whether to respawn if a node crashes.",
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        "log_level",
        default_value="info",
        description="log level",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="False",
        description="Use simulation (Gazebo) clock if True",
    )

    # 6. 定义具体的节点启动动作（加入组中统一管理命名空间和 TF 重映射）
    bringup_cmd_group = GroupAction(
        [
            # 推入全局命名空间
            PushRosNamespace(namespace),
            
            # 解决多机器人的 TF 树冲突问题
            SetRemap("/tf", "tf"),
            SetRemap("/tf_static", "tf_static"),
            
            # 启动状态机决策节点
            Node(
                package="decision",
                executable="rc_decision_node",
                name="rc_decision_node",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params, {'use_sim_time': use_sim_time}],
                arguments=["--ros-args", "--log-level", log_level],
            ),
        ]
    )

    # 7. 创建并填充 LaunchDescription
    ld = LaunchDescription()

    # 添加环境变量
    ld.add_action(stdout_linebuf_envvar)
    ld.add_action(colorized_output_envvar)

    # 添加参数声明
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_use_sim_time_cmd)

    # 添加节点启动组
    ld.add_action(bringup_cmd_group)

    return ld