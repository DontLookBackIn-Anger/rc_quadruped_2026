# rc_quadruped_2026：四足仿真导航启动
# 在 ares_sentry_start_sim_launch 基础上：默认参数改为 rc_quadruped_2026_params.yaml，
# 并融合 dog_gazebo/gazebo.launch.py（Gazebo Sim + quadruped_8dof + 控制器 + IK 步态）。

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    bringup_dir = get_package_share_directory("sentry_nav_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    namespace = LaunchConfiguration("namespace")
    params_file = LaunchConfiguration("params_file")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    map_yaml_file = LaunchConfiguration("map")
    slam = LaunchConfiguration("slam")
    world = LaunchConfiguration("world")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_rviz = LaunchConfiguration("use_rviz")

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="顶层命名空间（与 nav2 参数 RewrittenYaml root_key 一致）",
    )
    declare_slam_cmd = DeclareLaunchArgument(
        "slam",
        default_value="False",
        description="是否运行 SLAM；True 时关闭 small_gicp 并发布 map->odom 静态 TF",
    )
    declare_world_cmd = DeclareLaunchArgument(
        "world",
        default_value="rmuc_2025",
        description="仿真世界名（决定默认 map / prior pcd 路径）",
    )
    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "map", "simulation", "")),
            world,
            TextSubstitution(text=".yaml"),
        ],
        description="地图 yaml 全路径",
    )
    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "pcd", "simulation", "")),
            world,
            TextSubstitution(text=".pcd"),
        ],
        description="先验点云全路径",
    )
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="True",
        description="是否使用仿真时钟",
    )
    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            bringup_dir, "config", "simulation", "rc_quadruped_2026_params.yaml"
        ),
        description="四足仿真 Nav2 等参数文件",
    )
    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="是否自动启动 Nav2 栈",
    )
    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="True",
        description="是否使用 component container",
    )
    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="节点崩溃是否自动重启",
    )
    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config_file",
        default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
        description="RViz 配置",
    )
    declare_use_rviz_cmd = DeclareLaunchArgument(
        "use_rviz",
        default_value="True",
        description="是否启动 RViz",
    )
    dog_gazebo_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("dog_gazebo"),
                "launch",
                "gazebo.launch.py",
            )
        )
    )

    # ============================================================
    # 四足腿部 TF 变换（body_link 为 URDF 根 link）
    # 坐标系约定：X 前，Y 左，Z 上
    # 注意：base_footprint -> base_link -> body_link 已在 URDF 中定义为 fixed joint
    # ============================================================

    # ---- 左前腿 FL ----
    static_tf_fl_upper = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_fl_upper",
        arguments=[
            "--x", "0.13", "--y", "0.12", "--z", "0",
            "--roll", "0", "--pitch", "0", "--yaw", "0",
            "--frame-id", "body_link", "--child-frame-id", "front_left_upper_link",
        ],
        namespace=namespace,
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
    )
    static_tf_fl_lower = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_fl_lower",
        arguments=[
            "--x", "0.0", "--y", "0.0", "--z", "0.08",
            "--roll", "0", "--pitch", "-0.5", "--yaw", "0",
            "--frame-id", "front_left_upper_link", "--child-frame-id", "front_left_lower_link",
        ],
        namespace=namespace,
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
    )

    # ---- 右后腿 RR ----
    static_tf_rr_upper = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_rr_upper",
        arguments=[
            "--x", "-0.13", "--y", "-0.12", "--z", "0",
            "--roll", "0", "--pitch", "0", "--yaw", "0",
            "--frame-id", "body_link", "--child-frame-id", "rear_right_upper_link",
        ],
        namespace=namespace,
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
    )
    static_tf_rr_lower = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_rr_lower",
        arguments=[
            "--x", "0.0", "--y", "0.0", "--z", "0.08",
            "--roll", "0", "--pitch", "-0.5", "--yaw", "0",
            "--frame-id", "rear_right_upper_link", "--child-frame-id", "rear_right_lower_link",
        ],
        namespace=namespace,
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
    )

    start_velodyne_convert_tool = Node(
        package="ign_sim_pointcloud_tool",
        executable="ign_sim_pointcloud_tool_node",
        name="ign_sim_pointcloud_tool",
        output="screen",
        namespace=namespace,
        parameters=[configured_params],
    )
    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "ares", "ares_rviz_launch.py")
        ),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file,
        }.items(),
    )
    bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "ares", "ares_bringup_launch.py")
        ),
        launch_arguments={
            "namespace": namespace,
            "slam": slam,
            "map": map_yaml_file,
            "prior_pcd_file": prior_pcd_file,
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "autostart": autostart,
            "use_composition": use_composition,
            "use_respawn": use_respawn,
        }.items(),
    )
    ld = LaunchDescription()
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(dog_gazebo_cmd)
    # 注意：base_footprint -> base_link -> body_link 已在 URDF 中定义为 fixed joint
    ld.add_action(static_tf_fl_upper)
    ld.add_action(static_tf_fl_lower)
    ld.add_action(static_tf_rr_upper)
    ld.add_action(static_tf_rr_lower)

    ld.add_action(start_velodyne_convert_tool)
    ld.add_action(bringup_cmd)
    ld.add_action(rviz_cmd)
    return ld
