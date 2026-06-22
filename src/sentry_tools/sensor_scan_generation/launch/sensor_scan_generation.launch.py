from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    namespace           = LaunchConfiguration("namespace")
    lidar_frame         = LaunchConfiguration("lidar_frame")
    base_frame          = LaunchConfiguration("base_frame")
    robot_base_frame    = LaunchConfiguration("robot_base_frame")
    #   将完全限定名称映射到相对名称，以便节点的命名空间可以被添加。
    #   在变换（tf）的情况下，目前，似乎没有更好的选择
    #   https://github.com/ros/geometry2/issues/32
    #   https://github.com/ros/robot_state_publisher/pull/30
    #   TODO（orduno）替换为“PushNodeRemapping”
    #              https://github.com/ros2/launch_ros/issues/56
    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    declare_namespace = DeclareLaunchArgument(
        "namespace", 
        default_value="", 
        description="Namespace for the node"
    )
    #   
    declare_lidar_frame = DeclareLaunchArgument(
        "lidar_frame",
        default_value="front_mid360",
        description="Frame ID for LiDAR sensor",
    )
    #   
    declare_base_frame = DeclareLaunchArgument(
        "base_frame",
        default_value="chassis",
        description="Frame ID for Vehicle Base",
    )
    #
    declare_robot_base_frame = DeclareLaunchArgument(
        "robot_base_frame",
        default_value="gimbal_yaw",
        description="Frame ID for Gimbal",
    )
    #   
    start_sensor_scan_generation = Node(
        package="sensor_scan_generation",
        executable="sensor_scan_generation_node",
        namespace=namespace,
        output="screen",
        remappings=remappings,
        parameters=[
            {"lidar_frame": lidar_frame},
            {"base_frame": base_frame},
            {"robot_base_frame": robot_base_frame},
        ],
    )
    ld = LaunchDescription()
    # Add the actions
    ld.add_action(declare_namespace)
    ld.add_action(declare_lidar_frame)
    ld.add_action(declare_base_frame)
    ld.add_action(declare_robot_base_frame)
    ld.add_action(start_sensor_scan_generation)
    return ld
