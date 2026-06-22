import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory('sentry_nav_through_pose'),
        'config',
        'sequence_navigator.yaml'
    )

    sentry_nav_node = Node(
        package='sentry_nav_through_pose',
        executable='sequence_navigator',
        name='sentry_navigator',
        output='screen',
        parameters=[
            config_file  # 现在只需加载 YAML 即可，use_sim_time 已包含在内
        ],
        # 将节点的 TF 订阅重映射到包含命名空间的真实话题上
        remappings=[
            ('/tf', '/red_standard_robot1/tf'),
            ('/tf_static', '/red_standard_robot1/tf_static')
        ]
    )

    return LaunchDescription([
        sentry_nav_node
    ])