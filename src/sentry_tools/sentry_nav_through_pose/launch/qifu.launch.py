import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory('sentry_nav_through_pose'),
        'config',
        'qifu.yaml'
    )
    sentry_nav_node = Node(
            package='sentry_nav_through_pose',
            executable='qifu',
            name='sentry_navigator',
            output='screen',
            parameters=[config_file],
            remappings=[
                ('/tf', '/red_standard_robot1/tf'),
                ('/tf_static', '/red_standard_robot1/tf_static')
            ]
        )
    return LaunchDescription([
        sentry_nav_node
    ])