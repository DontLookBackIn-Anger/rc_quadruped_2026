import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    package_name = 'sentry_nav_through_pose'
    config = os.path.join(get_package_share_directory(package_name), 'config', 'spin_.yaml')

    return LaunchDescription([
        Node(
            package=package_name,
            executable='spin_node',
            namespace='red_standard_robot1',
            name='physical_spinner_node',
            output='screen',
            parameters=[config],
            # 【关键修复】必须重映射 TF 话题，否则节点听不到数据
            remappings=[
                ('/tf', '/tf'),
                ('/tf_static', '/tf_static'),
            ]
        )
    ])