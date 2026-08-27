from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    pkg_share = get_package_share_directory('docklink_uav_cpp')
    config_file = os.path.join(pkg_share, 'config', 'uav.yaml')

    return LaunchDescription([
        Node(
            package='docklink_uav_cpp',
            executable='uav_core_node',
            name='uav_core_node',
            output='screen',
            parameters=[config_file],
        ),
    ])
