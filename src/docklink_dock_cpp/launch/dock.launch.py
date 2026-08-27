from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    pkg_share = get_package_share_directory('docklink_dock_cpp')
    config_file = os.path.join(pkg_share, 'config', 'dock.yaml')

    return LaunchDescription([
        Node(
            package='docklink_dock_cpp',
            executable='dock_gpsd_bridge_node',
            name='dock_gpsd_bridge_node',
            output='screen',
            parameters=[config_file],
        ),
        Node(
            package='docklink_dock_cpp',
            executable='dock_core_node',
            name='dock_core_node',
            output='screen',
            parameters=[config_file],
        ),
    ])
