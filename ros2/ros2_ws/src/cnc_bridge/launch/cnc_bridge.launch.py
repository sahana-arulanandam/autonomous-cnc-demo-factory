import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('cnc_bridge'), 'config', 'cnc_bridge.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=cfg),
        Node(package='cnc_bridge', executable='cnc_bridge', name='cnc_bridge',
             parameters=[LaunchConfiguration('params')], output='screen'),
    ])
