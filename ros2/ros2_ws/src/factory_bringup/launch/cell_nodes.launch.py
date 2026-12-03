"""Cell capability nodes (perception, inspection, feedback) + the orchestrator."""
import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    layout = os.path.join(share('cell_sim'), 'config', 'cell_layout.yaml')
    return LaunchDescription([
        Node(package='factory_bringup', executable='cell_services', output='screen',
             parameters=[os.path.join(share('workpiece_perception'), 'config', 'perception.yaml'),
                         os.path.join(share('inspection_system'), 'config', 'inspection.yaml'),
                         {'layout_file': layout}]),
        Node(package='factory_orchestrator', executable='orchestrator', output='screen',
             parameters=[os.path.join(share('factory_orchestrator'), 'config', 'orchestrator.yaml')]),
    ])
