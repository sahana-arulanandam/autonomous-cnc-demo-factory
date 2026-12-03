"""CNC demo - whole ROS side in one command (run INSIDE ros2_jazzy_hmi):

    ros2 launch factory_bringup cell.launch.py                  # Gazebo GUI + RViz2 (default)
    ros2 launch factory_bringup cell.launch.py gui:=false rviz:=false   # headless
    ros2 launch factory_bringup cell.launch.py record:=true     # + rosbag2 (MCAP) of the key topics

Starts: job manager (:8000), cnc_bridge, Gazebo (+GUI), ros_gz_bridge, world nodes, Nav2 + amr_server,
perception/inspection/feedback, orchestrator, RViz cell view + CELL CONTROL menu.
The controller side (LinuxCNC + gateway) runs in linuxcnc-trixie: ~/cnc_demo/scripts/start_controller.sh --gui
"""
import os
import time

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

RECORD_TOPICS = ['/cnc/status', '/cnc/program_state', '/cnc/joint_states', '/cnc/io_state', '/amr/state',
                 '/cell/state', '/odom', '/tf', '/tf_static', '/plan', '/diagnostics', '/perception/workpiece_pose',
                 '/sim/fault_plan', '/sim/parts', '/cell/commander_feedback']


def include(pkg, name, args=None):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share(pkg), 'launch', name)),
                                    launch_arguments=(args or {}).items())


def generate_launch_description():
    root = os.environ.get('CNC_DEMO', '/root/cnc_demo')
    layout = os.path.join(share('cell_sim'), 'config', 'cell_layout.yaml')
    gui, rviz, record = LaunchConfiguration('gui'), LaunchConfiguration('rviz'), LaunchConfiguration('record')
    bag = os.path.join(root, 'bags', time.strftime('cell_%Y%m%d_%H%M%S'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo GUI client'),
        DeclareLaunchArgument('rviz', default_value='true', description='RViz2 cell view + CELL CONTROL menu'),
        DeclareLaunchArgument('record', default_value='false', description='rosbag2 MCAP recording of key topics'),
        # project ROS isolation even if scripts/env.sh was not sourced (D-015)
        SetEnvironmentVariable('ROS_DOMAIN_ID', '42'),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        LogInfo(msg='CNC demo: controller must be running in linuxcnc-trixie (start_controller.sh). '
                    'Job API http://localhost:8000 (no UI) ; CLI: ros2 run cell_tools cellctl --help'),
        ExecuteProcess(name='job_manager', output='screen',
                       cmd=[os.path.join(root, 'job_manager', '.venv', 'bin', 'python'), '-m', 'uvicorn', 'app:app',
                            '--app-dir', os.path.join(root, 'job_manager'), '--host', '0.0.0.0', '--port', '8000',
                            '--log-level', 'warning']),
        Node(package='cnc_bridge', executable='cnc_bridge', output='screen',
             parameters=[os.path.join(share('cnc_bridge'), 'config', 'cnc_bridge.yaml')]),
        include('cell_sim', 'sim.launch.py', {'gz_gui': gui}),
        include('amr_navigation', 'nav.launch.py'),
        include('factory_bringup', 'cell_nodes.launch.py'),
        Node(package='cell_tools', executable='cell_markers', output='screen', parameters=[{'layout_file': layout}]),
        Node(package='cell_tools', executable='rviz_commander', output='screen'),
        Node(package='rviz2', executable='rviz2', output='log', condition=IfCondition(rviz),
             arguments=['-d', os.path.join(share('cell_tools'), 'config', 'cell.rviz')]),
        ExecuteProcess(condition=IfCondition(record), output='screen', name='rosbag',
                       cmd=['ros2', 'bag', 'record', '-s', 'mcap', '-o', bag, '--max-bag-duration', '600',
                            *RECORD_TOPICS]),
    ])
