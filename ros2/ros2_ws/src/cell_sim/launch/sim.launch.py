"""Gazebo server (headless) + ros_gz_bridge + simulated-world nodes."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('cell_sim')
    world = os.path.join(share, 'worlds', 'factory_cell.sdf')
    layout = os.path.join(share, 'config', 'cell_layout.yaml')
    env = dict(os.environ)
    env.pop('DISPLAY', None)
    return LaunchDescription([
        DeclareLaunchArgument('gz', default_value='true', description='start the Gazebo server'),
        DeclareLaunchArgument('gz_gui', default_value='false', description='open the Gazebo GUI client'),
        ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', world], output='screen',
                       additional_env={'DISPLAY': ''}, condition=IfCondition(LaunchConfiguration('gz'))),
        # GUI is a separate client process: closing the window never stops the simulation
        ExecuteProcess(cmd=['gz', 'sim', '-g', '--gui-config', os.path.join(share, 'config', 'gz_gui.config')],
                       output='screen', condition=IfCondition(LaunchConfiguration('gz_gui'))),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge', output='screen',
             parameters=[{'config_file': os.path.join(share, 'config', 'gz_bridge.yaml')}]),
        # Gazebo publishes joint states every physics step (100 Hz); Python consumers get 25 Hz (C++ throttle)
        Node(package='topic_tools', executable='throttle', name='throttle_cnc_joints', output='screen',
             arguments=['messages', '/cell/cnc/joint_states_raw', '25.0', '/cell/cnc/joint_states']),
        Node(package='topic_tools', executable='throttle', name='throttle_amr_joints', output='screen',
             arguments=['messages', '/cell/amr/joint_states_raw', '25.0', '/cell/amr/joint_states']),
        Node(package='cell_sim', executable='cell_sim', output='screen',
             parameters=[{'layout_file': layout}]),
    ])
