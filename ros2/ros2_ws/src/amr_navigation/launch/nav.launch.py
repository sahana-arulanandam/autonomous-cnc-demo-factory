"""Nav2 (composed, one process) + static map->odom + amr_server (navigation/docking/loader actions)."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    share = get_package_share_directory('amr_navigation')
    params = os.path.join(share, 'config', 'nav2_params.yaml')
    bt = os.path.join(share, 'behavior_trees', 'navigate_bounded.xml')
    layout = os.path.join(get_package_share_directory('cell_sim'), 'config', 'cell_layout.yaml')
    lifecycle = ['map_server', 'planner_server', 'controller_server', 'behavior_server', 'bt_navigator']
    sim = {'use_sim_time': True}

    def comp(pkg, plugin, name, extra=None):
        return ComposableNode(package=pkg, plugin=plugin, name=name, parameters=[params, sim, extra or {}])

    return LaunchDescription([
        # odom origin == world origin (OdometryPublisher, verified) -> identity map->odom. Localization is
        # ASSUMED from ground truth in simulation (D-010), not estimated.
        Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_odom',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom'], parameters=[sim]),
        ComposableNodeContainer(
            name='nav2_container', namespace='', package='rclcpp_components',
            executable='component_container_isolated', output='screen', parameters=[sim],
            composable_node_descriptions=[
                comp('nav2_map_server', 'nav2_map_server::MapServer', 'map_server',
                     {'yaml_filename': os.path.join(share, 'maps', 'cell_map.yaml')}),
                comp('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server'),
                comp('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server'),
                comp('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server'),
                comp('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator',
                     {'default_nav_to_pose_bt_xml': bt}),
                ComposableNode(package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
                               name='lifecycle_manager_navigation',
                               parameters=[sim, {'autostart': True, 'node_names': lifecycle}]),
            ]),
        Node(package='amr_navigation', executable='amr_server', output='screen',
             parameters=[os.path.join(share, 'config', 'amr.yaml'), {'layout_file': layout}]),
    ])
