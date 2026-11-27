"""Nav2 transit servers; simulation, map and TF are provided separately."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    directory = Path(__file__).resolve().parent
    params = RewrittenYaml(
        source_file=str(directory / 'nav2_params.yaml'), root_key='',
        param_rewrites={'global_frame': LaunchConfiguration('global_frame')},
        convert_types=True)
    trees = Path(get_package_share_directory('nav2_bt_navigator')) / 'behavior_trees'
    bt = str(trees / 'navigate_w_replanning_only_if_path_becomes_invalid.xml')
    common = [params, {'use_sim_time': True}]
    return LaunchDescription([
        DeclareLaunchArgument('global_frame', default_value='workcell'),
        Node(package='laser_filters', executable='scan_to_scan_filter_chain',
             name='nav2_scan_filter', output='screen', parameters=common,
             remappings=[('scan', '/scan'), ('scan_filtered', '/nav2/scan')]),
        Node(package='nav2_planner', executable='planner_server',
             name='planner_server', output='screen', parameters=common),
        Node(package='nav2_controller', executable='controller_server',
             name='controller_server', output='screen', parameters=common,
             remappings=[('cmd_vel', '/nav2/cmd_vel')]),
        Node(package='nav2_bt_navigator', executable='bt_navigator',
             name='bt_navigator', output='screen',
             parameters=common + [{'default_nav_to_pose_bt_xml': bt}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': ['planner_server', 'controller_server', 'bt_navigator']}]),
    ])
