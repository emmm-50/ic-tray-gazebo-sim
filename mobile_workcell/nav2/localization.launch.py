"""Localize against a saved SLAM map calibrated to the workcell frame."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = str(Path(__file__).resolve().parent / 'amcl.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Saved map YAML path'),
        DeclareLaunchArgument('workcell_map_x', description='Map origin x in workcell (m)'),
        DeclareLaunchArgument('workcell_map_y', description='Map origin y in workcell (m)'),
        DeclareLaunchArgument('workcell_map_yaw', description='Map heading in workcell (rad)'),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', LaunchConfiguration('workcell_map_x'),
                        '--y', LaunchConfiguration('workcell_map_y'),
                        '--yaw', LaunchConfiguration('workcell_map_yaw'),
                        '--frame-id', 'workcell', '--child-frame-id', 'map']),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', parameters=[params, {'use_sim_time': True,
                 'yaml_filename': LaunchConfiguration('map')}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl',
             output='screen', parameters=[params, {'use_sim_time': True}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': ['map_server', 'amcl']}]),
    ])
