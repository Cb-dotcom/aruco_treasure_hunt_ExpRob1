"""Localization (AMCL) and navigation (Nav2) on the map of the treasure world."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('treasure_hunt_autonomy_bringup')
    params = os.path.join(bringup, 'config', 'nav2_params.yaml')
    map_file = os.path.join(bringup, 'map', 'treasure_map.yaml')

    # (package, executable), started in this order by the lifecycle manager
    servers = [
        ('nav2_map_server', 'map_server'),
        ('nav2_amcl', 'amcl'),
        ('nav2_controller', 'controller_server'),
        ('nav2_planner', 'planner_server'),
        ('nav2_behaviors', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator'),
    ]

    return LaunchDescription([
        *[Node(
            package=package, executable=executable, name=executable, output='screen',
            parameters=[params, {'yaml_filename': map_file}])
          for package, executable in servers],
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', output='screen',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'node_names': [executable for _, executable in servers],
            }]),
    ])
