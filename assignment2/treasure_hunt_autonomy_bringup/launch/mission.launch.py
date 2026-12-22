"""Oracle, PlanSys2, marker detector, action executors and mission controller."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    course = get_package_share_directory('treasure_hunt')
    bringup = get_package_share_directory('treasure_hunt_autonomy_bringup')
    plansys2 = get_package_share_directory('plansys2_bringup')

    params = [
        os.path.join(bringup, 'config', 'sim.yaml'),
        {'locations_file': LaunchConfiguration('locations_file')},
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'clues_file', default_value=os.path.join(course, 'config', 'clues.yaml'),
            description='The hunt, read only by the oracle'),
        DeclareLaunchArgument(
            'locations_file', default_value=os.path.join(course, 'config', 'locations.yaml'),
            description='Coordinates of the locations'),
        DeclareLaunchArgument(
            'domain_file', default_value=os.path.join(course, 'pddl', 'treasure_domain.pddl'),
            description='PDDL domain'),

        Node(
            package='treasure_hunt', executable='oracle', name='oracle', output='screen',
            parameters=[LaunchConfiguration('clues_file')]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                plansys2, 'launch', 'plansys2_bringup_launch_monolithic.py')),
            launch_arguments={'model_file': LaunchConfiguration('domain_file')}.items()),

        Node(
            package='aruco_hunt', executable='aruco_detector', output='screen',
            parameters=params),
        Node(
            package='treasure_hunt_autonomy', executable='action_executors', output='screen',
            parameters=params),
        Node(
            package='treasure_hunt_autonomy', executable='mission_controller', output='screen',
            parameters=params),
    ])
