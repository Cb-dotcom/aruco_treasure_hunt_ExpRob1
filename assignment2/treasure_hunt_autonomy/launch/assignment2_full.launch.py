"""One-command launch of the Assignment 2 simulated treasure hunt.

Run: ros2 launch treasure_hunt_autonomy assignment2_full.launch.py

All locations and clue content are read by existing runtime components; this
launch file does not encode the treasure-hunt route.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def include(package, filename, arguments=None):
    path = os.path.join(get_package_share_directory(package), 'launch', filename)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=(arguments or {}).items(),
    )


def performer(executable, arguments=None):
    return Node(
        package='treasure_hunt_autonomy',
        executable=executable,
        arguments=arguments or [],
        output='screen',
    )


def generate_launch_description():
    own = get_package_share_directory('treasure_hunt_autonomy')
    treasure = get_package_share_directory('treasure_hunt')
    nav2 = get_package_share_directory('nav2_bringup')
    # The professor's PDDL and original simulation remain untouched.
    source_domain = os.path.expanduser(
        '~/Desktop/Unige/assignment2_ws/src/treasure_hunt_assignment2/'
        'treasure_hunt/pddl/treasure_domain.pddl'
    )
    domain = source_domain if os.path.isfile(source_domain) else os.path.join(
        treasure, 'pddl', 'treasure_domain.pddl'
    )
    nav2_params = os.path.join(own, 'config', 'nav2_params.yaml')
    map_yaml = os.path.join(own, 'config', 'treasure_map.yaml')

    gz_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    models = os.path.expanduser('~/gazebo_models')
    new_gz_path = os.pathsep.join(p for p in (gz_path, models) if p)

    return LaunchDescription([
        DeclareLaunchArgument(
            'clues_file',
            default_value=os.path.join(treasure, 'config', 'clues.yaml'),
            description='Oracle clue configuration YAML',
        ),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', new_gz_path),
        include('erl1', 'spawn_assignment2.launch.py'),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            arguments=['/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'],
            output='screen',
        ),
        include('treasure_hunt_autonomy', 'test_localization.launch.py'),
        Node(
            package='nav2_map_server', executable='map_server', name='map_server',
            output='screen',
            parameters=[{'yaml_filename': map_yaml, 'use_sim_time': True}],
        ),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_treasure_map', output='screen',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'node_names': ['map_server'],
            }],
        ),
        include('nav2_bringup', 'navigation_launch.py', {
            'use_sim_time': 'True',
            'autostart': 'True',
            'params_file': nav2_params,
        }),
        include('plansys2_bringup', 'plansys2_bringup_launch_distributed.py', {
            'model_file': domain,
        }),
        Node(
            package='treasure_hunt',
            executable='oracle',
            name='oracle',
            parameters=[LaunchConfiguration('clues_file')],
            output='screen',
        ),
        performer('move_to_executor'),
        performer('search_marker_executor'),
        performer('read_clue_executor'),
        performer('key_treasure_executor', ['pick_key']),
        performer('key_treasure_executor', ['claim_treasure']),
        performer('run_mission_when_ready.py'),
    ])
