"""Everything: simulation, navigation and mission.

    ros2 launch treasure_hunt_autonomy_bringup treasure_hunt.launch.py
    ros2 launch treasure_hunt_autonomy_bringup treasure_hunt.launch.py clues_file:=/path/clues.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    launch_dir = os.path.join(
        get_package_share_directory('treasure_hunt_autonomy_bringup'), 'launch')

    # The launch arguments (clues_file, locations_file, domain_file, rviz) pass through.
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, name + '.launch.py')))
        for name in ('simulation', 'navigation', 'mission')
    ])
