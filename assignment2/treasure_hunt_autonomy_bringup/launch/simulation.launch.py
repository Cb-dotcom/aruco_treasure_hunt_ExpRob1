"""Gazebo with the treasure world and the erl1 robot, plus the laser scan needed by Nav2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    erl1 = get_package_share_directory('erl1')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),

        # aruco_box_* models
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.expanduser('~/gazebo_models')),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(erl1, 'launch', 'spawn_assignment2.launch.py')),
            launch_arguments={'rviz': LaunchConfiguration('rviz')}.items()),

        # erl1 does not bridge the laser
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='scan_bridge',
            arguments=['/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'],
            parameters=[{'use_sim_time': True}]),
    ])
