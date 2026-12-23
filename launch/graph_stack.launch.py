"""Run the production nodes with the ROS graph simulator's optional command relay."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    share = Path(get_package_share_directory('tb4_formation'))
    relay = LaunchConfiguration('relay').perform(context) == 'true'
    guards = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'guard.launch.py')),
            launch_arguments={'robot': f'robot{index}'}.items(),
        ) for index in range(1, 4)
    ]
    return [*guards, Node(
        package='tb4_formation', executable='coordinator', output='screen',
        parameters=[str(share / 'config' / 'formation.yaml'), {'require_amcl': False}],
        remappings=[('/robot2/formation/cmd_vel', '/trial/robot2_coordinator_cmd')] if relay else [],
    )]


def generate_launch_description():
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '73':
        raise RuntimeError('the simulated graph requires ROS_LOCALHOST_ONLY=1 and ROS_DOMAIN_ID=73')
    return LaunchDescription([
        DeclareLaunchArgument('relay', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=setup),
    ])
