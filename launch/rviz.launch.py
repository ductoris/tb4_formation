"""Visualize formation in the common map frame."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    sim_time = {'use_sim_time': ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool,
    )}
    names = {f'robot{index}': LaunchConfiguration(f'robot{index}') for index in range(1, 4)}
    remappings = [
        (f'/{key}/formation/trajectory', ['/', name, '/formation/trajectory'])
        for key, name in names.items()
    ]
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('map_topic', default_value='/robot1/map'),
        *[DeclareLaunchArgument(key, default_value=key) for key in names],
        Node(package='tb4_formation', executable='display', parameters=[sim_time, names]),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', PathJoinSubstitution([
                get_package_share_directory('tb4_formation'), 'rviz', 'formation.rviz',
            ])],
            parameters=[sim_time],
            remappings=[('/map', LaunchConfiguration('map_topic')), *remappings],
            output='screen',
        ),
    ])
