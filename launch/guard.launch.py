"""Run this on exactly one Raspberry Pi in the corresponding robot namespace."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution([FindPackageShare("tb4_formation"), "config", "guard.yaml"])
    return LaunchDescription([
        DeclareLaunchArgument("robot", description="Robot namespace such as robot1"),
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument("use_sim_time", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("require_hazards", default_value="true", choices=["true", "false"]),
        Node(
            package="tb4_formation",
            executable="local_guard",
            namespace=LaunchConfiguration("robot"),
            output="screen",
            parameters=[
                LaunchConfiguration("config"),
                {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                 "require_hazards": ParameterValue(LaunchConfiguration("require_hazards"), value_type=bool)},
            ],
        ),
    ])
