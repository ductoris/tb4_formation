"""Start three isolated AMCL instances on the same occupancy map."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace


def setup(context):
    bringup = get_package_share_directory("nav2_bringup")
    nav = get_package_share_directory("turtlebot4_navigation")
    launch_file = PathJoinSubstitution([bringup, "launch", "localization_launch.py"])
    params = PathJoinSubstitution([nav, "config", "localization.yaml"])
    namespaces = [
        LaunchConfiguration(f"robot{i}").perform(context).strip("/") for i in range(1, 4)
    ]
    if len(set(namespaces)) != 3 or not all(namespaces):
        raise ValueError("Set three distinct nonempty robot namespaces")
    return [
        GroupAction([
            PushRosNamespace(namespace),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(launch_file),
                launch_arguments={
                    "namespace": namespace,
                    "map": LaunchConfiguration("map"),
                    "params_file": params,
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "use_composition": "False",
                }.items(),
            ),
        ])
        for namespace in namespaces
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("map", description="Absolute path to the common occupancy-map YAML"),
        DeclareLaunchArgument("use_sim_time", default_value="false", choices=["true", "false"]),
        *[DeclareLaunchArgument(f"robot{i}", default_value=f"robot{i}") for i in range(1, 4)],
        OpaqueFunction(function=setup),
    ])
