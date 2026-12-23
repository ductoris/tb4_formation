"""Launch the laptop controller with optional localization, Nav2, and RViz."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    share = Path(get_package_share_directory("tb4_formation"))

    def value(name):
        return LaunchConfiguration(name).perform(context)

    def include(name, **arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch" / name)),
            launch_arguments=arguments.items(),
        )

    use_sim_time = value("use_sim_time")
    robots = [value(f"robot{i}").strip("/") for i in range(1, 4)]
    if len(set(robots)) != 3 or not all(robots):
        raise ValueError("Set three distinct nonempty robot namespaces")
    nodes = []
    if value("localization") == "true":
        if not Path(value("map")).is_file():
            raise ValueError("Use map:=/absolute/path/to/map.yaml with localization:=true")
        nodes.append(include(
            "localization.launch.py", map=value("map"), use_sim_time=use_sim_time,
            **{f"robot{i}": robot for i, robot in enumerate(robots, 1)}
        ))
    if value("leader_mode") == "nav2" and value("start_nav2") == "true":
        nodes.append(include("leader_nav2.launch.py", robot=robots[0], use_sim_time=use_sim_time))
    if value("guards") == "true":
        nodes.extend(
            include("guard.launch.py", robot=robot, config=value("guard_config"),
                    use_sim_time=use_sim_time, require_hazards=value("require_hazards"))
            for robot in robots
        )

    nodes.append(Node(
        package="tb4_formation", executable="coordinator", output="screen",
        parameters=[
            value("config"),
            {
                "use_sim_time": use_sim_time == "true", "robots": robots,
                "leader_mode": value("leader_mode"), "require_amcl": value("require_amcl") == "true",
            },
        ],
    ))
    if value("rviz") == "true":
        nodes.append(include("rviz.launch.py", use_sim_time=use_sim_time,
                             map_topic=f"/{robots[0]}/map",
                             **{f"robot{i}": robot for i, robot in enumerate(robots, 1)}))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory("tb4_formation"))
    booleans = {
        "use_sim_time": "false", "guards": "false", "localization": "false", "rviz": "false",
        "require_amcl": "true", "require_hazards": "true", "start_nav2": "true",
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value, choices=["true", "false"])
          for name, value in booleans.items()],
        *[DeclareLaunchArgument(f"robot{i}", default_value=f"robot{i}") for i in range(1, 4)],
        DeclareLaunchArgument("leader_mode", default_value="teleop", choices=["teleop", "nav2"]),
        DeclareLaunchArgument("map", default_value=""),
        DeclareLaunchArgument("config", default_value=str(share / "config" / "formation.yaml")),
        DeclareLaunchArgument("guard_config", default_value=str(share / "config" / "guard.yaml")),
        OpaqueFunction(function=setup),
    ])
