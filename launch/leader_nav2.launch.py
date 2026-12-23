"""Start Humble Nav2 with its only motion publisher wired to formation intent."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def setup(context):
    namespace = LaunchConfiguration("robot").perform(context).strip("/")
    sim_time = LaunchConfiguration("use_sim_time")
    share = get_package_share_directory("tb4_formation")
    vendor_params = ParameterFile(
        RewrittenYaml(
            source_file=LaunchConfiguration("params"),
            root_key=namespace,
            param_rewrites={
                "use_sim_time": sim_time,
                "progress_checker.required_movement_radius": "0.08",
                "progress_checker.movement_time_allowance": "45.0",
            },
            convert_types=True,
        ),
        allow_substs=True,
    )
    tf = [("/tf", f"/{namespace}/tf"), ("/tf_static", f"/{namespace}/tf_static")]
    return [
        Node(
            package="nav2_controller", executable="controller_server", namespace=namespace,
            output="screen", parameters=[vendor_params], remappings=tf + [
                ("cmd_vel", "formation/nav2_cmd_vel"),
                (f"/{namespace}/local_costmap/scan", f"/{namespace}/scan"),
            ],
        ),
        Node(
            package="nav2_planner", executable="planner_server", namespace=namespace,
            output="screen", parameters=[vendor_params], remappings=tf + [
                (f"/{namespace}/global_costmap/scan", f"/{namespace}/scan"),
            ],
        ),
        Node(
            package="nav2_bt_navigator", executable="bt_navigator", namespace=namespace,
            output="screen", parameters=[
                vendor_params,
                {
                    "default_nav_to_pose_bt_xml": PathJoinSubstitution(
                        [share, "config", "formation_navigate.xml"]
                    ),
                    "default_nav_through_poses_bt_xml": PathJoinSubstitution(
                        [share, "config", "formation_navigate_through.xml"]
                    ),
                },
            ],
            remappings=tf,
        ),
        Node(
            package="nav2_lifecycle_manager", executable="lifecycle_manager",
            name="lifecycle_manager_navigation", namespace=namespace, output="screen",
            parameters=[{
                "use_sim_time": ParameterValue(sim_time, value_type=bool), "autostart": True,
                "node_names": ["controller_server", "planner_server", "bt_navigator"],
            }],
        ),
    ]


def generate_launch_description():
    vendor = get_package_share_directory("turtlebot4_navigation")
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="robot1"),
        DeclareLaunchArgument("use_sim_time", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("params", default_value=PathJoinSubstitution([vendor, "config", "nav2.yaml"])),
        OpaqueFunction(function=setup),
    ])
