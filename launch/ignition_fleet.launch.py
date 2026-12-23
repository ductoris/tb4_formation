"""Run three TurtleBot 4 Lite models with LiDAR and wheel odometry in Fortress."""

import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from xml.etree import ElementTree

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
    OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from xacro import process_file


def lite_description(xacro_path, namespace):
    urdf = ElementTree.fromstring(process_file(
        str(xacro_path), mappings={'gazebo': 'ignition', 'namespace': namespace},
    ).toxml())
    # Keep planar LiDAR and the vendor wheel dynamics. Suppress unused sensors so
    # the headless formation exercise can run three models on one laptop.
    for gazebo in urdf.findall('gazebo'):
        for sensor in gazebo.findall('sensor'):
            if sensor.get('name') != 'rplidar':
                gazebo.remove(sensor)
        for plugin in gazebo.findall('plugin'):
            ros = plugin.find('ros')
            if ros is not None:
                ElementTree.SubElement(ros, 'remapping').text = '~/cmd_vel_unstamped:=cmd_vel'
            elif plugin.get('name', '').split('::')[-1] in {'Contact', 'Sensors'}:
                gazebo.remove(plugin)
    return ElementTree.tostring(urdf, encoding='unicode')


def arena_model(description, index):
    with TemporaryDirectory(prefix='tb4-arena-') as directory:
        source = Path(directory) / 'robot.urdf'
        source.write_text(description, encoding='utf-8')
        sdf_xml = subprocess.run(['ign', 'sdf', '-p', str(source)], check=True,
                                 stdout=subprocess.PIPE, stderr=subprocess.PIPE).stdout
    sdf = ElementTree.fromstring(sdf_xml)
    # Each ray sensor sees the arena and other robot models. A separate bit for
    # each robot prevents its own rendering meshes contaminating its ranges.
    bit = 1 << (index - 1)
    for visual in sdf.findall('.//link/visual'):
        ElementTree.SubElement(visual, 'visibility_flags').text = str(bit)
    sensor = sdf.find(".//sensor[@name='rplidar']")
    ElementTree.SubElement(sensor.find('lidar'), 'visibility_mask').text = str(0x0fffffff ^ bit)
    sensor.find('update_rate').text = '15'
    publisher = sdf.find(".//plugin[@name='ignition::gazebo::systems::PosePublisher']")
    publisher.find('publish_link_pose').text = 'false'
    publisher.find('update_frequency').text = '20'
    ElementTree.SubElement(publisher, 'publish_model_pose').text = 'true'
    return ElementTree.tostring(sdf, encoding='unicode')



def generate_launch_description():
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '74':
        raise RuntimeError('Ignition requires ROS_LOCALHOST_ONLY=1 and ROS_DOMAIN_ID=74')
    share = Path(get_package_share_directory('tb4_formation'))
    description_share = Path(get_package_share_directory('turtlebot4_description'))
    create_root = Path(get_package_share_directory('irobot_create_description')).parent
    bridge_world = '/world/formation_arena'
    control_lib = str(Path(get_package_prefix('ign_ros2_control')) / 'lib')
    models = TemporaryDirectory(prefix='tb4-formation-models-')
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(
            function=lambda _context: models.cleanup(),
        )])),
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('obstacle', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('formation', default_value='true', choices=['true', 'false']),
        SetEnvironmentVariable('IGN_PARTITION', 'tb4_formation_fortress'),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', f'{description_share.parent}:{create_root}'),
        SetEnvironmentVariable('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', control_lib),
        ExecuteProcess(
            cmd=['ign', 'gazebo', '-s', '-r', '--headless-rendering',
                 str(share / 'worlds' / 'formation_arena.sdf')],
            output='screen',
        ),
        ExecuteProcess(cmd=['ign', 'gazebo', '-g'], output='screen',
                       condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='arena_clock',
             arguments=[f'{bridge_world}/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
             remappings=[(f'{bridge_world}/clock', '/clock')]),
        Node(package='ros_ign_gazebo', executable='create', name='arena_obstacle',
             arguments=['-world', 'formation_arena', '-x', '1.8', '-z', '0.35', '-file',
                        str(share / 'worlds' / 'formation_obstacle.sdf')],
             condition=IfCondition(LaunchConfiguration('obstacle'))),
    ]
    spawners = []
    for index, x in enumerate((0.0, -0.8, -1.6), start=1):
        robot = f'robot{index}'
        model = f'{robot}_turtlebot4'
        description = lite_description(description_share / 'urdf/lite/turtlebot4.urdf.xacro', robot)
        sdf = Path(models.name) / f'{model}.sdf'
        sdf.write_text(arena_model(description, index), encoding='utf-8')
        sim_tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
        lidar_frame = f'{model}/rplidar_link/rplidar'
        lidar = f'{bridge_world}/model/{model}/link/rplidar_link/sensor/rplidar/scan'
        pose = f'/model/{model}/pose'
        spawners.append(Node(
            package='controller_manager', executable='spawner', namespace=robot,
            arguments=['joint_state_broadcaster', 'diffdrive_controller', '-c',
                       f'/{robot}/controller_manager', '--controller-manager-timeout', '90'],
        ))
        actions.extend([
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 namespace=robot, remappings=sim_tf, parameters=[{
                     'use_sim_time': True,
                     'robot_description': ParameterValue(description, value_type=str),
                 }]),
            Node(package='ros_ign_gazebo', executable='create', namespace=robot,
                 arguments=['-world', 'formation_arena', '-name', model, '-x', str(x), '-z', '0.01',
                            '-file', str(sdf)]),
            Node(package='ros_gz_bridge', executable='parameter_bridge', namespace=robot,
                 name='arena_bridge', arguments=[
                     f'{lidar}@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
                     f'{pose}@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
                 ], remappings=[(lidar, 'scan'), (pose, 'sim_poses')]),
            Node(package='tf2_ros', executable='static_transform_publisher',
                 namespace=robot, name='arena_origin',
                 arguments=['--x', str(x), '--frame-id', 'map', '--child-frame-id', 'odom'],
                 remappings=sim_tf),
            Node(package='tf2_ros', executable='static_transform_publisher',
                 namespace=robot, name='arena_namespaced_frames', remappings=sim_tf,
                 arguments=['--frame-id', 'odom', '--child-frame-id', f'{robot}/odom']),
            Node(package='tf2_ros', executable='static_transform_publisher',
                 namespace=robot, name='arena_namespaced_base', remappings=sim_tf,
                 arguments=['--frame-id', f'{robot}/base_link', '--child-frame-id', 'base_link']),
            Node(package='tf2_ros', executable='static_transform_publisher',
                 namespace=robot, name='arena_lidar', remappings=sim_tf,
                 arguments=['--frame-id', 'rplidar_link', '--child-frame-id', lidar_frame]),
        ])
    # All controllers load into one Gazebo process. Serialize class-loader access.
    for previous, following in zip(spawners, spawners[1:]):
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=previous, on_exit=[following],
        )))
    actions.append(spawners[0])
    actions.append(GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch' / 'formation.launch.py')),
        launch_arguments={
            'guards': 'true', 'require_amcl': 'false', 'require_hazards': 'false',
            'use_sim_time': 'true', 'rviz': LaunchConfiguration('rviz'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('formation')),
    )]))
    return LaunchDescription(actions)
