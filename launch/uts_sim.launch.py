import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('uts_lambo_sim_v6')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    world = os.path.join(pkg, 'worlds', 'uts_arena.sdf')
    urdf = os.path.join(pkg, 'urdf', 'lambo.urdf')
    bridge_cfg = os.path.join(pkg, 'config', 'bridge.yaml')
    rviz_cfg = os.path.join(pkg, 'config', 'uts.rviz')

    with open(urdf, 'r') as f:
        robot_desc = f.read()
    with open(os.path.join(pkg, 'config', 'layout.json'), 'r') as f:
        sx, sy, syaw = json.load(f)['spawn']

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Buka RViz2'),
        DeclareLaunchArgument('navigate', default_value='true',
                              description='Robot navigasi otomatis lewat waypoint'),
        DeclareLaunchArgument('v_max', default_value='0.5', description='Kecepatan maksimum (m/s)'),
        DeclareLaunchArgument('use_loc', default_value='1.0', description='1 = koreksi posisi LiDAR, 0 = odometri saja'),
        DeclareLaunchArgument('photo_dir', default_value='~/uts_photos', description='Folder hasil foto kotak'),
        DeclareLaunchArgument('gz_args', default_value='-r',
                              description='Argumen gz sim, mis. "-r -s" untuk headless'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': [LaunchConfiguration('gz_args'), ' ', world]}.items()),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
             output='screen'),

        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'lambo', '-topic', 'robot_description',
                        '-x', str(sx), '-y', str(sy), '-z', '0.12', '-Y', str(syaw)]),

        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}]),

        # frame map = frame dunia Gazebo; odom dimulai dari pose spawn mobil
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', str(sx), '--y', str(sy), '--z', '0', '--yaw', str(syaw),
                        '--frame-id', 'map', '--child-frame-id', 'odom']),

        Node(package='uts_lambo_sim_v6', executable='arena_markers.py', output='screen'),

        Node(package='uts_lambo_sim_v6', executable='waypoint_navigator.py', output='screen',
             parameters=[{'use_sim_time': False,
                          'v_max': ParameterValue(LaunchConfiguration('v_max'), value_type=float),
                          'use_loc': ParameterValue(LaunchConfiguration('use_loc'), value_type=float),
                          'photo_dir': ParameterValue(LaunchConfiguration('photo_dir'), value_type=str)}],
             condition=IfCondition(LaunchConfiguration('navigate'))),

        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
