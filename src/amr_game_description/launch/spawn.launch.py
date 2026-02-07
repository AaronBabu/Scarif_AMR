import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('amr_game_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    world_file = os.path.join(pkg_dir, 'worlds', 'warehouse.sdf')
    robot_sdf = os.path.join(pkg_dir, 'models', 'amr_robot', 'model.sdf')
    bridge_config = os.path.join(pkg_dir, 'config', 'bridge.yaml')

    headless = LaunchConfiguration('headless')

    return LaunchDescription([
        DeclareLaunchArgument(
            'headless', default_value='true',
            description='Run Gazebo headless (no GUI)'),

        # Software rendering for WSL2 / headless environments
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
        SetEnvironmentVariable('MESA_GL_VERSION_OVERRIDE', '3.3'),

        # Start Gazebo (headless / server-only mode)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': ['-r -s ', world_file],
                'on_exit_shutdown': 'true',
            }.items(),
            condition=IfCondition(headless),
        ),

        # Start Gazebo (with GUI)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': ['-r ', world_file],
                'on_exit_shutdown': 'true',
            }.items(),
            condition=UnlessCondition(headless),
        ),

        # Spawn robot
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-file', robot_sdf,
                '-name', 'amr_robot',
                '-x', '0', '-y', '0', '-z', '0.05',
            ],
            output='screen',
        ),

        # ROS-Gazebo bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '--ros-args', '-p',
                'config_file:=' + bridge_config,
            ],
            output='screen',
        ),
    ])
