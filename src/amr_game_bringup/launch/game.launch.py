"""Launch file for game master + executor + logger nodes."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    bringup_pkg = get_package_share_directory('amr_game_bringup')
    params_file = os.path.join(bringup_pkg, 'config', 'game_params.yaml')

    return LaunchDescription([
        Node(
            package='amr_game_master',
            executable='game_master_node',
            name='game_master_node',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='amr_action_executor',
            executable='executor_node',
            name='executor_node',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='amr_game_logger',
            executable='logger_node',
            name='logger_node',
            parameters=[params_file],
            output='screen',
        ),
    ])
