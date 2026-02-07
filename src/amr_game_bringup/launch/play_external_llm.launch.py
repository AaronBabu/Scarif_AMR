"""Launch file: sim + game + external LLM policy + RViz (requires API key)."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_pkg = get_package_share_directory('amr_game_bringup')
    params_file = os.path.join(bringup_pkg, 'config', 'game_params.yaml')
    rviz_config = os.path.join(bringup_pkg, 'config', 'amr_game.rviz')

    api_key = LaunchConfiguration('openai_api_key')
    model = LaunchConfiguration('openai_model')
    viz = LaunchConfiguration('viz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'openai_api_key', default_value='',
            description='OpenAI API key (or set OPENAI_API_KEY env var)'),
        DeclareLaunchArgument(
            'openai_model', default_value='gpt-4o-mini',
            description='OpenAI model to use'),
        DeclareLaunchArgument(
            'viz', default_value='true',
            description='Launch RViz visualization'),

        # Simulation
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_pkg, 'launch', 'sim.launch.py')),
        ),
        # Game nodes
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_pkg, 'launch', 'game.launch.py')),
        ),
        # External LLM policy
        Node(
            package='amr_llm_policy',
            executable='policy_node',
            name='policy_node',
            parameters=[
                params_file,
                {
                    'policy_type': 'external_llm',
                    'openai_api_key': api_key,
                    'openai_model': model,
                },
            ],
            output='screen',
        ),
        # RViz
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            condition=IfCondition(viz),
            output='screen',
        ),
    ])
