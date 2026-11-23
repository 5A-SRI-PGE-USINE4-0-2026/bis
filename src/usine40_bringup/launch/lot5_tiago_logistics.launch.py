"""Modular launch file for Lot 5 — TIAGo Autonomous Collaborative Logistics."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    tiago_share = get_package_share_directory('usine40_tiago')
    default_params = os.path.join(tiago_share, 'config', 'tiago_waypoints.yaml')

    tiago_node = Node(
        package='usine40_tiago',
        executable='tiago_logistics_node',
        name='tiago_logistics_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
                'require_safety_authorize': ParameterValue(
                    LaunchConfiguration('require_safety_authorize'), value_type=bool
                ),
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            choices=['true', 'false'],
            description='Use Gazebo /clock simulation time.',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to tiago_waypoints.yaml.',
        ),
        DeclareLaunchArgument(
            'require_safety_authorize',
            default_value='true',
            choices=['true', 'false'],
            description='Require /usine40/safety/authorize approval before TIAGo missions.',
        ),
        tiago_node,
    ])
