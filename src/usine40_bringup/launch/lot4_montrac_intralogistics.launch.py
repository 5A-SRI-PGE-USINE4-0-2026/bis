"""Modular launch file for Lot 4 — Montrac Dual-Rail Sequencer & Inter-Cell Transfer Bridge."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    montrac_share = get_package_share_directory('usine40_montrac')
    default_params = os.path.join(montrac_share, 'config', 'montrac_routes.yaml')

    montrac_node = Node(
        package='usine40_montrac',
        executable='montrac_sequencer_node',
        name='montrac_sequencer_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
                'world_name': ParameterValue(
                    LaunchConfiguration('world_name'), value_type=str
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
            'world_name',
            default_value='usine40_room315',
            description='Gazebo world entity name for bridge carriage set_pose service.',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to montrac_routes.yaml.',
        ),
        DeclareLaunchArgument(
            'require_safety_authorize',
            default_value='true',
            choices=['true', 'false'],
            description='Require /usine40/safety/authorize approval before conveying parts.',
        ),
        montrac_node,
    ])
