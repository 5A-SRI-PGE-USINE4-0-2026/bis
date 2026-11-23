"""Modular launch file for Lot 8 — Natural Language to PlanSys2 Gateway (Fail-Closed)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    supervision_share = get_package_share_directory('usine40_supervision')
    default_params = os.path.join(supervision_share, 'config', 'supervision_params.yaml')
    default_pddl = os.path.join(supervision_share, 'pddl', 'domain_usine40.pddl')

    nl_gateway_node = Node(
        package='usine40_supervision',
        executable='nl_planner_gateway_node',
        name='nl_planner_gateway_node',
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
                'pddl_domain_path': ParameterValue(
                    LaunchConfiguration('pddl_domain_path'), value_type=str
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
            description='Gazebo world entity name.',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='YAML parameter file for nl_planner_gateway_node.',
        ),
        DeclareLaunchArgument(
            'pddl_domain_path',
            default_value=default_pddl,
            description='Path to PDDL domain file for PlanSys2 / POPF planning.',
        ),
        nl_gateway_node,
    ])
