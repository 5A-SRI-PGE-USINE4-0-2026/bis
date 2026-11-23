"""Modular launch file for Lot 7 — Industry 4.0 Web HMI Dashboard."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    hmi_share = get_package_share_directory('usine40_hmi')
    default_params = os.path.join(hmi_share, 'config', 'hmi_params.yaml')

    hmi_node = Node(
        package='usine40_hmi',
        executable='hmi_server_node',
        name='usine40_hmi_server',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'host': ParameterValue(LaunchConfiguration('host'), value_type=str),
                'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
            },
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'host',
            default_value='0.0.0.0',
            description='Bind host interface for the Web HMI HTTP server.',
        ),
        DeclareLaunchArgument(
            'port',
            default_value='8080',
            description='HTTP port for the Web HMI dashboard.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            choices=['true', 'false'],
            description='Use simulation clock (false recommended for responsive web UI).',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='YAML parameter file for usine40_hmi_server.',
        ),
        hmi_node,
    ])
