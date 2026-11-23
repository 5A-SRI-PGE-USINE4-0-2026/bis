"""Modular launch file for Lot 2 — ZED 2 RGB-D Bridge & OpenCV Visual Quality Control."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    bringup_share = get_package_share_directory('usine40_bringup')
    perception_share = get_package_share_directory('usine40_perception')

    default_bridge_cfg = os.path.join(bringup_share, 'config', 'zed2_bridge.yaml')
    default_qc_params = os.path.join(perception_share, 'config', 'zed2_qc_params.yaml')

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    allow_synthetic = ParameterValue(
        LaunchConfiguration('allow_synthetic_fallback'), value_type=bool
    )
    bridge_config = LaunchConfiguration('bridge_config')
    params_file = LaunchConfiguration('params_file')

    zed2_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='usine40_zed2_bridge',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_gz_bridge')),
        parameters=[
            {
                'config_file': ParameterValue(bridge_config, value_type=str),
                'use_sim_time': use_sim_time,
            }
        ],
    )

    inspection_node = Node(
        package='usine40_perception',
        executable='zed2_inspection_node',
        name='zed2_inspection_node',
        output='screen',
        parameters=[
            {
                'config_file': ParameterValue(params_file, value_type=str),
                'allow_synthetic_fallback': allow_synthetic,
                'use_sim_time': use_sim_time,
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
            'enable_gz_bridge',
            default_value='true',
            choices=['true', 'false'],
            description='Bridge Gazebo Harmonic ZED 2 RGB-D topics to ROS 2.',
        ),
        DeclareLaunchArgument(
            'bridge_config',
            default_value=default_bridge_cfg,
            description='ros_gz_bridge YAML mapping ZED 2 Gazebo topics to ROS 2 topics.',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_qc_params,
            description='YAML parameter file for zed2_inspection_node.',
        ),
        DeclareLaunchArgument(
            'allow_synthetic_fallback',
            default_value='true',
            choices=['true', 'false'],
            description='Allow twin-synthetic ZED 2 rendering if no live camera frame has arrived.',
        ),
        zed2_bridge_node,
        inspection_node,
    ])
