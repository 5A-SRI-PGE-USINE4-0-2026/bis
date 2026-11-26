"""Modular launch file for Lot 3 — Yaskawa HC10DT / HC10, Staubli TX2 & ROS 1 Parity Adapter."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    manip_share = get_package_share_directory('usine40_manipulation')
    default_traj_cfg = os.path.join(manip_share, 'config', 'station_trajectories.yaml')
    default_bridge_cfg = os.path.join(manip_share, 'config', 'ros1_bridge_mapping.yaml')

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    manipulation_node = Node(
        package='usine40_manipulation',
        executable='manipulation_station_node',
        name='usine40_manipulation_station',
        output='screen',
        parameters=[
            {
                'station_id': ParameterValue(LaunchConfiguration('station_id'), value_type=str),
                'trajectories_config': ParameterValue(
                    LaunchConfiguration('trajectories_config'), value_type=str
                ),
                'use_sim_time': use_sim_time,
                'require_safety_authorization': ParameterValue(
                    LaunchConfiguration('require_safety_authorization'), value_type=bool
                ),
                'require_joint_state_feedback': ParameterValue(
                    LaunchConfiguration('require_joint_state_feedback'), value_type=bool
                ),
                'joint_settle_timeout_sec': 8.0,
                'min_gripper_wait_sec': 0.70,
                'yaskawa_backend': ParameterValue(
                    LaunchConfiguration('yaskawa_backend'), value_type=str
                ),
            }
        ],
    )

    ros1_adapter_node = Node(
        package='usine40_manipulation',
        executable='yaskawa_ros1_bridge_adapter',
        name='yaskawa_ros1_bridge_adapter',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_ros1_bridge_adapter')),
        parameters=[
            {
                'bridge_mapping_config': ParameterValue(
                    LaunchConfiguration('bridge_mapping_config'), value_type=str
                ),
                'auto_enable': ParameterValue(
                    LaunchConfiguration('auto_enable_yaskawa_adapter'), value_type=bool
                ),
                'use_sim_time': use_sim_time,
            }
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'station_id',
            default_value='all',
            choices=['all', 'poste_a', 'poste_b', 'staubli'],
            description='Station subset to serve: all, poste_a, poste_b, or staubli.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            choices=['true', 'false'],
            description='Use Gazebo /clock simulation time.',
        ),
        DeclareLaunchArgument(
            'trajectories_config',
            default_value=default_traj_cfg,
            description='Path to verified station_trajectories.yaml.',
        ),
        DeclareLaunchArgument(
            'bridge_mapping_config',
            default_value=default_bridge_cfg,
            description='Path to ros1_bridge_mapping.yaml.',
        ),
        DeclareLaunchArgument(
            'require_safety_authorization',
            default_value='true',
            choices=['true', 'false'],
            description='Enforce fail-closed /usine40/safety/authorize check before motion.',
        ),
        DeclareLaunchArgument(
            'require_joint_state_feedback',
            default_value='true',
            choices=['true', 'false'],
            description='Require live /<robot>/joint_states feedback before motion.',
        ),
        DeclareLaunchArgument(
            'enable_ros1_bridge_adapter',
            default_value='true',
            choices=['true', 'false'],
            description='Start MotoROS ROS 1 parity adapter (/yaskawa_LEFT & /yaskawa_RIGHT).',
        ),
        DeclareLaunchArgument(
            'auto_enable_yaskawa_adapter',
            default_value='false',
            choices=['true', 'false'],
            description='Auto-enable simulated MotoROS servos (false = require /robot_enable).',
        ),
        DeclareLaunchArgument(
            'yaskawa_backend',
            default_value='niel_ros2_control',
            choices=['niel_ros2_control', 'legacy_gz'],
            description='Controller backend for Yaskawa arms: niel_ros2_control or legacy_gz.',
        ),
        manipulation_node,
        ros1_adapter_node,
    ])
