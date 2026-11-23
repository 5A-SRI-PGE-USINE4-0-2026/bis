"""Standalone ROS 2 Jazzy launch file for Lot 3 (`usine40_manipulation`)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    station_id = LaunchConfiguration('station_id')
    use_sim_time = LaunchConfiguration('use_sim_time')
    require_safety_auth = LaunchConfiguration('require_safety_authorization')
    require_joint_feedback = LaunchConfiguration('require_joint_state_feedback')
    enable_bridge_adapter = LaunchConfiguration('enable_ros1_bridge_adapter')
    auto_enable_adapter = LaunchConfiguration('auto_enable_yaskawa_adapter')

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'station_id',
                default_value='all',
                description='Station to launch: poste_a, poste_b, staubli, or all',
            ),
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='true',
                description='Use Gazebo /clock simulation time',
            ),
            DeclareLaunchArgument(
                'require_safety_authorization',
                default_value='true',
                description='Enforce fail-closed /usine40/safety/authorize check',
            ),
            DeclareLaunchArgument(
                'require_joint_state_feedback',
                default_value='true',
                description='Require live /<robot>/joint_states before generating trajectories',
            ),
            DeclareLaunchArgument(
                'enable_ros1_bridge_adapter',
                default_value='true',
                description='Launch yaskawa_ros1_bridge_adapter (/yaskawa_LEFT & /yaskawa_RIGHT)',
            ),
            DeclareLaunchArgument(
                'auto_enable_yaskawa_adapter',
                default_value='false',
                description='Start MotoROS adapter pre-enabled (false = authentic robot_enable)',
            ),
            Node(
                package='usine40_manipulation',
                executable='manipulation_station_node',
                name='usine40_manipulation_station',
                output='screen',
                parameters=[
                    {
                        'station_id': station_id,
                        'use_sim_time': use_sim_time,
                        'require_safety_authorization': require_safety_auth,
                        'require_joint_state_feedback': require_joint_feedback,
                    }
                ],
            ),
            Node(
                package='usine40_manipulation',
                executable='yaskawa_ros1_bridge_adapter',
                name='yaskawa_ros1_bridge_adapter',
                output='screen',
                condition=IfCondition(enable_bridge_adapter),
                parameters=[
                    {
                        'use_sim_time': use_sim_time,
                        'auto_enable': auto_enable_adapter,
                    }
                ],
            ),
        ]
    )
