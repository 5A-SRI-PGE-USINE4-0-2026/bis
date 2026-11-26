"""Modular launch file for Lot 1 — Supervision, Safety, Workpiece Twin & PlanSys2 Orchestrator."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    supervision_share = get_package_share_directory('usine40_supervision')
    default_params = os.path.join(supervision_share, 'config', 'supervision_params.yaml')
    default_pddl = os.path.join(supervision_share, 'pddl', 'domain_usine40.pddl')

    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    world_name = ParameterValue(LaunchConfiguration('world_name'), value_type=str)
    params_file = LaunchConfiguration('params_file')
    pddl_domain_path = ParameterValue(LaunchConfiguration('pddl_domain_path'), value_type=str)

    safety_node = Node(
        package='usine40_supervision',
        executable='cell_safety_supervisor_node',
        name='cell_safety_supervisor_node',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time,
                'world_name': world_name,
                'poste_a_joint_states_topic': ParameterValue(
                    LaunchConfiguration('poste_a_joint_states_topic'), value_type=str
                ),
                'poste_b_joint_states_topic': ParameterValue(
                    LaunchConfiguration('poste_b_joint_states_topic'), value_type=str
                ),
            },
        ],
    )

    twin_node = Node(
        package='usine40_supervision',
        executable='workpiece_twin_manager_node',
        name='workpiece_twin_manager_node',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time,
                'world_name': world_name,
                'poste_a_joint_states_topic': ParameterValue(
                    LaunchConfiguration('poste_a_joint_states_topic'), value_type=str
                ),
                'poste_b_joint_states_topic': ParameterValue(
                    LaunchConfiguration('poste_b_joint_states_topic'), value_type=str
                ),
            },
        ],
    )

    orchestrator_node = Node(
        package='usine40_supervision',
        executable='production_orchestrator_node',
        name='production_orchestrator_node',
        output='screen',
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time,
                'world_name': world_name,
                'pddl_domain_path': pddl_domain_path,
            },
        ],
    )

    nl_gateway_node = Node(
        package='usine40_supervision',
        executable='nl_planner_gateway_node',
        name='nl_planner_gateway_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_l8')),
        parameters=[
            params_file,
            {
                'use_sim_time': use_sim_time,
                'world_name': world_name,
                'pddl_domain_path': pddl_domain_path,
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
            description='Gazebo world entity name for set_pose services.',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='YAML parameter file for usine40_supervision nodes.',
        ),
        DeclareLaunchArgument(
            'pddl_domain_path',
            default_value=default_pddl,
            description='Path to PDDL domain file for PlanSys2 / POPF planning.',
        ),
        DeclareLaunchArgument(
            'enable_l8',
            default_value='false',
            choices=['true', 'false'],
            description='Optionally start the Lot 8 nl_planner_gateway_node alongside Lot 1.',
        ),
        DeclareLaunchArgument(
            'poste_a_joint_states_topic',
            default_value='/yaskawa_LEFT/joint_state_broadcaster/joint_states',
            description='JointState topic for Poste A (Yaskawa HC10DT).',
        ),
        DeclareLaunchArgument(
            'poste_b_joint_states_topic',
            default_value='/yaskawa_RIGHT/joint_state_broadcaster/joint_states',
            description='JointState topic for Poste B (Yaskawa HC10).',
        ),
        safety_node,
        twin_node,
        orchestrator_node,
        nl_gateway_node,
    ])
