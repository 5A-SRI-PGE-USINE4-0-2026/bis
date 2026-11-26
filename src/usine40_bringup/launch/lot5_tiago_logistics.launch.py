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
                'controller.pos_tol': 0.08,
                'controller.yaw_tol': 0.10,
                'controller.dock_pos_tol': 0.004,
                'controller.dock_yaw_tol': 0.005,
                'carry_offset': [0.580, 0.0, 0.920],
                'gripper_open_pos': 0.066,
                'gripper_close_wait_sec': 1.10,
                'gripper_open_wait_sec': 0.90,
                'joint_prismatic_tol_m': 0.005,
                'joint_revolute_tol_rad': 0.035,
                'joint_converge_timeout_sec': 12.0,
                'arm_motion_duration_sec': 1.30,
                # Center 10mm jaw pads at +10mm inside the [0..24mm] T-neck (+5mm above 96mm base
                # shoulders and -9mm below 50mm cap) on both 0.720m (Stock/Exp) and 0.6324m (Poste A/B) tables
                'postures.grasp_stock_exp': [
                    0.1500,
                    0.7696,
                    0.9281,
                    -1.3213,
                    1.7841,
                    0.9125,
                    -1.2513,
                    -0.8711,
                    0.00,
                    -0.45,
                ],
                'postures.grasp_poste_ab': [
                    0.0624,
                    0.7696,
                    0.9281,
                    -1.3213,
                    1.7841,
                    0.9125,
                    -1.2513,
                    -0.8711,
                    0.00,
                    -0.45,
                ],
                # Release 8mm cleanly above table slabs (> 5mm torso tolerance) so DART contact
                # never twists part yaw before jaws open (settles flat under -9.8 m/s^2 at ~0.0 deg)
                'postures.place_stock_exp': [
                    0.1610,
                    0.7696,
                    0.9281,
                    -1.3213,
                    1.7841,
                    0.9125,
                    -1.2513,
                    -0.8711,
                    0.00,
                    -0.45,
                ],
                'postures.place_poste_ab': [
                    0.0735,
                    0.7696,
                    0.9281,
                    -1.3213,
                    1.7841,
                    0.9125,
                    -1.2513,
                    -0.8711,
                    0.00,
                    -0.45,
                ],
                # Level (0,0,-1) top-down carry posture matching reach_high arm_1..7 angles ->
                # zero wrist tilt, zero centrifugal whip, 100% horizontal T-cap form-closure.
                'postures.carry': [
                    0.3000,
                    0.7696,
                    0.9281,
                    -1.3213,
                    1.7841,
                    0.9125,
                    -1.2513,
                    -0.8711,
                    0.00,
                    -0.30,
                ],
                # Pure sagittal-plane high stow (z_arm >= 0.85m, max_r_xy = 0.509m, >= 22.2 cm 3D
                # clearance from all carters/walls and >= 13.1 cm from all tables across 360 deg).
                'postures.stow': [
                    0.3400,
                    0.7696,
                    1.0600,
                    -1.3213,
                    2.2900,
                    0.9125,
                    -1.2513,
                    -0.8711,
                    0.00,
                    -0.25,
                ],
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
