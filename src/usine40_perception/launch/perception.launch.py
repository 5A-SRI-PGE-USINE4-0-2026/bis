"""Standalone launch file for the Usine 4.0 ZED 2 visual QC inspection node."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('usine40_perception')
    default_params = PathJoinSubstitution([pkg_share, 'config', 'zed2_qc_params.yaml'])

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Path to ZED 2 QC YAML parameter file.',
    )
    allow_synthetic_arg = DeclareLaunchArgument(
        'allow_synthetic_fallback',
        default_value='true',
        description='Allow twin-synthetic ZED 2 fallback when no live Gazebo frames arrive.',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock if true.',
    )

    inspection_node = Node(
        package='usine40_perception',
        executable='zed2_inspection_node',
        name='zed2_inspection_node',
        output='screen',
        parameters=[
            {
                'config_file': ParameterValue(LaunchConfiguration('params_file'), value_type=str),
                'allow_synthetic_fallback': ParameterValue(
                    LaunchConfiguration('allow_synthetic_fallback'), value_type=bool
                ),
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
            },
        ],
    )

    return LaunchDescription([
        params_file_arg,
        allow_synthetic_arg,
        use_sim_time_arg,
        inspection_node,
    ])
