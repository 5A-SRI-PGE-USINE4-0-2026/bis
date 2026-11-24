"""Modular launch file for Lot 7 — Industry 4.0 Web HMI (:8080) & MFJA L1 Orchestrator WS Bridge (:9090)."""

import os
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _as_bool(value: str) -> bool:
    return str(value).strip().lower() in {'1', 'true', 'yes', 'on'}


def _resolve_repo_orchestrator_script(hmi_share: str) -> str:
    """Locate scripts/run_orchestrator.py when running from workspace without mfja_orchestrator installed."""
    cur = Path(hmi_share).resolve()
    for parent in [cur, *cur.parents]:
        candidate = parent / 'scripts' / 'run_orchestrator.py'
        if candidate.is_file():
            return str(candidate)
    # Fallback relative to source tree launch file
    src_candidate = Path(__file__).resolve().parents[3] / 'scripts' / 'run_orchestrator.py'
    return str(src_candidate)


def _setup_lot7(context, *args, **kwargs):
    del args, kwargs
    hmi_share = get_package_share_directory('usine40_hmi')
    host = LaunchConfiguration('host').perform(context).strip() or '0.0.0.0'
    port = LaunchConfiguration('port').perform(context).strip() or '8080'
    ws_port = LaunchConfiguration('ws_port').perform(context).strip() or '9090'
    gz_sim = 'true' if _as_bool(LaunchConfiguration('gz_sim').perform(context)) else 'false'
    enable_mfja = _as_bool(LaunchConfiguration('enable_mfja_orchestrator').perform(context))
    hmi_url = f'http://127.0.0.1:{port}'

    actions = [
        Node(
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
    ]

    if enable_mfja:
        orch_cli_args = [
            '--gz-sim',
            gz_sim,
            '--no-cli',
            '--ws-host',
            host,
            '--ws-port',
            ws_port,
            '--hmi-url',
            hmi_url,
        ]
        try:
            get_package_share_directory('mfja_orchestrator')
            actions.append(
                Node(
                    package='mfja_orchestrator',
                    executable='orchestrator_node',
                    name='mfja_orchestrator',
                    output='screen',
                    arguments=orch_cli_args,
                    parameters=[
                        {
                            'gz_sim': gz_sim == 'true',
                            'ws_host': host,
                            'ws_port': int(ws_port),
                            'hmi_url': hmi_url,
                            'use_sim_time': ParameterValue(
                                LaunchConfiguration('use_sim_time'), value_type=bool
                            ),
                        }
                    ],
                )
            )
        except PackageNotFoundError:
            script_path = _resolve_repo_orchestrator_script(hmi_share)
            if os.path.isfile(script_path):
                actions.append(
                    ExecuteProcess(
                        cmd=['python3', script_path, *orch_cli_args],
                        output='screen',
                    )
                )

    return actions


def generate_launch_description() -> LaunchDescription:
    hmi_share = get_package_share_directory('usine40_hmi')
    default_params = os.path.join(hmi_share, 'config', 'hmi_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'host',
            default_value='0.0.0.0',
            description='Bind host interface for the Web HMI HTTP server and WS rosbridge.',
        ),
        DeclareLaunchArgument(
            'port',
            default_value='8080',
            description='HTTP port for usine40_hmi (:8080 API, MJPEG streams, and /ihm/ React bundle).',
        ),
        DeclareLaunchArgument(
            'ws_port',
            default_value='9090',
            description='WebSocket rosbridge v2 port for the merged MFJA React IHM / orchestrator.',
        ),
        DeclareLaunchArgument(
            'gz_sim',
            default_value='true',
            choices=['true', 'false'],
            description='Flag indicating Gazebo Harmonic digital twin mode for mfja_orchestrator.',
        ),
        DeclareLaunchArgument(
            'enable_mfja_orchestrator',
            default_value='true',
            choices=['true', 'false'],
            description='Start merged mfja_orchestrator node + bidirectional WS bridge on ws_port.',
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
        OpaqueFunction(function=_setup_lot7),
    ])
