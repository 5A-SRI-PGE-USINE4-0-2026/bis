"""CDC MVP Intermediate Combination Launch File — Single Station (Poste A + TIAGo + Left Montrac + ZED 2 A).

Honor CDC §2.3 & §6 incremental MVP scope:
  - Gazebo Harmonic world `usine40_room315.world`
  - Robots: TIAGo (`tiago1`) + Poste A Yaskawa HC10DT (`yaskawa_hc10dt_1`) via `robots_usine40_mvp.yaml`
  - Left Montrac kinematic shuttle (1 shuttle, start_enabled:=false)
  - ZED 2 Poste A RGB-D bridge + `zed2_inspection_node`
  - Lot 1 Supervision (`cell_safety_supervisor_node`, `workpiece_twin_manager_node`, `production_orchestrator_node`)
  - Lot 3 Manipulation (`station_id:=poste_a`)
  - Lot 4 Montrac Sequencer + Lot 5 TIAGo Logistics
  - Optional Lot 7 Web HMI Dashboard (`enable_hmi:=true`, `hmi_port:=8080`)
"""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue


def _as_bool(value: str) -> bool:
    return str(value).strip().lower() in {'1', 'true', 'yes', 'on'}


def _merge_gz_paths(env_var: str, extra_paths: list[str]) -> str:
    entries: list[str] = []
    for path in extra_paths:
        if path and path not in entries:
            entries.append(path)
    for path in os.environ.get(env_var, '').split(os.pathsep):
        if path and path not in entries:
            entries.append(path)
    return os.pathsep.join(entries)


def _setup_mvp(context, *args, **kwargs):
    del args, kwargs
    bringup_share = get_package_share_directory('usine40_bringup')
    usine40_desc_share = get_package_share_directory('usine40_description')

    world_entity_name = LaunchConfiguration('world_name').perform(context).strip()
    enable_gazebo = _as_bool(LaunchConfiguration('enable_gazebo').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time')
    gui = LaunchConfiguration('gui')
    start_paused = LaunchConfiguration('start_paused')
    gz_partition = LaunchConfiguration('gz_partition')

    mfja_desc_share = ''
    control_share = ''
    if enable_gazebo:
        mfja_desc_share = get_package_share_directory('mfja_3rd_floor_description')
        control_share = get_package_share_directory('mfja_robot_control_config')
    else:
        try:
            mfja_desc_share = get_package_share_directory('mfja_3rd_floor_description')
        except PackageNotFoundError:
            mfja_desc_share = ''

    usine40_models = os.path.join(usine40_desc_share, 'models')
    mfja_models = os.path.join(mfja_desc_share, 'models') if mfja_desc_share else ''
    merged_model_path = _merge_gz_paths('GZ_SIM_MODEL_PATH', [usine40_models, mfja_models])
    merged_resource_path = _merge_gz_paths('GZ_SIM_RESOURCE_PATH', [usine40_models, mfja_models])

    # Update process env so multi_robot_sim.launch.py's OpaqueFunction inherits usine40 models
    os.environ['GZ_SIM_MODEL_PATH'] = merged_model_path
    os.environ['GZ_SIM_RESOURCE_PATH'] = merged_resource_path

    # Resolve world path stem for multi_robot_sim.launch.py
    usine40_world_stem = os.path.join(usine40_desc_share, 'worlds', world_entity_name)
    sim_world_arg = (
        usine40_world_stem if os.path.isfile(usine40_world_stem + '.world') else world_entity_name
    )
    mvp_robot_config = os.path.join(usine40_desc_share, 'config', 'robots_usine40_mvp.yaml')
    zed2_a_bridge_cfg = os.path.join(bringup_share, 'config', 'zed2_poste_a_bridge.yaml')

    actions = [
        LogInfo(
            msg=(
                f'Launching Usine 4.0 MVP Single-Station (Poste A + TIAGo + Left Montrac + ZED 2 A) '
                f'world={world_entity_name} enable_gazebo={enable_gazebo}'
            )
        ),
        SetEnvironmentVariable('GZ_PARTITION', gz_partition),
        SetEnvironmentVariable('GZ_SIM_MODEL_PATH', merged_model_path),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', merged_resource_path),
    ]

    if enable_gazebo:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(control_share, 'launch', 'multi_robot_sim.launch.py')
                ),
                launch_arguments={
                    'world_name': sim_world_arg,
                    'robot_config': mvp_robot_config,
                    'gui_config': 'config/room315_runtime_safe.gui.config',
                    'gz_partition': gz_partition,
                    'use_sim_time': use_sim_time,
                    'gui': gui,
                    'start_paused': start_paused,
                    'enable_room315_visual_obstacles': 'false',
                }.items(),
            )
        )
        actions.append(
            TimerAction(
                period=4.5,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(
                                control_share, 'launch', 'room_315_dual_kinematic_shuttles.launch.py'
                            )
                        ),
                        launch_arguments={
                            'gazebo_world_name': world_entity_name,
                            'use_sim_time': use_sim_time,
                            'enable_left': 'true',
                            'enable_right': 'false',
                            'left_shuttle_count': '1',
                            'right_shuttle_count': '0',
                            'left_start_slot': '1',
                            'start_enabled': 'false',
                        }.items(),
                    ),
                ],
            )
        )

    base_delay = 6.0 if enable_gazebo else 0.5
    exec_delay = 7.5 if enable_gazebo else 1.5
    ui_delay = 8.5 if enable_gazebo else 2.0

    # Lot 1 Supervision & Lot 2 Perception (Poste A)
    actions.append(
        TimerAction(
            period=base_delay,
            actions=[
                GroupAction(
                    scoped=True,
                    actions=[
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(
                                os.path.join(bringup_share, 'launch', 'lot1_supervision.launch.py')
                            ),
                            launch_arguments={
                                'use_sim_time': use_sim_time,
                                'world_name': world_entity_name,
                                'enable_l8': 'false',
                            }.items(),
                        ),
                    ],
                ),
                GroupAction(
                    scoped=True,
                    actions=[
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(
                                os.path.join(bringup_share, 'launch', 'lot2_perception_zed2.launch.py')
                            ),
                            launch_arguments={
                                'use_sim_time': use_sim_time,
                                'enable_gz_bridge': 'true' if enable_gazebo else 'false',
                                'bridge_config': zed2_a_bridge_cfg,
                                'allow_synthetic_fallback': LaunchConfiguration('allow_synthetic_fallback'),
                            }.items(),
                        ),
                    ],
                ),
            ],
        )
    )

    # Lot 3 (Poste A only), Lot 4 Montrac, Lot 5 TIAGo
    actions.append(
        TimerAction(
            period=exec_delay,
            actions=[
                GroupAction(
                    scoped=True,
                    actions=[
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(
                                os.path.join(
                                    bringup_share, 'launch', 'lot3_manipulation_yaskawa.launch.py'
                                )
                            ),
                            launch_arguments={
                                'station_id': 'poste_a',
                                'use_sim_time': use_sim_time,
                                'enable_ros1_bridge_adapter': LaunchConfiguration(
                                    'enable_ros1_bridge_adapter'
                                ),
                            }.items(),
                        ),
                    ],
                ),
                GroupAction(
                    scoped=True,
                    actions=[
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(
                                os.path.join(
                                    bringup_share, 'launch', 'lot4_montrac_intralogistics.launch.py'
                                )
                            ),
                            launch_arguments={
                                'use_sim_time': use_sim_time,
                                'world_name': world_entity_name,
                            }.items(),
                        ),
                    ],
                ),
                GroupAction(
                    scoped=True,
                    actions=[
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(
                                os.path.join(bringup_share, 'launch', 'lot5_tiago_logistics.launch.py')
                            ),
                            launch_arguments={
                                'use_sim_time': use_sim_time,
                            }.items(),
                        ),
                    ],
                ),
            ],
        )
    )

    # Optional Lot 7 HMI Dashboard
    actions.append(
        TimerAction(
            period=ui_delay,
            actions=[
                GroupAction(
                    scoped=True,
                    condition=IfCondition(LaunchConfiguration('enable_hmi')),
                    actions=[
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(
                                os.path.join(bringup_share, 'launch', 'lot7_hmi_dashboard.launch.py')
                            ),
                            launch_arguments={
                                'port': LaunchConfiguration('hmi_port'),
                                'ws_port': LaunchConfiguration('ws_port'),
                                'gz_sim': 'true' if enable_gazebo else 'false',
                                'enable_mfja_orchestrator': LaunchConfiguration(
                                    'enable_mfja_orchestrator'
                                ),
                                'use_sim_time': 'false',
                            }.items(),
                        ),
                    ],
                ),
            ],
        )
    )

    return actions


def generate_launch_description() -> LaunchDescription:
    # Touch ParameterValue import for explicit ROS 2 launch compatibility
    _ = ParameterValue
    return LaunchDescription([
        DeclareLaunchArgument(
            'world_name',
            default_value='usine40_room315',
            description='Gazebo world name (resolved in usine40_description/worlds).',
        ),
        DeclareLaunchArgument(
            'gz_partition',
            default_value=f'usine40_mvp_{os.getpid()}',
            description='Gazebo transport partition isolating this launch instance.',
        ),
        DeclareLaunchArgument(
            'enable_gazebo',
            default_value='true',
            choices=['true', 'false'],
            description='Start Gazebo Harmonic server, robots, and left Montrac rail.',
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            choices=['true', 'false'],
            description='Start Gazebo GUI client.',
        ),
        DeclareLaunchArgument(
            'start_paused',
            default_value='false',
            choices=['true', 'false'],
            description='Start Gazebo paused.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            choices=['true', 'false'],
            description='Use simulation clock.',
        ),
        DeclareLaunchArgument(
            'enable_hmi',
            default_value='true',
            choices=['true', 'false'],
            description='Launch Lot 7 Web HMI dashboard.',
        ),
        DeclareLaunchArgument(
            'hmi_port',
            default_value='8080',
            description='HTTP port for Lot 7 Web HMI dashboard.',
        ),
        DeclareLaunchArgument(
            'ws_port',
            default_value='9090',
            description='WebSocket rosbridge port for merged mfja_orchestrator.',
        ),
        DeclareLaunchArgument(
            'enable_mfja_orchestrator',
            default_value='true',
            choices=['true', 'false'],
            description='Start merged mfja_orchestrator alongside Lot 7 HMI.',
        ),
        DeclareLaunchArgument(
            'enable_ros1_bridge_adapter',
            default_value='true',
            choices=['true', 'false'],
            description='Launch MotoROS ROS 1 parity adapter for Poste A.',
        ),
        DeclareLaunchArgument(
            'allow_synthetic_fallback',
            default_value='true',
            choices=['true', 'false'],
            description='Allow synthetic ZED 2 rendering fallback if live camera frames lag.',
        ),
        OpaqueFunction(function=_setup_mvp),
    ])
