"""Complete Usine 4.0 Collaborative Digital Twin Launch File (MFJA Room 315 — Lots L1 to L8).

Brings up the full integrated digital twin cleanly in staggered stages:
  1. Gazebo Harmonic (`usine40_description/worlds/usine40_room315.world`) with combined
     `GZ_SIM_RESOURCE_PATH` / `GZ_SIM_MODEL_PATH` covering BOTH `usine40_description/models`
     and `mfja_3rd_floor_description/models`, spawning all 5 robots via upstream
     `mfja_robot_control_config/launch/multi_robot_sim.launch.py` and
     `usine40_description/config/robots_usine40_room315.yaml`.
  2. Upstream dual-rail Montrac kinematic shuttles (`room_315_dual_kinematic_shuttles.launch.py`)
     configured for world `usine40_room315` (1 right shuttle, 1 left shuttle, start_enabled=false).
  3. Upstream Room 315 rail perception & safety supervisor (`room_315_perception_and_safety.launch.py`).
  4. Usine 4.0 software stack:
     - Lot 1 (`lot1_supervision.launch.py`): Safety Supervisor, Workpiece Twin, PlanSys2 Orchestrator
     - Lot 2 (`lot2_perception_zed2.launch.py`): ZED 2 Poste A & B RGB-D bridges + OpenCV Vision QC
     - Lot 3 (`lot3_manipulation_yaskawa.launch.py`): HC10DT, HC10, Staubli TX2 + ROS1 Parity Adapter
     - Lot 4 (`lot4_montrac_intralogistics.launch.py`): Montrac Intra-Bloc Sequencer (independent Zone A / Zone B loops; no A-B conveyor)
     - Lot 5 (`lot5_tiago_logistics.launch.py`): TIAGo Autonomous Collaborative Logistics (Stock -> Poste A, exclusive Bloc A -> Bloc B transfer, Poste B -> Expedition)
     - Lot 7 (`lot7_hmi_dashboard.launch.py`, gated by `enable_hmi`): Web HMI (:8080 + `/ihm/` React UI) & MFJA L1 Orchestrator WS Bridge (:9090)
     - Lot 8 (`lot8_nl_plansys2.launch.py`, gated by `enable_l8`)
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


def _setup_full_simulation(context, *args, **kwargs):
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

    # Set both process env and launch SetEnvironmentVariable so multi_robot_sim.launch.py's
    # _launch_setup OpaqueFunction always includes BOTH model trees in Gazebo Harmonic.
    os.environ['GZ_SIM_MODEL_PATH'] = merged_model_path
    os.environ['GZ_SIM_RESOURCE_PATH'] = merged_resource_path

    # multi_robot_sim.launch.py joins (mfja_desc/worlds, world_name + '.world').
    # Passing an absolute stem without '.world' causes os.path.join() to resolve cleanly to
    # usine40_description/worlds/usine40_room315.world while _get_world_entity_name() reads
    # <world name="usine40_room315">.
    usine40_world_stem = os.path.join(usine40_desc_share, 'worlds', world_entity_name)
    cpu_lightweight = _as_bool(LaunchConfiguration('cpu_lightweight_cameras').perform(context))
    if cpu_lightweight and os.path.isfile(usine40_world_stem + '.world'):
        import re
        import tempfile

        src_xml = open(usine40_world_stem + '.world', 'r', encoding='utf-8').read()
        # Omit unused upstream overhead rail cameras (keeps both live 640x480 ZED 2 cameras)
        src_xml = re.sub(
            r'<include>\s*<uri>model://room315_visual_observation_rig</uri>.*?</include>',
            '',
            src_xml,
            flags=re.DOTALL,
        )
        # Swap heavy trimesh floor collision for analytic plane (eliminates ODE bucket overflow)
        src_xml = src_xml.replace(
            '<uri>model://room_315</uri>',
            '<uri>model://room_315_visual_only</uri>',
        )
        # Use 100 Hz physics step and 3 Hz live 640x480 ZED 2 cameras for responsive QC on CPU-only VMs
        src_xml = src_xml.replace('<max_step_size>0.005</max_step_size>', '<max_step_size>0.010</max_step_size>')
        src_xml = src_xml.replace('<update_rate>10</update_rate>', '<update_rate>3</update_rate>')
        tmp_stem = os.path.join(tempfile.gettempdir(), f'{world_entity_name}_cpu_{os.getpid()}')
        with open(tmp_stem + '.world', 'w', encoding='utf-8') as fh:
            fh.write(src_xml)
        sim_world_arg = tmp_stem
    else:
        sim_world_arg = (
            usine40_world_stem if os.path.isfile(usine40_world_stem + '.world') else world_entity_name
        )

    robot_config_arg = LaunchConfiguration('robot_config').perform(context).strip()
    if not robot_config_arg:
        robot_config_arg = os.path.join(
            usine40_desc_share, 'config', 'robots_usine40_room315.yaml'
        )

    actions = [
        LogInfo(
            msg=(
                'Starting Usine 4.0 Collaborative Digital Twin (MFJA Room 315): '
                f'world={world_entity_name}, enable_gazebo={enable_gazebo}, '
                f'robot_config={robot_config_arg}'
            )
        ),
        SetEnvironmentVariable('GZ_PARTITION', gz_partition),
        SetEnvironmentVariable('GZ_SIM_MODEL_PATH', merged_model_path),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', merged_resource_path),
    ]

    if enable_gazebo:
        # Stage 1 (t=0s): Gazebo Harmonic + 5 Robots + /clock + /world/<name>/{set_pose,create,remove}
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(control_share, 'launch', 'multi_robot_sim.launch.py')
                ),
                launch_arguments={
                    'world_name': sim_world_arg,
                    'robot_config': robot_config_arg,
                    'gui_config': 'config/room315_runtime_safe.gui.config',
                    'gz_partition': gz_partition,
                    'use_sim_time': use_sim_time,
                    'gui': gui,
                    'start_paused': start_paused,
                    'enable_room315_visual_obstacles': 'false',
                }.items(),
            )
        )

        # Stage 2 (t=4.5s): Upstream Room 315 Dual Kinematic Montrac Shuttles
        actions.append(
            TimerAction(
                period=4.5,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(
                                control_share,
                                'launch',
                                'room_315_dual_kinematic_shuttles.launch.py',
                            )
                        ),
                        launch_arguments={
                            'gazebo_world_name': world_entity_name,
                            'use_sim_time': use_sim_time,
                            'right_shuttle_count': LaunchConfiguration(
                                'room315_right_shuttle_count'
                            ),
                            'left_shuttle_count': LaunchConfiguration('room315_left_shuttle_count'),
                            'right_start_slot': LaunchConfiguration('room315_right_start_slot'),
                            'left_start_slot': LaunchConfiguration('room315_left_start_slot'),
                            'start_enabled': LaunchConfiguration('room315_shuttles_start_enabled'),
                            'enable_right': 'true',
                            'enable_left': 'true',
                        }.items(),
                    ),
                ],
            )
        )

        # Stage 3 (t=5.5s): Upstream Room 315 Rail Perception & Safety Supervisor
        actions.append(
            TimerAction(
                period=5.5,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(
                                control_share,
                                'launch',
                                'room_315_perception_and_safety.launch.py',
                            )
                        ),
                        launch_arguments={
                            'use_sim_time': use_sim_time,
                            'enable_camera_bridge': LaunchConfiguration(
                                'enable_rail_camera_bridge'
                            ),
                            'enable_supervisor': 'true',
                            'enable_dataset_recorder': 'false',
                        }.items(),
                    ),
                ],
            )
        )

    l1_l2_delay = 6.0 if enable_gazebo else 0.5
    l3_l4_l5_delay = 7.5 if enable_gazebo else 1.5
    l7_l8_delay = 8.5 if enable_gazebo else 2.0

    # Stage 4: Lot 1 Supervision (Safety, Twin, PlanSys2 Orchestrator) + Lot 2 ZED 2 Perception
    actions.append(
        TimerAction(
            period=l1_l2_delay,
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
                                'allow_synthetic_fallback': LaunchConfiguration('allow_synthetic_fallback'),
                            }.items(),
                        ),
                    ],
                ),
            ],
        )
    )

    # Stage 5: Lot 3 Manipulation + Lot 4 Montrac Sequencer + Lot 5 TIAGo Logistics
    actions.append(
        TimerAction(
            period=l3_l4_l5_delay,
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
                                'station_id': 'all',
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

    # Stage 6: Lot 7 Industry 4.0 Web HMI Dashboard + Lot 8 Natural Language Gateway
    actions.append(
        TimerAction(
            period=l7_l8_delay,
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
                GroupAction(
                    scoped=True,
                    condition=IfCondition(LaunchConfiguration('enable_l8')),
                    actions=[
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(
                                os.path.join(bringup_share, 'launch', 'lot8_nl_plansys2.launch.py')
                            ),
                            launch_arguments={
                                'use_sim_time': use_sim_time,
                                'world_name': world_entity_name,
                            }.items(),
                        ),
                    ],
                ),
            ],
        )
    )

    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            'world_name',
            default_value='usine40_room315',
            description='Gazebo world name (resolved in usine40_description/worlds).',
        ),
        DeclareLaunchArgument(
            'robot_config',
            default_value='',
            description='Optional override YAML path for robot spawning (defaults to robots_usine40_room315.yaml).',
        ),
        DeclareLaunchArgument(
            'gz_partition',
            default_value=f'usine40_room315_{os.getpid()}',
            description='Gazebo transport partition isolating this launch instance.',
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
            description='Use simulation /clock across ROS 2 nodes.',
        ),
        DeclareLaunchArgument(
            'enable_gazebo',
            default_value='true',
            choices=['true', 'false'],
            description='Start Gazebo Harmonic, robots, Montrac shuttles, and rail safety supervisor.',
        ),
        DeclareLaunchArgument(
            'enable_hmi',
            default_value='true',
            choices=['true', 'false'],
            description='Start Lot 7 Industry 4.0 Web HMI dashboard.',
        ),
        DeclareLaunchArgument(
            'hmi_port',
            default_value='8080',
            description='HTTP port for Lot 7 Web HMI dashboard (:8080 API, MJPEG, and /ihm/).',
        ),
        DeclareLaunchArgument(
            'ws_port',
            default_value='9090',
            description='WebSocket rosbridge v2 port for the merged MFJA React IHM / orchestrator.',
        ),
        DeclareLaunchArgument(
            'enable_mfja_orchestrator',
            default_value='true',
            choices=['true', 'false'],
            description='Launch merged mfja_orchestrator live ROS 2 <-> WS bridge alongside Lot 7 HMI.',
        ),
        DeclareLaunchArgument(
            'enable_l8',
            default_value='true',
            choices=['true', 'false'],
            description='Start Lot 8 Natural Language to PlanSys2 gateway.',
        ),
        DeclareLaunchArgument(
            'enable_ros1_bridge_adapter',
            default_value='true',
            choices=['true', 'false'],
            description='Start MotoROS ROS 1 parity adapter (/yaskawa_LEFT & /yaskawa_RIGHT).',
        ),
        DeclareLaunchArgument(
            'enable_rail_camera_bridge',
            default_value='true',
            choices=['true', 'false'],
            description='Bridge upstream Room 315 overhead rail RGB-D cameras.',
        ),
        DeclareLaunchArgument(
            'allow_synthetic_fallback',
            default_value='true',
            choices=['true', 'false'],
            description='Allow twin-synthetic ZED 2 fallback when live Gazebo frames are delayed.',
        ),
        DeclareLaunchArgument(
            'room315_right_shuttle_count',
            default_value='1',
            description='Initial shuttle count on the Room 315 right Montrac rail.',
        ),
        DeclareLaunchArgument(
            'room315_left_shuttle_count',
            default_value='1',
            description='Initial shuttle count on the Room 315 left Montrac rail.',
        ),
        DeclareLaunchArgument(
            'room315_right_start_slot',
            default_value='1',
            description='Startup slot for the Room 315 right rail shuttle.',
        ),
        DeclareLaunchArgument(
            'room315_left_start_slot',
            default_value='1',
            description='Startup slot for the Room 315 left rail shuttle.',
        ),
        DeclareLaunchArgument(
            'room315_shuttles_start_enabled',
            default_value='false',
            choices=['true', 'false'],
            description='Start Montrac shuttles immediately without waiting for sequencer ON command.',
        ),
        DeclareLaunchArgument(
            'cpu_lightweight_cameras',
            default_value='false',
            choices=['true', 'false'],
            description='Optimize Gazebo camera rate (2 Hz ZED 2, omit unused overhead rig) for CPU-only VMs.',
        ),
        OpaqueFunction(function=_setup_full_simulation),
    ])
