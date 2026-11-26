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
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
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

    yaskawa_backend = LaunchConfiguration('yaskawa_backend').perform(context).strip().lower()
    if yaskawa_backend not in {'niel_ros2_control', 'legacy_gz'}:
        raise ValueError(
            f'Unknown yaskawa_backend "{yaskawa_backend}". '
            'Valid values: niel_ros2_control, legacy_gz'
        )
    use_niel_yaskawa = yaskawa_backend == 'niel_ros2_control'

    mfja_desc_share = ''
    control_share = ''
    mfja_yaskawa_desc_parent = ''
    mfja_yaskawa_gz_share = ''
    if enable_gazebo:
        mfja_desc_share = get_package_share_directory('mfja_3rd_floor_description')
        control_share = get_package_share_directory('mfja_robot_control_config')
        if use_niel_yaskawa:
            mfja_yaskawa_desc_parent = os.path.dirname(
                get_package_share_directory('mfja_yaskawa_description')
            )
            mfja_yaskawa_gz_share = get_package_share_directory('mfja_yaskawa_gazebo')
    else:
        try:
            mfja_desc_share = get_package_share_directory('mfja_3rd_floor_description')
        except PackageNotFoundError:
            mfja_desc_share = ''
        if use_niel_yaskawa:
            try:
                mfja_yaskawa_desc_parent = os.path.dirname(
                    get_package_share_directory('mfja_yaskawa_description')
                )
            except PackageNotFoundError:
                mfja_yaskawa_desc_parent = ''

    usine40_models = os.path.join(usine40_desc_share, 'models')
    mfja_models = os.path.join(mfja_desc_share, 'models') if mfja_desc_share else ''
    merged_model_path = _merge_gz_paths(
        'GZ_SIM_MODEL_PATH', [usine40_models, mfja_models, mfja_yaskawa_desc_parent]
    )
    merged_resource_path = _merge_gz_paths(
        'GZ_SIM_RESOURCE_PATH', [usine40_models, mfja_models, mfja_yaskawa_desc_parent]
    )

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
    relay_script_path = ''
    if os.path.isfile(usine40_world_stem + '.world'):
        import re
        import tempfile

        src_xml = open(usine40_world_stem + '.world', 'r', encoding='utf-8').read()
        # Materialize true 3-DOF (jx, jy, jyaw) DART joint-driven Montrac shuttles (R1 & L1) in /tmp
        # so the 4-wall porte-piece pocket moves with real DART generalized joint velocity (dq/dt != 0),
        # carrying dynamic workpieces around rails & curves purely via velocity-level LCP contact forces
        # (and eliminating SetEntityPose even on the shuttles themselves).
        shuttle_tmp_root = os.path.join(
            tempfile.gettempdir(), f'usine40_shuttles_{os.getpid()}'
        )
        os.makedirs(shuttle_tmp_root, exist_ok=True)
        shuttle_specs = (
            ('room315_shuttle_R1', 'room315_right_shuttle_1', 'right', -14.949993, -3.856050, 0.839346, 3.139887),
            ('room315_shuttle_L1', 'room315_left_shuttle_1', 'left', -10.320006, -3.864827, 0.839346, 3.140349),
        )
        for s_dir, s_entity, s_side, sx0, sy0, sz0, syaw0 in shuttle_specs:
            src_sdir = os.path.join(usine40_models, s_dir)
            dst_sdir = os.path.join(shuttle_tmp_root, s_dir)
            os.makedirs(dst_sdir, exist_ok=True)
            cfg_src = os.path.join(src_sdir, 'model.config')
            if os.path.isfile(cfg_src):
                with open(os.path.join(dst_sdir, 'model.config'), 'w', encoding='utf-8') as cf:
                    cf.write(open(cfg_src, 'r', encoding='utf-8').read())
            raw_sdf = open(os.path.join(src_sdir, 'model.sdf'), 'r', encoding='utf-8').read()
            if mfja_models and os.path.isdir(os.path.join(mfja_models, 'room315_shuttle')):
                raw_sdf = raw_sdf.replace(
                    'model://room315_shuttle/',
                    f"file://{os.path.join(mfja_models, 'room315_shuttle')}/",
                )
            visual_blocks = '\n      '.join(
                re.findall(r'<visual\b[^>]*>.*?</visual>', raw_sdf, flags=re.DOTALL)
            )
            joint_sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{s_dir}">
    <static>false</static>
    <self_collide>false</self_collide>
    <link name="shuttle_anchor">
      <gravity>false</gravity>
      <inertial><mass>1.0</mass><inertia><ixx>1</ixx><ixy>0</ixy><ixz>0</ixz><iyy>1</iyy><iyz>0</iyz><izz>1</izz></inertia></inertial>
    </link>
    <joint name="world_fix" type="fixed">
      <parent>world</parent>
      <child>shuttle_anchor</child>
    </joint>
    <link name="shuttle_stage_x">
      <gravity>false</gravity>
      <inertial><mass>50.0</mass><inertia><ixx>5</ixx><ixy>0</ixy><ixz>0</ixz><iyy>5</iyy><iyz>0</iyz><izz>5</izz></inertia></inertial>
    </link>
    <joint name="jx" type="prismatic">
      <parent>shuttle_anchor</parent>
      <child>shuttle_stage_x</child>
      <axis>
        <xyz>1 0 0</xyz>
        <limit><lower>-6.0</lower><upper>6.0</upper><effort>50000</effort><velocity>2.5</velocity></limit>
        <dynamics><damping>400.0</damping></dynamics>
      </axis>
    </joint>
    <link name="shuttle_stage_y">
      <gravity>false</gravity>
      <inertial><mass>50.0</mass><inertia><ixx>5</ixx><ixy>0</ixy><ixz>0</ixz><iyy>5</iyy><iyz>0</iyz><izz>5</izz></inertia></inertial>
    </link>
    <joint name="jy" type="prismatic">
      <parent>shuttle_stage_x</parent>
      <child>shuttle_stage_y</child>
      <axis>
        <xyz>0 1 0</xyz>
        <limit><lower>-6.0</lower><upper>6.0</upper><effort>50000</effort><velocity>2.5</velocity></limit>
        <dynamics><damping>400.0</damping></dynamics>
      </axis>
    </joint>
    <link name="room315_shuttle_link">
      <gravity>false</gravity>
      <pose>0 0 0 0 0 0</pose>
      <inertial><mass>50.0</mass><inertia><ixx>5</ixx><ixy>0</ixy><ixz>0</ixz><iyy>5</iyy><iyz>0</iyz><izz>5</izz></inertia></inertial>
      {visual_blocks}
      <collision name="pocket_floor_collision">
        <pose>0 0 0.074 0 0 0</pose>
        <geometry><box><size>0.200 0.180 0.012</size></box></geometry>
        <surface><friction><ode><mu>2.0</mu><mu2>2.0</mu2></ode></friction></surface>
      </collision>
      <collision name="pocket_wall_px_collision">
        <pose>0.082 0 0.093 0 0 0</pose>
        <geometry><box><size>0.030 0.180 0.026</size></box></geometry>
        <surface><friction><ode><mu>1.5</mu><mu2>1.5</mu2></ode></friction></surface>
      </collision>
      <collision name="pocket_wall_nx_collision">
        <pose>-0.082 0 0.093 0 0 0</pose>
        <geometry><box><size>0.030 0.180 0.026</size></box></geometry>
        <surface><friction><ode><mu>1.5</mu><mu2>1.5</mu2></ode></friction></surface>
      </collision>
      <collision name="pocket_wall_py_collision">
        <pose>0 0.074 0.093 0 0 0</pose>
        <geometry><box><size>0.200 0.030 0.026</size></box></geometry>
        <surface><friction><ode><mu>1.5</mu><mu2>1.5</mu2></ode></friction></surface>
      </collision>
      <collision name="pocket_wall_ny_collision">
        <pose>0 -0.074 0.093 0 0 0</pose>
        <geometry><box><size>0.200 0.030 0.026</size></box></geometry>
        <surface><friction><ode><mu>1.5</mu><mu2>1.5</mu2></ode></friction></surface>
      </collision>
    </link>
    <joint name="jyaw" type="revolute">
      <parent>shuttle_stage_y</parent>
      <child>room315_shuttle_link</child>
      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>-1000.0</lower><upper>1000.0</upper><effort>5000</effort><velocity>8.0</velocity></limit>
        <dynamics><damping>80.0</damping></dynamics>
      </axis>
    </joint>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>jx</joint_name>
      <topic>/usine40/shuttle_joints/{s_side}/jx</topic>
      <p_gain>20000</p_gain><i_gain>0</i_gain><d_gain>200</d_gain>
      <cmd_max>40000</cmd_max><cmd_min>-40000</cmd_min>
      <initial_position>0.0</initial_position>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>jy</joint_name>
      <topic>/usine40/shuttle_joints/{s_side}/jy</topic>
      <p_gain>20000</p_gain><i_gain>0</i_gain><d_gain>200</d_gain>
      <cmd_max>40000</cmd_max><cmd_min>-40000</cmd_min>
      <initial_position>0.0</initial_position>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>jyaw</joint_name>
      <topic>/usine40/shuttle_joints/{s_side}/jyaw</topic>
      <p_gain>2500</p_gain><i_gain>0</i_gain><d_gain>40</d_gain>
      <cmd_max>4000</cmd_max><cmd_min>-4000</cmd_min>
      <initial_position>{syaw0:.6f}</initial_position>
    </plugin>
  </model>
</sdf>
"""
            with open(os.path.join(dst_sdir, 'model.sdf'), 'w', encoding='utf-8') as sf:
                sf.write(joint_sdf)
            src_xml = re.sub(
                rf'<include>\s*<uri>model://{s_dir}</uri>\s*<name>{s_entity}</name>\s*<pose>[^<]+</pose>\s*</include>',
                (
                    f'<include>\n'
                    f'      <uri>file://{dst_sdir}</uri>\n'
                    f'      <name>{s_entity}</name>\n'
                    f'      <pose>{sx0:.6f} {sy0:.6f} {sz0:.6f} 0 0 0</pose>\n'
                    f'    </include>'
                ),
                src_xml,
                count=1,
            )

        relay_script_path = os.path.join(shuttle_tmp_root, 'shuttle_joint_relay.py')
        with open(relay_script_path, 'w', encoding='utf-8') as rf:
            rf.write(
                """#!/usr/bin/env python3
import math
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Float64

SPECS = {
    'right': (-14.949993, -3.856050, 3.139887),
    'left': (-10.320006, -3.864827, 3.140349),
}


class ShuttleJointRelay(Node):
    def __init__(self) -> None:
        super().__init__('usine40_shuttle_joint_relay')
        self._unwrapped_yaw = {side: vals[2] for side, vals in SPECS.items()}
        self._pubs = {}
        for side, (x0, y0, _) in SPECS.items():
            self._pubs[side] = (
                self.create_publisher(Float64, f'/usine40/shuttle_joints/{side}/jx', 10),
                self.create_publisher(Float64, f'/usine40/shuttle_joints/{side}/jy', 10),
                self.create_publisher(Float64, f'/usine40/shuttle_joints/{side}/jyaw', 10),
            )
            self.create_subscription(
                PoseStamped,
                f'/room_315/rails/{side}/shuttles/pose_cmd',
                lambda msg, s=side, ax=x0, ay=y0: self._on_cmd(msg, s, ax, ay),
                20,
            )

    def _on_cmd(self, msg: PoseStamped, side: str, x0: float, y0: float) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        prev = self._unwrapped_yaw[side]
        unwrapped = prev + math.atan2(math.sin(yaw - prev), math.cos(yaw - prev))
        self._unwrapped_yaw[side] = unwrapped
        px, py, pw = self._pubs[side]
        px.publish(Float64(data=float(p.x - x0)))
        py.publish(Float64(data=float(p.y - y0)))
        pw.publish(Float64(data=float(unwrapped)))


def main() -> None:
    rclpy.init()
    node = ShuttleJointRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
"""
            )

        # Strip overhead sensor-gantry trimesh collisions on static Montrac rail & switch models
        # (keeping 100% identical visual meshes) so dynamic workpieces riding at z=0.919..0.985m
        # inside the 4-wall shuttle pocket never snag on overhead rail sensor arches.
        if mfja_models:
            for r_mod in (
                'cell_static_droit_final',
                'cell_static_gauche_final',
                'cell_path_right',
                'cell_path_left',
                'rail_switch_3pos_droit',
                'rail_switch_3pos_droit_static_black',
            ):
                src_rdir = os.path.join(mfja_models, r_mod)
                if not os.path.isfile(os.path.join(src_rdir, 'model.sdf')):
                    continue
                dst_rdir = os.path.join(shuttle_tmp_root, r_mod)
                os.makedirs(dst_rdir, exist_ok=True)
                rcfg = os.path.join(src_rdir, 'model.config')
                if os.path.isfile(rcfg):
                    with open(os.path.join(dst_rdir, 'model.config'), 'w', encoding='utf-8') as cf:
                        cf.write(open(rcfg, 'r', encoding='utf-8').read())
                rsdf = open(os.path.join(src_rdir, 'model.sdf'), 'r', encoding='utf-8').read()
                rsdf = re.sub(r'<collision\b[^>]*>.*?</collision>', '', rsdf, flags=re.DOTALL)
                # Point relative mesh URIs to mfja_models so file:// model dir still resolves meshes
                rsdf = rsdf.replace(
                    f'model://{r_mod}/',
                    f'file://{src_rdir}/',
                )
                with open(os.path.join(dst_rdir, 'model.sdf'), 'w', encoding='utf-8') as sf:
                    sf.write(rsdf)
                src_xml = src_xml.replace(
                    f'<uri>model://{r_mod}</uri>',
                    f'<uri>file://{dst_rdir}</uri>',
                )
        if cpu_lightweight:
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
            # Throttle SceneBroadcaster dynamic_pose/info from 200 Hz physics rate to 20 Hz
            src_xml = re.sub(
                r'(<plugin\s+filename="gz-sim-scene-broadcaster-system"\s+name="gz::sim::systems::SceneBroadcaster"\s*>)',
                r'\1\n      <state_hertz>20</state_hertz>',
                src_xml,
                count=1,
            )
            # Use 200 Hz DART physics step (~1.00x RTF) for crisp rigid-body finger contact and 3 Hz 640x480 ZED 2 QC
            src_xml = src_xml.replace('<update_rate>10</update_rate>', '<update_rate>3</update_rate>')
            # Center ZED 2 Poste A over both poste_a_fixture (-10.85,-2.95) and central-bay handoff (-11.08,-2.98)
            src_xml = src_xml.replace(
                '<pose>-10.65 -2.95 1.75 0 1.5708 0</pose>',
                '<pose>-10.86 -2.96 1.75 0 1.5708 0</pose>',
                1,
            )
            if 'usine40_overview_cam' not in src_xml:
                overview_cam_xml = """
    <model name="usine40_overview_cam">
      <static>true</static>
      <pose>-12.80 0.15 5.30 0.0 0.82 -1.5708</pose>
      <link name="cam_link">
        <sensor name="overview_camera" type="camera">
          <always_on>true</always_on>
          <update_rate>5</update_rate>
          <visualize>false</visualize>
          <topic>/usine40/overview_cam/image</topic>
          <camera>
            <horizontal_fov>1.620</horizontal_fov>
            <image>
              <width>768</width>
              <height>468</height>
              <format>R8G8B8</format>
            </image>
            <clip>
              <near>0.2</near>
              <far>30.0</far>
            </clip>
          </camera>
        </sensor>
      </link>
    </model>
"""
                src_xml = src_xml.replace('</world>', overview_cam_xml + '\n  </world>', 1)
        tmp_stem = os.path.join(tempfile.gettempdir(), f'{world_entity_name}_cpu_{os.getpid()}')
        with open(tmp_stem + '.world', 'w', encoding='utf-8') as fh:
            fh.write(src_xml)
        sim_world_arg = tmp_stem
    else:
        sim_world_arg = world_entity_name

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
        import importlib.util

        spawner_path = os.path.join(os.path.dirname(__file__), 'physics_robot_spawner.py')
        spawner_spec = importlib.util.spec_from_file_location('physics_robot_spawner', spawner_path)
        assert spawner_spec is not None and spawner_spec.loader is not None
        spawner_mod = importlib.util.module_from_spec(spawner_spec)
        spawner_spec.loader.exec_module(spawner_mod)

        world_file_full = (
            sim_world_arg + '.world'
            if os.path.isfile(sim_world_arg + '.world')
            else os.path.join(mfja_desc_share, 'worlds', sim_world_arg + '.world')
        )
        # Stage 1 (t=0s): Gazebo Harmonic + DART-physics-enabled robots + bridges
        actions.extend(
            spawner_mod.build_physics_gazebo_and_robots_actions(
                world_file_path=world_file_full,
                world_entity_name=world_entity_name,
                robot_config_path=robot_config_arg,
                mfja_desc_share=mfja_desc_share,
                control_share=control_share,
                merged_model_path=merged_model_path,
                merged_resource_path=merged_resource_path,
                gz_partition=gz_partition,
                use_sim_time=use_sim_time,
                enable_gui=_as_bool(LaunchConfiguration('gui').perform(context)),
                start_paused=_as_bool(LaunchConfiguration('start_paused').perform(context)),
                skip_models={'yaskawa_hc10', 'yaskawa_hc10dt'} if use_niel_yaskawa else None,
            )
        )

        # Stage 1b (t=3.5s): Niel's unmodified mfja_yaskawa ros2_control Yaskawa arms + standalone DART EEF jaws
        if use_niel_yaskawa and mfja_yaskawa_gz_share:
            eef_path = os.path.join(os.path.dirname(__file__), 'niel_yaskawa_eef_bridge.py')
            eef_spec = importlib.util.spec_from_file_location('niel_yaskawa_eef_bridge', eef_path)
            assert eef_spec is not None and eef_spec.loader is not None
            eef_mod = importlib.util.module_from_spec(eef_spec)
            eef_spec.loader.exec_module(eef_mod)

            actions.append(
                TimerAction(
                    period=3.5,
                    actions=[
                        GroupAction(
                            scoped=True,
                            actions=[
                                IncludeLaunchDescription(
                                    PythonLaunchDescriptionSource(
                                        os.path.join(
                                            mfja_yaskawa_gz_share,
                                            'launch',
                                            'yaskawa_gazebo.launch.py',
                                        )
                                    ),
                                    launch_arguments={
                                        'start_gazebo': 'false',
                                        'world_name': world_entity_name,
                                        'gz_partition': gz_partition,
                                        'poses': 'room_315',
                                        'robots': 'left,right',
                                        'motoros2_sim': LaunchConfiguration('yaskawa_motoros2_sim'),
                                        'activate_arm_controller': 'false',
                                        'publish_robot_tf': 'true',
                                    }.items(),
                                ),
                            ],
                        ),
                    ],
                )
            )
            actions.append(
                TimerAction(
                    period=4.0,
                    actions=eef_mod.build_niel_eef_gazebo_actions(
                        world_entity_name=world_entity_name,
                        use_sim_time=use_sim_time,
                    ),
                )
            )

        # Stage 2 (t=4.5s): Upstream Room 315 Dual Montrac Shuttles + 3-DOF DART Joint Controllers
        shuttle_joint_bridge_topics = [
            '/usine40/shuttle_joints/right/jx@std_msgs/msg/Float64]gz.msgs.Double',
            '/usine40/shuttle_joints/right/jy@std_msgs/msg/Float64]gz.msgs.Double',
            '/usine40/shuttle_joints/right/jyaw@std_msgs/msg/Float64]gz.msgs.Double',
            '/usine40/shuttle_joints/left/jx@std_msgs/msg/Float64]gz.msgs.Double',
            '/usine40/shuttle_joints/left/jy@std_msgs/msg/Float64]gz.msgs.Double',
            '/usine40/shuttle_joints/left/jyaw@std_msgs/msg/Float64]gz.msgs.Double',
        ]
        actions.append(
            TimerAction(
                period=3.5,
                actions=[
                    ExecuteProcess(
                        cmd=[
                            'ros2',
                            'run',
                            'ros_gz_bridge',
                            'parameter_bridge',
                            *shuttle_joint_bridge_topics,
                            '--ros-args',
                            '-r',
                            '__node:=usine40_shuttle_joint_bridge',
                        ],
                        output='screen',
                    ),
                    ExecuteProcess(
                        cmd=['python3', relay_script_path],
                        output='screen',
                    ),
                ],
            )
        )
        actions.append(
            TimerAction(
                period=4.5,
                actions=[
                    GroupAction(
                        scoped=True,
                        actions=[
                            SetLaunchConfiguration('use_sim_time', 'false'),
                            IncludeLaunchDescription(
                                PythonLaunchDescriptionSource(
                                    os.path.join(
                                        control_share,
                                        'launch',
                                        'room_315_dual_kinematic_shuttles.launch.py',
                                    )
                                ),
                                launch_arguments={
                                    'gazebo_world_name': 'usine40_joint_driven',
                                    'gazebo_set_pose_rate_hz': '60.0',
                                    'visual_debug_colors': 'false',
                                    'show_device_markers': 'false',
                                    'enable_payload_visuals': 'false',
                                    'use_sim_time': 'false',
                                    'right_shuttle_count': LaunchConfiguration(
                                        'room315_right_shuttle_count'
                                    ),
                                    'left_shuttle_count': LaunchConfiguration(
                                        'room315_left_shuttle_count'
                                    ),
                                    'right_start_slot': LaunchConfiguration(
                                        'room315_right_start_slot'
                                    ),
                                    'left_start_slot': LaunchConfiguration(
                                        'room315_left_start_slot'
                                    ),
                                    'start_enabled': LaunchConfiguration(
                                        'room315_shuttles_start_enabled'
                                    ),
                                    'enable_right': 'true',
                                    'enable_left': 'true',
                                }.items(),
                            ),
                        ],
                    ),
                ],
            )
        )

        # Stage 3 (t=5.5s): Upstream Room 315 Rail Perception & Safety Supervisor
        actions.append(
            TimerAction(
                period=5.5,
                actions=[
                    GroupAction(
                        scoped=True,
                        actions=[
                            SetLaunchConfiguration('use_sim_time', 'false'),
                            IncludeLaunchDescription(
                                PythonLaunchDescriptionSource(
                                    os.path.join(
                                        control_share,
                                        'launch',
                                        'room_315_perception_and_safety.launch.py',
                                    )
                                ),
                                launch_arguments={
                                    'use_sim_time': 'false',
                                    'enable_camera_bridge': LaunchConfiguration(
                                        'enable_rail_camera_bridge'
                                    ),
                                    'enable_supervisor': 'true',
                                    'enable_dataset_recorder': 'false',
                                }.items(),
                            ),
                        ],
                    ),
                ],
            )
        )

    l1_l2_delay = 6.0 if enable_gazebo else 0.5
    l3_l4_l5_delay = 7.5 if enable_gazebo else 1.5
    l7_l8_delay = 8.5 if enable_gazebo else 2.0

    # Stage 4: Lot 1 Supervision (Safety, Twin, PlanSys2 Orchestrator) + Lot 2 ZED 2 Perception
    # Note: All rclpy Python nodes run with use_sim_time='false' to avoid the ROS 2 Jazzy
    # MultiThreadedExecutor + ROSClock waitset busy-spin bug (~100% CPU per Python node).
    actions.append(
        TimerAction(
            period=l1_l2_delay,
            actions=[
                GroupAction(
                    scoped=True,
                    actions=[
                        SetLaunchConfiguration('use_sim_time', 'false'),
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(
                                os.path.join(bringup_share, 'launch', 'lot1_supervision.launch.py')
                            ),
                            launch_arguments={
                                'use_sim_time': 'false',
                                'world_name': world_entity_name,
                                'enable_l8': 'false',
                                'poste_a_joint_states_topic': (
                                    '/yaskawa_LEFT/joint_state_broadcaster/joint_states'
                                    if use_niel_yaskawa
                                    else '/yaskawa_hc10dt_1/joint_states'
                                ),
                                'poste_b_joint_states_topic': (
                                    '/yaskawa_RIGHT/joint_state_broadcaster/joint_states'
                                    if use_niel_yaskawa
                                    else '/yaskawa_hc10_1/joint_states'
                                ),
                            }.items(),
                        ),
                    ],
                ),
                GroupAction(
                    scoped=True,
                    actions=[
                        SetLaunchConfiguration('use_sim_time', 'false'),
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(
                                os.path.join(bringup_share, 'launch', 'lot2_perception_zed2.launch.py')
                            ),
                            launch_arguments={
                                'use_sim_time': 'false',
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
                        SetLaunchConfiguration('use_sim_time', 'false'),
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(
                                os.path.join(
                                    bringup_share, 'launch', 'lot3_manipulation_yaskawa.launch.py'
                                )
                            ),
                            launch_arguments={
                                'station_id': 'all',
                                'use_sim_time': 'false',
                                'yaskawa_backend': yaskawa_backend,
                                'enable_ros1_bridge_adapter': (
                                    'false'
                                    if use_niel_yaskawa
                                    else LaunchConfiguration('enable_ros1_bridge_adapter')
                                ),
                            }.items(),
                        ),
                    ],
                ),
                GroupAction(
                    scoped=True,
                    actions=[
                        SetLaunchConfiguration('use_sim_time', 'false'),
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(
                                os.path.join(
                                    bringup_share, 'launch', 'lot4_montrac_intralogistics.launch.py'
                                )
                            ),
                            launch_arguments={
                                'use_sim_time': 'false',
                                'world_name': world_entity_name,
                            }.items(),
                        ),
                    ],
                ),
                GroupAction(
                    scoped=True,
                    actions=[
                        SetLaunchConfiguration('use_sim_time', 'false'),
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(
                                os.path.join(bringup_share, 'launch', 'lot5_tiago_logistics.launch.py')
                            ),
                            launch_arguments={
                                'use_sim_time': 'false',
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
                        SetLaunchConfiguration('use_sim_time', 'false'),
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
                        SetLaunchConfiguration('use_sim_time', 'false'),
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(
                                os.path.join(bringup_share, 'launch', 'lot8_nl_plansys2.launch.py')
                            ),
                            launch_arguments={
                                'use_sim_time': 'false',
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
            'yaskawa_backend',
            default_value='niel_ros2_control',
            choices=['niel_ros2_control', 'legacy_gz'],
            description='Yaskawa arm backend: unmodified Niel mfja_yaskawa (niel_ros2_control) or legacy Gazebo.',
        ),
        DeclareLaunchArgument(
            'yaskawa_motoros2_sim',
            default_value='true',
            choices=['true', 'false'],
            description='Start Niel mfja_yaskawa_motoros2_sim imitation alongside gz_ros2_control.',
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
