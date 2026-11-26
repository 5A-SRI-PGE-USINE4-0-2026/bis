"""ROS 2 node wrapper for the DART-physics workpiece digital twin manager (Lot 1 + Lot 6).

Gazebo Harmonic DART rigid-body physics is the 100% exclusive authority moving workpieces:
  - Each part is spawned ONCE onto the Stock table via ``/world/<world_name>/create``
    (``SpawnEntity``) when ``SPAWN_STOCK`` is requested, settling onto the table under
    ``-9.8 m/s^2`` gravity.
  - ZERO ``SetEntityPose`` calls are ever issued on workpieces! All transport and
    manipulation occur purely via physical DART contact forces (force-PID parallel jaws,
    table collision slabs, and the 4-wall Montrac shuttle carrier pocket).
  - Live 6-DOF workpiece poses are read from Gazebo's ``dynamic_pose/info`` stream
    (``/usine40/world/raw_dynamic_poses``) at 30+ Hz and republished on
    ``/usine40/workpieces/active_state`` and ``/usine40/workpieces/states``.
"""

from __future__ import annotations

import json
import os
import re
import threading
import time
from typing import Dict, List, Optional, Set

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped
from mfja_rail_interfaces.msg import ShuttleState
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from usine40_interfaces.msg import WorkpieceState
from usine40_interfaces.srv import AttachWorkpiece

from .workpiece_twin_logic import (
    DEFAULT_ANCHORS,
    DEFAULT_ROBOT_BASES,
    Pose6D,
    WorkpieceRecord,
    WorkpieceTwinEngine,
    quaternion_from_rpy,
    rpy_from_quaternion,
    yaw_from_quaternion,
)


FALLBACK_DYNAMIC_PART_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{entity_name}">
    <static>false</static>
    <link name="part_link">
      <kinematic>false</kinematic>
      <gravity>true</gravity>
      <self_collide>false</self_collide>
      <inertial>
        <pose>0 0 0.026 0 0 0</pose>
        <mass>0.12</mass>
        <inertia>
          <ixx>0.00010</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>0.00012</iyy><iyz>0</iyz><izz>0.00014</izz>
        </inertia>
      </inertial>
      <visual name="base_vis">
        <pose>0 0 0.017 0 0 0</pose>
        <geometry><box><size>0.096 0.064 0.034</size></box></geometry>
        <material><ambient>0.12 0.88 0.22 1</ambient><diffuse>0.12 0.88 0.22 1</diffuse></material>
      </visual>
      <collision name="base_col">
        <pose>0 0 0.017 0 0 0</pose>
        <geometry><box><size>0.096 0.064 0.034</size></box></geometry>
        <surface>
          <friction><ode><mu>2.5</mu><mu2>2.5</mu2></ode></friction>
          <contact>
            <collide_bitmask>0xffff</collide_bitmask>
            <ode><kp>500000</kp><kd>40</kd><max_vel>0.05</max_vel><min_depth>0.0005</min_depth></ode>
          </contact>
        </surface>
      </collision>
      <visual name="neck_vis">
        <pose>0 0 0.046 0 0 0</pose>
        <geometry><box><size>0.032 0.032 0.024</size></box></geometry>
        <material><ambient>0.10 0.72 0.20 1</ambient><diffuse>0.10 0.72 0.20 1</diffuse></material>
      </visual>
      <collision name="neck_col">
        <pose>0 0 0.046 0 0 0</pose>
        <geometry><box><size>0.032 0.032 0.024</size></box></geometry>
        <surface>
          <friction><ode><mu>3.0</mu><mu2>3.0</mu2></ode></friction>
          <contact>
            <collide_bitmask>0xffff</collide_bitmask>
            <ode><kp>500000</kp><kd>40</kd><max_vel>0.05</max_vel><min_depth>0.0005</min_depth></ode>
          </contact>
        </surface>
      </collision>
      <visual name="cap_vis">
        <pose>0 0 0.062 0 0 0</pose>
        <geometry><box><size>0.050 0.050 0.008</size></box></geometry>
        <material><ambient>0.12 0.88 0.22 1</ambient><diffuse>0.12 0.88 0.22 1</diffuse></material>
      </visual>
      <collision name="cap_col">
        <pose>0 0 0.062 0 0 0</pose>
        <geometry><box><size>0.050 0.050 0.008</size></box></geometry>
        <surface>
          <friction><ode><mu>2.5</mu><mu2>2.5</mu2></ode></friction>
          <contact>
            <collide_bitmask>0xffff</collide_bitmask>
            <ode><kp>500000</kp><kd>40</kd><max_vel>0.05</max_vel><min_depth>0.0005</min_depth></ode>
          </contact>
        </surface>
      </collision>
    </link>
    <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
      <publish_model_pose>true</publish_model_pose>
      <publish_link_pose>false</publish_link_pose>
      <publish_nested_model_pose>true</publish_nested_model_pose>
      <update_frequency>30</update_frequency>
    </plugin>
  </model>
</sdf>
"""


class WorkpieceTwinManagerNode(Node):
    """Spawns dynamic rigid-body workpieces at Stock and streams true Gazebo DART physics poses."""

    def __init__(self) -> None:
        super().__init__('workpiece_twin_manager_node')
        self._cb_group = ReentrantCallbackGroup()
        self._srv_cb_group = MutuallyExclusiveCallbackGroup()
        self._dyn_cb_group = MutuallyExclusiveCallbackGroup()
        self._lock = threading.RLock()

        # Core parameters
        self.declare_parameter('world_name', 'usine40_room315')
        self.declare_parameter('update_rate_hz', 30.0)
        self.declare_parameter('handoff_blend_sec', 0.0)
        self.declare_parameter('hidden_z', -5.0)
        self.declare_parameter('defect_yaw_offset_rad', 0.45)
        self.declare_parameter('tiago_carry_offset', [0.38, 0.0, 0.88])
        self.declare_parameter('shuttle_z_offset', 0.08)
        self.declare_parameter('stock_spawn_pose', [-9.00, -1.02, 0.724, 0.0])
        self.declare_parameter('variant_raw_model', 'usine40_part_raw')
        self.declare_parameter('variant_op1_ok_model', 'usine40_part_op1_ok')
        self.declare_parameter('variant_ok_model', 'usine40_part_ok')
        self.declare_parameter('variant_defect_model', 'usine40_part_defect')

        self.declare_parameter('tiago_world_pose_topic', '/usine40/tiago/world_pose')
        self.declare_parameter('raw_dynamic_poses_topic', '/usine40/world/raw_dynamic_poses')
        self.declare_parameter('dynamic_poses_topic', '/usine40/world/dynamic_poses')
        self.declare_parameter('poste_a_joint_states_topic', '/yaskawa_hc10dt_1/joint_states')
        self.declare_parameter('poste_b_joint_states_topic', '/yaskawa_hc10_1/joint_states')
        self.declare_parameter('staubli_joint_states_topic', '/staubli1/joint_states')
        self.declare_parameter('tiago_joint_states_topic', '/tiago1/joint_states')
        self.declare_parameter('left_shuttle_state_topic', '/room_315/rails/left/shuttles/state')
        self.declare_parameter('right_shuttle_state_topic', '/room_315/rails/right/shuttles/state')
        self.declare_parameter('left_shuttle_pose_topic', '/room_315/rails/left/shuttles/pose_cmd')
        self.declare_parameter('right_shuttle_pose_topic', '/room_315/rails/right/shuttles/pose_cmd')

        anchors: Dict[str, list[float]] = {}
        for anchor_name, default_pose in DEFAULT_ANCHORS.items():
            param_name = f'anchors.{anchor_name}'
            self.declare_parameter(param_name, list(default_pose))
            anchors[anchor_name] = list(self.get_parameter(param_name).value)

        robot_bases: Dict[str, list[float]] = {}
        for rname, default_base in DEFAULT_ROBOT_BASES.items():
            param_name = f'robot_bases.{rname}'
            self.declare_parameter(param_name, list(default_base))
            robot_bases[rname] = list(self.get_parameter(param_name).value)

        variant_models = {
            'raw': str(self.get_parameter('variant_raw_model').value),
            'op1_ok': str(self.get_parameter('variant_op1_ok_model').value),
            'ok': str(self.get_parameter('variant_ok_model').value),
            'defect': str(self.get_parameter('variant_defect_model').value),
        }

        self._world_name = str(self.get_parameter('world_name').value)
        update_rate = max(5.0, float(self.get_parameter('update_rate_hz').value))
        spawn_vals = list(self.get_parameter('stock_spawn_pose').value)
        self._stock_spawn_xyzyaw = (
            float(spawn_vals[0]),
            float(spawn_vals[1]),
            float(spawn_vals[2]),
            float(spawn_vals[3]) if len(spawn_vals) > 3 else 0.0,
        )

        self._engine = WorkpieceTwinEngine(
            anchors=anchors,
            variant_models=variant_models,
            robot_bases=robot_bases,
            hidden_z=float(self.get_parameter('hidden_z').value),
            defect_yaw_offset_rad=float(self.get_parameter('defect_yaw_offset_rad').value),
            tiago_carry_offset=list(self.get_parameter('tiago_carry_offset').value),
            shuttle_z_offset=float(self.get_parameter('shuttle_z_offset').value),
            handoff_blend_sec=0.0,
        )

        # Gazebo SpawnEntity (one-time spawn at Stock) & DeleteEntity (batch reset cleanup only)
        self._spawn_client = self.create_client(
            SpawnEntity,
            f'/world/{self._world_name}/create',
            callback_group=self._cb_group,
        )
        self._delete_client = self.create_client(
            DeleteEntity,
            f'/world/{self._world_name}/remove',
            callback_group=self._cb_group,
        )

        self._spawned_entities: Dict[str, str] = {}
        self._pending_dyn_bind: List[str] = []
        self._part_dyn_index: Dict[str, int] = {}
        self._preexisting_indices: Set[int] = set()
        self._baseline_captured: bool = False
        self._tick_counter: int = 0
        self._has_left_pose_cmd = False
        self._has_right_pose_cmd = False
        self._has_gt_tiago_pose = False
        self._last_gt_pub_mono = 0.0

        # Publishers
        self._states_pub = self.create_publisher(String, '/usine40/workpieces/states', 10)
        self._active_state_pub = self.create_publisher(
            WorkpieceState, '/usine40/workpieces/active_state', 10
        )
        self._dyn_poses_pub = self.create_publisher(
            TFMessage, str(self.get_parameter('dynamic_poses_topic').value), 20
        )

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        dyn_pose_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Subscriptions
        self.create_subscription(
            TFMessage,
            str(self.get_parameter('raw_dynamic_poses_topic').value),
            self._on_raw_dynamic_poses,
            dyn_pose_qos,
            callback_group=self._dyn_cb_group,
        )
        self.create_subscription(
            PoseStamped,
            str(self.get_parameter('tiago_world_pose_topic').value),
            self._on_tiago_pose,
            10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            PoseStamped,
            str(self.get_parameter('left_shuttle_pose_topic').value),
            self._on_left_shuttle_pose_cmd,
            10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            PoseStamped,
            str(self.get_parameter('right_shuttle_pose_topic').value),
            self._on_right_shuttle_pose_cmd,
            10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            ShuttleState,
            str(self.get_parameter('left_shuttle_state_topic').value),
            self._on_left_shuttle,
            10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            ShuttleState,
            str(self.get_parameter('right_shuttle_state_topic').value),
            self._on_right_shuttle,
            10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            JointState,
            str(self.get_parameter('poste_a_joint_states_topic').value),
            self._on_poste_a_joints,
            sensor_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            JointState,
            str(self.get_parameter('poste_b_joint_states_topic').value),
            self._on_poste_b_joints,
            sensor_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            JointState,
            str(self.get_parameter('staubli_joint_states_topic').value),
            self._on_staubli_joints,
            sensor_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            JointState,
            str(self.get_parameter('tiago_joint_states_topic').value),
            self._on_tiago_joints,
            sensor_qos,
            callback_group=self._cb_group,
        )

        # Management service (isolated callback group so high-rate pose streams never starve RPCs)
        self.create_service(
            AttachWorkpiece,
            '/usine40/workpieces/manage',
            self._on_manage,
            callback_group=self._srv_cb_group,
        )

        # 30 Hz telemetry publish timer (strictly read-only: zero SetEntityPose!)
        self.create_timer(1.0 / update_rate, self._on_update_timer, callback_group=self._cb_group)
        self.get_logger().info(
            f'WorkpieceTwinManagerNode DART-physics mode ready '
            f'(world={self._world_name}, rate={update_rate:.1f}Hz, zero SetEntityPose)'
        )

    # ------------------------------------------------------------------
    # Dynamic rigid-body workpiece SDF loader & one-shot Stock spawner
    # ------------------------------------------------------------------

    def _load_dynamic_part_sdf(self, entity_name: str) -> str:
        try:
            desc_share = get_package_share_directory('usine40_description')
            sdf_path = os.path.join(desc_share, 'models', 'usine40_part_ok', 'model.sdf')
            if os.path.isfile(sdf_path):
                with open(sdf_path, 'r', encoding='utf-8') as f:
                    raw = f.read()
                if '<kinematic>false</kinematic>' in raw:
                    return re.sub(
                        r'<model\s+name="[^"]+"',
                        f'<model name="{entity_name}"',
                        raw,
                        count=1,
                    )
        except PackageNotFoundError:
            pass
        return FALLBACK_DYNAMIC_PART_SDF.format(entity_name=entity_name)

    def _spawn_dynamic_part_at_stock(self, part_id: str) -> bool:
        safe_id = re.sub(r'[^a-zA-Z0-9_]', '_', part_id).lower()
        entity_name = f'usine40_part_{safe_id}'
        with self._lock:
            if part_id in self._spawned_entities:
                return True

        if not self._spawn_client.wait_for_service(timeout_sec=1.5):
            return False

        sx, sy, sz, syaw = self._stock_spawn_xyzyaw
        qx, qy, qz, qw = quaternion_from_rpy(0.0, 0.0, syaw)
        req = SpawnEntity.Request()
        req.entity_factory.name = entity_name
        req.entity_factory.allow_renaming = False
        req.entity_factory.sdf = self._load_dynamic_part_sdf(entity_name)
        req.entity_factory.pose.position.x = sx
        req.entity_factory.pose.position.y = sy
        req.entity_factory.pose.position.z = sz
        req.entity_factory.pose.orientation.x = qx
        req.entity_factory.pose.orientation.y = qy
        req.entity_factory.pose.orientation.z = qz
        req.entity_factory.pose.orientation.w = qw

        done_evt = threading.Event()
        fut = self._spawn_client.call_async(req)
        fut.add_done_callback(lambda _f: done_evt.set())
        done_evt.wait(timeout=4.0)

        spawn_ok = False
        if done_evt.is_set():
            try:
                res = fut.result()
                spawn_ok = bool(res is not None and res.success)
            except Exception:
                spawn_ok = False

        if spawn_ok:
            with self._lock:
                self._spawned_entities[part_id] = entity_name
                if part_id not in self._pending_dyn_bind:
                    self._pending_dyn_bind.append(part_id)
                self._engine.update_physics_pose6d(part_id, (sx, sy, sz - 0.004, 0.0, 0.0, syaw))
            # Allow 0.35s for DART -9.8 m/s^2 gravity settle onto Stock table (z=0.720m)
            time.sleep(0.35)
            self.get_logger().info(
                f'Spawned dynamic rigid-body {entity_name} onto Stock ({sx:.2f}, {sy:.2f}, {sz:.3f})'
            )
        return spawn_ok

    def _delete_all_spawned_parts(self) -> None:
        with self._lock:
            entities = list(self._spawned_entities.values())
            self._spawned_entities.clear()
            self._pending_dyn_bind.clear()
            self._part_dyn_index.clear()
        if not entities or not self._delete_client.service_is_ready():
            return
        for ename in entities:
            req = DeleteEntity.Request()
            req.entity.name = ename
            req.entity.type = Entity.MODEL
            self._delete_client.call_async(req)

    # ------------------------------------------------------------------
    # Message conversion
    # ------------------------------------------------------------------

    def _record_to_msg(self, rec: Optional[WorkpieceRecord]) -> WorkpieceState:
        msg = WorkpieceState()
        msg.stamp = self.get_clock().now().to_msg()
        if rec is None:
            return msg
        msg.part_id = rec.part_id
        msg.batch_id = rec.batch_id
        msg.stage = rec.stage
        msg.holder = rec.holder
        msg.quality_status = rec.quality_status
        msg.simulated_defect = bool(rec.simulated_defect)
        msg.defect_type = rec.defect_type
        msg.rework_count = int(rec.rework_count)
        x, y, z, roll, pitch, yaw = rec.pose6d
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = float(z)
        qx, qy, qz, qw = quaternion_from_rpy(roll, pitch, yaw)
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        return msg

    # ------------------------------------------------------------------
    # Subscription callbacks (Gazebo DART ground-truth pose reader)
    # ------------------------------------------------------------------

    def _on_raw_dynamic_poses(self, msg: TFMessage) -> None:
        now = time.monotonic()
        if now - self._last_gt_pub_mono < 0.024:
            return
        transforms = msg.transforms
        if not transforms:
            return

        # 1. Capture pre-existing non-workpiece world entity indices before any part spawns
        with self._lock:
            if not self._baseline_captured and not self._spawned_entities and len(transforms) >= 50:
                self._preexisting_indices = set(range(len(transforms)))
                self._baseline_captured = True

        # 2. Resolve tiago1 ground-truth pose across any ros_gz_sim create permutation
        tiago_tf: Optional[TransformStamped] = None
        tiago_idx: int = -1
        for idx, t in enumerate(transforms):
            if t.child_frame_id == 'tiago1':
                tiago_tf = t
                tiago_idx = idx
                break
        if tiago_tf is None:
            fixed_idxs: list[int] = []
            for idx, tf_entry in enumerate(transforms):
                tp = tf_entry.transform.translation
                if (
                    (abs(tp.x + 10.4366) < 0.08 and abs(tp.y + 3.0) < 0.08 and abs(tp.z - 0.62) < 0.08)
                    or (abs(tp.x + 15.1622) < 0.08 and abs(tp.y + 3.0) < 0.08 and abs(tp.z - 0.62) < 0.08)
                    or (abs(tp.x + 15.1622) < 0.08 and abs(tp.y + 6.0) < 0.08 and abs(tp.z - 1.0) < 0.08)
                    or (abs(tp.x + 10.6366) < 0.08 and abs(tp.y + 6.0) < 0.08 and abs(tp.z - 1.0) < 0.08)
                ):
                    fixed_idxs.append(idx)
            if len(fixed_idxs) == 4:
                lo, hi = min(fixed_idxs), max(fixed_idxs)
                if hi - lo == 4:
                    fixed_set = set(fixed_idxs)
                    for cand in range(lo, hi + 1):
                        if cand not in fixed_set:
                            tiago_tf = transforms[cand]
                            tiago_idx = cand
                            break
                elif hi - lo == 3:
                    if (
                        hi + 1 < len(transforms)
                        and transforms[hi + 1].transform.translation.x < -5.0
                        and abs(transforms[hi + 1].transform.translation.z) < 0.08
                    ):
                        tiago_tf = transforms[hi + 1]
                        tiago_idx = hi + 1
                    elif (
                        lo - 1 >= 0
                        and transforms[lo - 1].transform.translation.x < -5.0
                        and abs(transforms[lo - 1].transform.translation.z) < 0.08
                    ):
                        tiago_tf = transforms[lo - 1]
                        tiago_idx = lo - 1
            if tiago_tf is None:
                # Fallback when yaskawa_LEFT/RIGHT spawn asynchronously (niel_ros2_control),
                # changing the fixed_idxs bracket: match tiago1 in the Room 315 corridor.
                for idx, tf_entry in enumerate(transforms):
                    tp = tf_entry.transform.translation
                    if not (-17.6 < tp.x < -8.0 and -3.9 < tp.y < 0.2 and abs(tp.z) < 0.08):
                        continue
                    is_carter_or_human = (
                        (abs(tp.x + 14.39) < 0.25 and abs(tp.y + 2.33) < 0.25)
                        or (abs(tp.x + 13.34) < 0.25 and abs(tp.y + 2.33) < 0.25)
                        or (abs(tp.x + 12.80) < 0.25 and abs(tp.y - 2.00) < 0.25)
                    )
                    if not is_carter_or_human:
                        tiago_tf = tf_entry
                        tiago_idx = idx
                        break

        self._last_gt_pub_mono = now
        out_tfs: List[TransformStamped] = []

        if tiago_tf is not None:
            p = tiago_tf.transform.translation
            q = tiago_tf.transform.rotation
            yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
            with self._lock:
                self._has_gt_tiago_pose = True
                self._engine.update_tiago_pose(float(p.x), float(p.y), float(p.z), yaw)

            tagged_tiago = TransformStamped()
            tagged_tiago.header = tiago_tf.header
            if not tagged_tiago.header.frame_id:
                tagged_tiago.header.frame_id = 'world'
            tagged_tiago.child_frame_id = 'tiago1'
            tagged_tiago.transform = tiago_tf.transform
            out_tfs.append(tagged_tiago)

        # 3. Read live 6-DOF DART physics poses for all spawned workpieces.
        # In Gazebo Harmonic dynamic_pose/info, root <model> entities appear at the front of
        # msg.transforms in exact creation order (all with world x < -5.0), followed by child
        # <link> local poses (|x| < 1.5). Filtering out shuttles, human_operator, overview_cam,
        # the 4 fixed arms, and tiago1 leaves spawned workpieces in exact spawn order!
        with self._lock:
            ordered_pids = list(self._spawned_entities.keys())
            if ordered_pids:
                name_to_pid = {ename: pid for pid, ename in self._spawned_entities.items()}
                matched_by_name = False
                for tf_entry in transforms:
                    cid = tf_entry.child_frame_id
                    if cid in name_to_pid:
                        matched_by_name = True
                        pid = name_to_pid[cid]
                        tp = tf_entry.transform.translation
                        tq = tf_entry.transform.rotation
                        r, p_ang, yw = rpy_from_quaternion(tq.x, tq.y, tq.z, tq.w)
                        self._engine.update_physics_pose6d(
                            pid, (float(tp.x), float(tp.y), float(tp.z), r, p_ang, yw)
                        )

                if not matched_by_name:
                    wp_tfs: List[TransformStamped] = []
                    for idx, tf_entry in enumerate(transforms):
                        if idx == tiago_idx:
                            continue
                        tp = tf_entry.transform.translation
                        if tp.x > -5.0 or tp.z < 0.25 or tp.z > 3.5:
                            continue
                        # Exclude fixed robot bases and standalone Niel gripper anchors
                        if (
                            (abs(tp.x + 10.4366) < 0.08 and abs(tp.y + 3.0) < 0.08 and abs(tp.z - 0.62) < 0.08)
                            or (abs(tp.x + 15.1622) < 0.08 and abs(tp.y + 3.0) < 0.08 and abs(tp.z - 0.62) < 0.08)
                            or (abs(tp.x + 15.1622) < 0.08 and abs(tp.y + 6.0) < 0.08 and abs(tp.z - 1.0) < 0.08)
                            or (abs(tp.x + 10.6366) < 0.08 and abs(tp.y + 6.0) < 0.08 and abs(tp.z - 1.0) < 0.08)
                            or (abs(tp.x + 10.5981) < 0.08 and abs(tp.y + 2.3299) < 0.08 and abs(tp.z - 1.5950) < 0.08)
                            or (abs(tp.x + 15.3242) < 0.08 and abs(tp.y + 2.9999) < 0.08 and abs(tp.z - 0.9650) < 0.08)
                        ):
                            continue
                        # Exclude Montrac shuttle root models (z == 0.8393, y < -3.5)
                        if abs(tp.z - 0.8393) < 0.018 and tp.y < -3.5:
                            continue
                        wp_tfs.append(tf_entry)

                    for pid, tf_p in zip(ordered_pids, wp_tfs):
                        tp = tf_p.transform.translation
                        tq = tf_p.transform.rotation
                        r, p_ang, yw = rpy_from_quaternion(tq.x, tq.y, tq.z, tq.w)
                        self._engine.update_physics_pose6d(
                            pid, (float(tp.x), float(tp.y), float(tp.z), r, p_ang, yw)
                        )
                        ename = self._spawned_entities.get(pid, pid)
                        tagged_wp = TransformStamped()
                        tagged_wp.header = tf_p.header
                        if not tagged_wp.header.frame_id:
                            tagged_wp.header.frame_id = 'world'
                        tagged_wp.child_frame_id = ename
                        tagged_wp.transform = tf_p.transform
                        out_tfs.append(tagged_wp)

        if out_tfs:
            self._dyn_poses_pub.publish(TFMessage(transforms=out_tfs))

    def _on_tiago_pose(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        with self._lock:
            if not self._has_gt_tiago_pose:
                self._engine.update_tiago_pose(p.x, p.y, p.z, yaw)

    def _on_poste_a_joints(self, msg: JointState) -> None:
        if self._spawned_entities:
            return
        with self._lock:
            self._engine.update_poste_a_joints(msg.name, msg.position)

    def _on_poste_b_joints(self, msg: JointState) -> None:
        if self._spawned_entities:
            return
        with self._lock:
            self._engine.update_poste_b_joints(msg.name, msg.position)

    def _on_staubli_joints(self, msg: JointState) -> None:
        if self._spawned_entities:
            return
        with self._lock:
            self._engine.update_staubli_joints(msg.name, msg.position)

    def _on_tiago_joints(self, msg: JointState) -> None:
        if self._spawned_entities:
            return
        with self._lock:
            self._engine.update_tiago_joints(msg.name, msg.position)

    def _on_left_shuttle_pose_cmd(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        with self._lock:
            self._has_left_pose_cmd = True
            self._engine.update_left_shuttle_pose(p.x, p.y, p.z, yaw)

    def _on_right_shuttle_pose_cmd(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        with self._lock:
            self._has_right_pose_cmd = True
            self._engine.update_right_shuttle_pose(p.x, p.y, p.z, yaw)

    def _on_left_shuttle(self, msg: ShuttleState) -> None:
        with self._lock:
            if not self._has_left_pose_cmd:
                self._engine.update_left_shuttle_pose(msg.x, msg.y, msg.z, msg.yaw)

    def _on_right_shuttle(self, msg: ShuttleState) -> None:
        with self._lock:
            if not self._has_right_pose_cmd:
                self._engine.update_right_shuttle_pose(msg.x, msg.y, msg.z, msg.yaw)

    # ------------------------------------------------------------------
    # Service callback & 30 Hz telemetry publisher
    # ------------------------------------------------------------------

    def _on_manage(
        self,
        request: AttachWorkpiece.Request,
        response: AttachWorkpiece.Response,
    ) -> AttachWorkpiece.Response:
        cmd = (request.command or '').strip().upper()
        if cmd in ('RESET', 'RESET_ALL', 'CLEAR_ALL'):
            self._delete_all_spawned_parts()

        with self._lock:
            success, message, rec = self._engine.handle_command(
                command=request.command,
                part_id=request.part_id,
                batch_id=request.batch_id,
                holder=request.holder,
                stage=request.stage,
                quality_status=request.quality_status,
                simulated_defect=request.simulated_defect,
                defect_type=request.defect_type,
            )

        if success and cmd in ('SPAWN_STOCK', 'SPAWN') and request.part_id:
            self._spawn_dynamic_part_at_stock(request.part_id)
            with self._lock:
                rec = self._engine.workpieces.get(request.part_id)

        response.success = success
        response.message = message
        response.state = self._record_to_msg(rec)

        self._publish_telemetry(force_states_json=True)
        self.get_logger().info(f'Workpiece manage: {message}')
        return response

    def _publish_telemetry(self, force_states_json: bool = False) -> None:
        with self._lock:
            active = self._engine.refresh_active_pose()
            self._tick_counter += 1
            emit_json = force_states_json or (self._tick_counter % 3 == 0)
            states_payload = self._engine.get_all_states_list() if emit_json else None

        self._active_state_pub.publish(self._record_to_msg(active))
        if states_payload is not None:
            s_msg = String()
            s_msg.data = json.dumps(states_payload)
            self._states_pub.publish(s_msg)

    def _on_update_timer(self) -> None:
        self._publish_telemetry(force_states_json=False)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WorkpieceTwinManagerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
