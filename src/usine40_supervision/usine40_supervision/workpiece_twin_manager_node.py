"""ROS 2 node wrapper for the 30 Hz 6-DOF workpiece digital twin manager (Lot 1 + Lot 6).

Serves:
  - /usine40/workpieces/manage          (usine40_interfaces/srv/AttachWorkpiece)

Subscribes:
  - /usine40/tiago/world_pose           (geometry_msgs/msg/PoseStamped)
  - /yaskawa_hc10dt_1/joint_states      (sensor_msgs/msg/JointState)
  - /yaskawa_hc10_1/joint_states        (sensor_msgs/msg/JointState)
  - /staubli1/joint_states              (sensor_msgs/msg/JointState)
  - /tiago1/joint_states                (sensor_msgs/msg/JointState)
  - /room_315/rails/left/shuttles/pose_cmd  (geometry_msgs/msg/PoseStamped)
  - /room_315/rails/right/shuttles/pose_cmd (geometry_msgs/msg/PoseStamped)
  - /room_315/rails/left/shuttles/state     (mfja_rail_interfaces/msg/ShuttleState)
  - /room_315/rails/right/shuttles/state    (mfja_rail_interfaces/msg/ShuttleState)

Publishes:
  - /usine40/workpieces/states          (std_msgs/msg/String, JSON array, 10 Hz)
  - /usine40/workpieces/active_state    (usine40_interfaces/msg/WorkpieceState, 30 Hz)

Calls:
  - /world/<world_name>/set_pose        (ros_gz_interfaces/srv/SetEntityPose, 30 Hz 6-DOF)
"""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Dict, Optional

from geometry_msgs.msg import PoseStamped, TransformStamped
from mfja_rail_interfaces.msg import ShuttleState
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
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
    yaw_from_quaternion,
)


class WorkpieceTwinManagerNode(Node):
    """Synchronizes logical workpiece states with preloaded Gazebo visual variants at 30 Hz."""

    def __init__(self) -> None:
        super().__init__('workpiece_twin_manager_node')
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.RLock()

        # Core parameters
        self.declare_parameter('world_name', 'usine40_room315')
        self.declare_parameter('update_rate_hz', 30.0)
        self.declare_parameter('handoff_blend_sec', 0.26)
        self.declare_parameter('hidden_z', -5.0)
        self.declare_parameter('defect_yaw_offset_rad', 0.45)
        self.declare_parameter('tiago_carry_offset', [0.38, 0.0, 0.88])
        self.declare_parameter('shuttle_z_offset', 0.06)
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

        self._engine = WorkpieceTwinEngine(
            anchors=anchors,
            variant_models=variant_models,
            robot_bases=robot_bases,
            hidden_z=float(self.get_parameter('hidden_z').value),
            defect_yaw_offset_rad=float(self.get_parameter('defect_yaw_offset_rad').value),
            tiago_carry_offset=list(self.get_parameter('tiago_carry_offset').value),
            shuttle_z_offset=float(self.get_parameter('shuttle_z_offset').value),
            handoff_blend_sec=float(self.get_parameter('handoff_blend_sec').value),
        )

        # Gazebo set_pose client + fast 60ms non-blocking in-flight expiry for fluid 30 Hz tracking
        self._set_pose_client = self.create_client(
            SetEntityPose,
            f'/world/{self._world_name}/set_pose',
            callback_group=self._cb_group,
        )
        self._in_flight_since: Dict[str, float] = {}
        self._in_flight_timeout_sec: float = 0.06
        self._confirmed_pose6d: Dict[str, Pose6D] = {}
        self._tick_counter: int = 0
        self._has_left_pose_cmd = False
        self._has_right_pose_cmd = False

        # Publishers
        self._states_pub = self.create_publisher(String, '/usine40/workpieces/states', 10)
        self._active_state_pub = self.create_publisher(
            WorkpieceState, '/usine40/workpieces/active_state', 10
        )
        self._dyn_poses_pub = self.create_publisher(
            TFMessage, str(self.get_parameter('dynamic_poses_topic').value), 20
        )
        self._has_gt_tiago_pose = False
        self._last_gt_pub_mono = 0.0

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        dyn_pose_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )

        # Pose & Shuttle Subscriptions
        self.create_subscription(
            TFMessage,
            str(self.get_parameter('raw_dynamic_poses_topic').value),
            self._on_raw_dynamic_poses,
            dyn_pose_qos,
            callback_group=self._cb_group,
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

        # Live Robot JointState Subscriptions for 6-DOF Gripper FK Tracking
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

        # Management service
        self.create_service(
            AttachWorkpiece,
            '/usine40/workpieces/manage',
            self._on_manage,
            callback_group=self._cb_group,
        )

        # 30 Hz update timer
        self.create_timer(1.0 / update_rate, self._on_update_timer, callback_group=self._cb_group)
        self.get_logger().info(
            f'WorkpieceTwinManagerNode ready (world={self._world_name}, rate={update_rate:.1f}Hz)'
        )

    # ------------------------------------------------------------------
    # Helper conversion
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

    @staticmethod
    def _pose6d_changed(a: Optional[Pose6D], b: Pose6D, tol: float = 3e-4) -> bool:
        if a is None:
            return True
        return (
            abs(a[0] - b[0]) > tol
            or abs(a[1] - b[1]) > tol
            or abs(a[2] - b[2]) > tol
            or abs(math.atan2(math.sin(a[3] - b[3]), math.cos(a[3] - b[3]))) > tol
            or abs(math.atan2(math.sin(a[4] - b[4]), math.cos(a[4] - b[4]))) > tol
            or abs(math.atan2(math.sin(a[5] - b[5]), math.cos(a[5] - b[5]))) > tol
        )

    # ------------------------------------------------------------------
    # Subscription callbacks
    # ------------------------------------------------------------------

    def _on_raw_dynamic_poses(self, msg: TFMessage) -> None:
        now = time.monotonic()
        if now - self._last_gt_pub_mono < 0.024:
            return
        tiago_tf: Optional[TransformStamped] = None
        transforms = msg.transforms
        for t in transforms:
            if t.child_frame_id == 'tiago1':
                tiago_tf = t
                break
        if tiago_tf is None:
            # Gazebo Harmonic Pose_V->TFMessage leaves child_frame_id empty.
            # The 5 spawned robots (4 fixed-base arms + tiago1) occupy a 5-slot
            # contiguous block in any ros_gz_sim create arrival permutation,
            # followed immediately by local link poses (|x| < 1.0).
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
                            break
                elif hi - lo == 3:
                    if hi + 1 < len(transforms) and transforms[hi + 1].transform.translation.x < -5.0:
                        tiago_tf = transforms[hi + 1]
                    elif lo - 1 >= 0 and transforms[lo - 1].transform.translation.x < -5.0:
                        tiago_tf = transforms[lo - 1]
        if tiago_tf is None:
            return

        self._last_gt_pub_mono = now
        p = tiago_tf.transform.translation
        q = tiago_tf.transform.rotation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        with self._lock:
            self._has_gt_tiago_pose = True
            self._engine.update_tiago_pose(float(p.x), float(p.y), float(p.z), yaw)

        tagged = TransformStamped()
        tagged.header = tiago_tf.header
        if not tagged.header.frame_id:
            tagged.header.frame_id = 'world'
        tagged.child_frame_id = 'tiago1'
        tagged.transform = tiago_tf.transform
        self._dyn_poses_pub.publish(TFMessage(transforms=[tagged]))

    def _on_tiago_pose(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        with self._lock:
            if not self._has_gt_tiago_pose:
                self._engine.update_tiago_pose(p.x, p.y, p.z, yaw)

    def _on_poste_a_joints(self, msg: JointState) -> None:
        with self._lock:
            self._engine.update_poste_a_joints(msg.name, msg.position)

    def _on_poste_b_joints(self, msg: JointState) -> None:
        with self._lock:
            self._engine.update_poste_b_joints(msg.name, msg.position)

    def _on_staubli_joints(self, msg: JointState) -> None:
        with self._lock:
            self._engine.update_staubli_joints(msg.name, msg.position)

    def _on_tiago_joints(self, msg: JointState) -> None:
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
    # Service callback
    # ------------------------------------------------------------------

    def _on_manage(
        self,
        request: AttachWorkpiece.Request,
        response: AttachWorkpiece.Response,
    ) -> AttachWorkpiece.Response:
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

        response.success = success
        response.message = message
        response.state = self._record_to_msg(rec)

        self._sync_gazebo_and_publish(force_states_json=True)
        self.get_logger().info(f'Workpiece manage: {message}')
        return response

    # ------------------------------------------------------------------
    # Periodic 30 Hz Gazebo 6-DOF visual sync & state publishing
    # ------------------------------------------------------------------

    def _dispatch_set_pose6d(self, entity_name: str, pose6d: Pose6D) -> None:
        now_mono = time.monotonic()
        inflight_ts = self._in_flight_since.get(entity_name)
        if inflight_ts is not None and (now_mono - inflight_ts) < self._in_flight_timeout_sec:
            return
        if not self._set_pose_client.service_is_ready():
            return

        x, y, z, roll, pitch, yaw = pose6d
        qx, qy, qz, qw = quaternion_from_rpy(roll, pitch, yaw)

        req = SetEntityPose.Request()
        req.entity.name = entity_name
        req.entity.type = Entity.MODEL
        req.pose.position.x = float(x)
        req.pose.position.y = float(y)
        req.pose.position.z = float(z)
        req.pose.orientation.x = qx
        req.pose.orientation.y = qy
        req.pose.orientation.z = qz
        req.pose.orientation.w = qw

        self._in_flight_since[entity_name] = now_mono
        future = self._set_pose_client.call_async(req)

        def _done(
            fut,
            name: str = entity_name,
            sent_ts: float = now_mono,
            sent_pose: Pose6D = pose6d,
        ) -> None:
            try:
                res = fut.result()
                if res is not None and bool(res.success):
                    self._confirmed_pose6d[name] = sent_pose
            except Exception:
                pass
            if self._in_flight_since.get(name) == sent_ts:
                self._in_flight_since.pop(name, None)

        future.add_done_callback(_done)

    def _sync_gazebo_and_publish(self, force_states_json: bool = False) -> None:
        self._tick_counter += 1
        emit_json = force_states_json or (self._tick_counter % 3 == 0)

        with self._lock:
            variant_poses = self._engine.compute_gazebo_variant_poses6d()
            active_rec = self._engine.refresh_active_pose()
            all_states = self._engine.get_all_states_list() if emit_json else None

        for entity_name, target_pose in variant_poses.items():
            confirmed = self._confirmed_pose6d.get(entity_name)
            if self._pose6d_changed(confirmed, target_pose):
                self._dispatch_set_pose6d(entity_name, target_pose)

        if emit_json and all_states is not None:
            states_msg = String()
            states_msg.data = json.dumps(all_states, ensure_ascii=False)
            self._states_pub.publish(states_msg)

        self._active_state_pub.publish(self._record_to_msg(active_rec))

    def _on_update_timer(self) -> None:
        self._sync_gazebo_and_publish(force_states_json=False)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = WorkpieceTwinManagerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
