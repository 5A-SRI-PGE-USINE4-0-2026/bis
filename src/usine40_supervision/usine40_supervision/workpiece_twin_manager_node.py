"""ROS 2 node wrapper for the workpiece digital twin manager (Lot 1 + Lot 6).

Serves:
  - /usine40/workpieces/manage          (usine40_interfaces/srv/AttachWorkpiece)

Subscribes:
  - /usine40/tiago/world_pose           (geometry_msgs/msg/PoseStamped)
  - /room_315/rails/left/shuttles/state (mfja_rail_interfaces/msg/ShuttleState)
  - /room_315/rails/right/shuttles/state (mfja_rail_interfaces/msg/ShuttleState)
  - /usine40/montrac/bridge_pose        (geometry_msgs/msg/PoseStamped)

Publishes:
  - /usine40/workpieces/states          (std_msgs/msg/String, JSON array, 10 Hz)
  - /usine40/workpieces/active_state    (usine40_interfaces/msg/WorkpieceState, 10 Hz)

Calls:
  - /world/<world_name>/set_pose        (ros_gz_interfaces/srv/SetEntityPose)
"""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Dict, Optional

from geometry_msgs.msg import PoseStamped
from mfja_rail_interfaces.msg import ShuttleState
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import String
from usine40_interfaces.msg import WorkpieceState
from usine40_interfaces.srv import AttachWorkpiece

from .workpiece_twin_logic import (
    DEFAULT_ANCHORS,
    Pose4D,
    WorkpieceRecord,
    WorkpieceTwinEngine,
    quaternion_from_yaw,
    yaw_from_quaternion,
)


class WorkpieceTwinManagerNode(Node):
    """Synchronizes logical workpiece states with preloaded Gazebo visual variants."""

    def __init__(self) -> None:
        super().__init__('workpiece_twin_manager_node')
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.RLock()

        # Core parameters
        self.declare_parameter('world_name', 'usine40_room315')
        self.declare_parameter('update_rate_hz', 10.0)
        self.declare_parameter('hidden_z', -5.0)
        self.declare_parameter('defect_yaw_offset_rad', 0.45)
        self.declare_parameter('tiago_carry_offset', [0.38, 0.0, 0.88])
        self.declare_parameter('shuttle_z_offset', 0.06)
        self.declare_parameter('bridge_z_offset', 0.06)
        self.declare_parameter('variant_raw_model', 'usine40_part_raw')
        self.declare_parameter('variant_op1_ok_model', 'usine40_part_op1_ok')
        self.declare_parameter('variant_ok_model', 'usine40_part_ok')
        self.declare_parameter('variant_defect_model', 'usine40_part_defect')

        self.declare_parameter('tiago_world_pose_topic', '/usine40/tiago/world_pose')
        self.declare_parameter('left_shuttle_state_topic', '/room_315/rails/left/shuttles/state')
        self.declare_parameter('right_shuttle_state_topic', '/room_315/rails/right/shuttles/state')
        self.declare_parameter('left_shuttle_pose_topic', '/room_315/rails/left/shuttles/pose_cmd')
        self.declare_parameter('right_shuttle_pose_topic', '/room_315/rails/right/shuttles/pose_cmd')
        self.declare_parameter('montrac_bridge_pose_topic', '/usine40/montrac/bridge_pose')

        anchors: Dict[str, list[float]] = {}
        for anchor_name, default_pose in DEFAULT_ANCHORS.items():
            param_name = f'anchors.{anchor_name}'
            self.declare_parameter(param_name, list(default_pose))
            anchors[anchor_name] = list(self.get_parameter(param_name).value)

        variant_models = {
            'raw': str(self.get_parameter('variant_raw_model').value),
            'op1_ok': str(self.get_parameter('variant_op1_ok_model').value),
            'ok': str(self.get_parameter('variant_ok_model').value),
            'defect': str(self.get_parameter('variant_defect_model').value),
        }

        self._world_name = str(self.get_parameter('world_name').value)
        update_rate = max(1.0, float(self.get_parameter('update_rate_hz').value))

        self._engine = WorkpieceTwinEngine(
            anchors=anchors,
            variant_models=variant_models,
            hidden_z=float(self.get_parameter('hidden_z').value),
            defect_yaw_offset_rad=float(self.get_parameter('defect_yaw_offset_rad').value),
            tiago_carry_offset=list(self.get_parameter('tiago_carry_offset').value),
            shuttle_z_offset=float(self.get_parameter('shuttle_z_offset').value),
            bridge_z_offset=float(self.get_parameter('bridge_z_offset').value),
        )

        # Gazebo set_pose client + per-entity throttle/in-flight guard
        self._set_pose_client = self.create_client(
            SetEntityPose,
            f'/world/{self._world_name}/set_pose',
            callback_group=self._cb_group,
        )
        self._in_flight: Dict[str, bool] = {}
        self._last_sent_pose: Dict[str, Pose4D] = {}
        self._last_keepalive_ts: float = 0.0
        self._has_left_pose_cmd = False
        self._has_right_pose_cmd = False

        # Publishers
        self._states_pub = self.create_publisher(String, '/usine40/workpieces/states', 10)
        self._active_state_pub = self.create_publisher(
            WorkpieceState, '/usine40/workpieces/active_state', 10
        )

        # Subscriptions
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
            PoseStamped,
            str(self.get_parameter('montrac_bridge_pose_topic').value),
            self._on_bridge_pose,
            10,
            callback_group=self._cb_group,
        )

        # Management service
        self.create_service(
            AttachWorkpiece,
            '/usine40/workpieces/manage',
            self._on_manage,
            callback_group=self._cb_group,
        )

        # 10 Hz update timer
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
        msg.pose.position.x = float(rec.pose[0])
        msg.pose.position.y = float(rec.pose[1])
        msg.pose.position.z = float(rec.pose[2])
        qx, qy, qz, qw = quaternion_from_yaw(rec.pose[3])
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        return msg

    @staticmethod
    def _pose_changed(a: Optional[Pose4D], b: Pose4D, tol: float = 1e-3) -> bool:
        if a is None:
            return True
        return (
            abs(a[0] - b[0]) > tol
            or abs(a[1] - b[1]) > tol
            or abs(a[2] - b[2]) > tol
            or abs(math.atan2(math.sin(a[3] - b[3]), math.cos(a[3] - b[3]))) > tol
        )

    # ------------------------------------------------------------------
    # Subscription callbacks
    # ------------------------------------------------------------------

    def _on_tiago_pose(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        with self._lock:
            self._engine.update_tiago_pose(p.x, p.y, p.z, yaw)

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

    def _on_bridge_pose(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        with self._lock:
            self._engine.update_bridge_pose(p.x, p.y, p.z, yaw)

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
            # Force immediate Gazebo sync on any management mutation
            self._last_sent_pose.clear()

        response.success = success
        response.message = message
        response.state = self._record_to_msg(rec)

        self._sync_gazebo_and_publish(force_sync=True)
        self.get_logger().info(f'Workpiece manage: {message}')
        return response

    # ------------------------------------------------------------------
    # Periodic 10 Hz Gazebo visual sync & state publishing
    # ------------------------------------------------------------------

    def _dispatch_set_pose(self, entity_name: str, pose: Pose4D) -> None:
        if self._in_flight.get(entity_name, False):
            return
        if not self._set_pose_client.service_is_ready():
            return

        req = SetEntityPose.Request()
        req.entity.name = entity_name
        req.entity.type = Entity.MODEL
        req.pose.position.x = float(pose[0])
        req.pose.position.y = float(pose[1])
        req.pose.position.z = float(pose[2])
        qx, qy, qz, qw = quaternion_from_yaw(pose[3])
        req.pose.orientation.x = qx
        req.pose.orientation.y = qy
        req.pose.orientation.z = qz
        req.pose.orientation.w = qw

        self._in_flight[entity_name] = True
        self._last_sent_pose[entity_name] = pose
        future = self._set_pose_client.call_async(req)

        def _done(_fut, name: str = entity_name) -> None:
            self._in_flight[name] = False

        future.add_done_callback(_done)

    def _sync_gazebo_and_publish(self, force_sync: bool = False) -> None:
        now_mono = time.monotonic()
        keepalive_due = (now_mono - self._last_keepalive_ts) >= 1.0
        if keepalive_due or force_sync:
            self._last_keepalive_ts = now_mono

        with self._lock:
            variant_poses = self._engine.compute_gazebo_variant_poses()
            active_rec = self._engine.refresh_active_pose()
            all_states = self._engine.get_all_states_list()

        for entity_name, target_pose in variant_poses.items():
            last_pose = self._last_sent_pose.get(entity_name)
            if force_sync or keepalive_due or self._pose_changed(last_pose, target_pose):
                self._dispatch_set_pose(entity_name, target_pose)

        states_msg = String()
        states_msg.data = json.dumps(all_states, ensure_ascii=False)
        self._states_pub.publish(states_msg)
        self._active_state_pub.publish(self._record_to_msg(active_rec))

    def _on_update_timer(self) -> None:
        self._sync_gazebo_and_publish(force_sync=False)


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
