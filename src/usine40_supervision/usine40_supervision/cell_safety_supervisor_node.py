"""ROS 2 node wrapper for the fail-closed cell safety supervisor (Lot 1).

Serves:
  - /usine40/safety/authorize           (usine40_interfaces/srv/AuthorizeAction)
  - /usine40/safety/estop               (std_srvs/srv/SetBool)
  - /usine40/safety/set_human_presence  (std_srvs/srv/SetBool)

Subscribes:
  - /usine40/tiago/world_pose           (geometry_msgs/msg/PoseStamped)
  - /usine40/stations/status            (usine40_interfaces/msg/StationStatus)

Publishes:
  - /usine40/safety/status              (usine40_interfaces/msg/SafetyStatus, 5 Hz)
  - /usine40/safety/human_pose          (geometry_msgs/msg/PoseStamped, 5 Hz)
  - /room_315/rail_safety/emergency_stop (std_msgs/msg/Bool)
  - /tiago1/cmd_vel                     (geometry_msgs/msg/Twist, zero-twist on E-Stop/ISO stop)
"""

from __future__ import annotations

import threading
from typing import Optional

from geometry_msgs.msg import PoseStamped, Twist
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from usine40_interfaces.msg import SafetyStatus, StationStatus
from usine40_interfaces.srv import AuthorizeAction

from .safety_logic import CellSafetyEngine, Pose4D
from .workpiece_twin_logic import quaternion_from_yaw, yaw_from_quaternion


class CellSafetySupervisorNode(Node):
    """Fail-closed safety gate, ISO/TS 15066 monitor, and E-Stop cascade node."""

    def __init__(self) -> None:
        super().__init__('cell_safety_supervisor_node')
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.RLock()

        # Parameter declarations (all overridable from supervision_params.yaml)
        self.declare_parameter('world_name', 'usine40_room315')
        self.declare_parameter('status_publish_rate_hz', 5.0)
        self.declare_parameter('human_slow_radius_m', 2.2)
        self.declare_parameter('human_stop_radius_m', 1.1)
        self.declare_parameter('human_slow_speed_scale', 0.35)
        self.declare_parameter('human_entity_name', 'usine40_human_operator')
        self.declare_parameter('human_parked_pose', [-12.80, 2.00, 0.0, -1.5708])
        self.declare_parameter('human_collab_pose', [-12.80, -1.60, 0.0, -1.5708])
        self.declare_parameter('tiago_initial_pose', [-12.80, -1.20, 0.0, -1.5708])
        self.declare_parameter('rail_estop_topic', '/room_315/rail_safety/emergency_stop')
        self.declare_parameter('tiago_cmd_vel_topic', '/tiago1/cmd_vel')
        self.declare_parameter('tiago_world_pose_topic', '/usine40/tiago/world_pose')
        self.declare_parameter('stations_status_topic', '/usine40/stations/status')
        self.declare_parameter('set_pose_timeout_sec', 1.0)

        self._world_name = str(self.get_parameter('world_name').value)
        status_rate = max(1.0, float(self.get_parameter('status_publish_rate_hz').value))
        self._human_entity_name = str(self.get_parameter('human_entity_name').value)
        self._set_pose_timeout = float(self.get_parameter('set_pose_timeout_sec').value)

        self._engine = CellSafetyEngine(
            human_slow_radius_m=float(self.get_parameter('human_slow_radius_m').value),
            human_stop_radius_m=float(self.get_parameter('human_stop_radius_m').value),
            human_slow_speed_scale=float(self.get_parameter('human_slow_speed_scale').value),
            human_parked_pose=list(self.get_parameter('human_parked_pose').value),
            human_collab_pose=list(self.get_parameter('human_collab_pose').value),
            tiago_initial_pose=list(self.get_parameter('tiago_initial_pose').value),
        )

        # Publishers
        self._status_pub = self.create_publisher(SafetyStatus, '/usine40/safety/status', 10)
        self._human_pose_pub = self.create_publisher(PoseStamped, '/usine40/safety/human_pose', 10)
        self._rail_estop_pub = self.create_publisher(
            Bool, str(self.get_parameter('rail_estop_topic').value), 10
        )
        self._tiago_cmd_vel_pub = self.create_publisher(
            Twist, str(self.get_parameter('tiago_cmd_vel_topic').value), 10
        )

        # Subscribers
        self.create_subscription(
            PoseStamped,
            str(self.get_parameter('tiago_world_pose_topic').value),
            self._on_tiago_pose,
            10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            StationStatus,
            str(self.get_parameter('stations_status_topic').value),
            self._on_station_status,
            20,
            callback_group=self._cb_group,
        )

        # Services
        self.create_service(
            AuthorizeAction,
            '/usine40/safety/authorize',
            self._on_authorize,
            callback_group=self._cb_group,
        )
        self.create_service(
            SetBool,
            '/usine40/safety/estop',
            self._on_estop,
            callback_group=self._cb_group,
        )
        self.create_service(
            SetBool,
            '/usine40/safety/set_human_presence',
            self._on_set_human_presence,
            callback_group=self._cb_group,
        )

        # Gazebo set_pose client for simulated human operator
        self._set_pose_client = self.create_client(
            SetEntityPose,
            f'/world/{self._world_name}/set_pose',
            callback_group=self._cb_group,
        )
        self._human_pose_future_pending = False

        # 5 Hz telemetry timer
        self.create_timer(1.0 / status_rate, self._on_publish_timer, callback_group=self._cb_group)
        self.get_logger().info(
            f'CellSafetySupervisorNode ready (world={self._world_name}, '
            f'ISO/TS 15066 stop={self._engine.human_stop_radius_m:.2f}m / '
            f'slow={self._engine.human_slow_radius_m:.2f}m)'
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

    def _on_station_status(self, msg: StationStatus) -> None:
        with self._lock:
            before = set(self._engine._locks.keys())
            self._engine.update_station_status(
                station_id=msg.station_id,
                state=msg.state,
                current_action=msg.current_action,
                current_part_id=msg.current_part_id,
            )
            changed = set(self._engine._locks.keys()) != before
        if changed:
            self._publish_safety_messages()

    # ------------------------------------------------------------------
    # Service callbacks
    # ------------------------------------------------------------------

    def _on_authorize(
        self,
        request: AuthorizeAction.Request,
        response: AuthorizeAction.Response,
    ) -> AuthorizeAction.Response:
        with self._lock:
            decision = self._engine.authorize_action(
                requester=request.requester,
                action_type=request.action_type,
                target_zone=request.target_zone,
                part_id=request.part_id,
                payload_json=request.payload_json,
            )
        self._publish_safety_messages()
        response.authorized = decision.authorized
        response.reason = decision.reason
        response.token_id = decision.token_id
        if not decision.authorized:
            self.get_logger().warn(
                f'Safety VETO [{request.requester}] {request.action_type}@{request.target_zone}: '
                f'{decision.reason}'
            )
        return response

    def _on_estop(
        self,
        request: SetBool.Request,
        response: SetBool.Response,
    ) -> SetBool.Response:
        active = bool(request.data)
        with self._lock:
            self._engine.set_estop(active)

        # Cascade to Montrac rail safety supervisor
        self._rail_estop_pub.publish(Bool(data=active))

        # Immediately command zero velocity to TIAGo when E-Stop engages
        if active:
            self._tiago_cmd_vel_pub.publish(Twist())
            self.get_logger().error('GLOBAL E-STOP ACTIVATED — cascaded to Montrac rails and TIAGo')
            response.message = 'Global E-Stop ACTIVATED (fail-closed)'
        else:
            self.get_logger().info('Global E-Stop CLEARED — cell safety gate re-armed')
            response.message = 'Global E-Stop CLEARED'

        self._publish_safety_messages()
        response.success = True
        return response

    def _on_set_human_presence(
        self,
        request: SetBool.Request,
        response: SetBool.Response,
    ) -> SetBool.Response:
        present = bool(request.data)
        with self._lock:
            target_pose = self._engine.set_human_presence(present)
            snap = self._engine.get_status_snapshot()

        gz_dispatched = self._dispatch_human_gazebo_pose(target_pose)
        if snap.tiago_speed_scale <= 0.0:
            self._tiago_cmd_vel_pub.publish(Twist())

        self._publish_safety_messages()
        zone_label = 'COLLABORATIVE_ZONE' if present else 'PARKED'
        response.success = True
        response.message = (
            f'Human operator moved to {zone_label} pose=({target_pose[0]:.2f}, {target_pose[1]:.2f}); '
            f'dist={snap.human_distance_m:.2f}m, tiago_scale={snap.tiago_speed_scale:.2f}, '
            f'gazebo_sync={gz_dispatched}'
        )
        self.get_logger().info(response.message)
        return response

    # ------------------------------------------------------------------
    # Gazebo pose helper & periodic publishers
    # ------------------------------------------------------------------

    def _dispatch_human_gazebo_pose(self, pose: Pose4D) -> bool:
        if not self._set_pose_client.service_is_ready():
            self.get_logger().debug(
                f'Gazebo service /world/{self._world_name}/set_pose not ready; updated twin state only'
            )
            return False

        req = SetEntityPose.Request()
        req.entity.name = self._human_entity_name
        req.entity.type = Entity.MODEL
        req.pose.position.x = float(pose[0])
        req.pose.position.y = float(pose[1])
        req.pose.position.z = float(pose[2])
        qx, qy, qz, qw = quaternion_from_yaw(pose[3])
        req.pose.orientation.x = qx
        req.pose.orientation.y = qy
        req.pose.orientation.z = qz
        req.pose.orientation.w = qw

        future = self._set_pose_client.call_async(req)
        self._human_pose_future_pending = True

        def _on_done(fut) -> None:
            self._human_pose_future_pending = False
            try:
                res = fut.result()
                if res is not None and not res.success:
                    self.get_logger().warn(
                        f'Gazebo set_pose returned false for {self._human_entity_name}'
                    )
            except Exception as exc:
                self.get_logger().warn(f'Gazebo set_pose error for human operator: {exc}')

        future.add_done_callback(_on_done)
        return True

    def _publish_safety_messages(self) -> None:
        now = self.get_clock().now().to_msg()
        with self._lock:
            snap = self._engine.get_status_snapshot()

        status_msg = SafetyStatus()
        status_msg.stamp = now
        status_msg.estop_active = snap.estop_active
        status_msg.cell_ready = snap.cell_ready
        status_msg.human_in_collab_zone = snap.human_in_collab_zone
        status_msg.human_distance_m = float(snap.human_distance_m)
        status_msg.tiago_speed_scale = float(snap.tiago_speed_scale)
        status_msg.poste_a_interlock_clear = snap.poste_a_interlock_clear
        status_msg.poste_b_interlock_clear = snap.poste_b_interlock_clear
        status_msg.staubli_interlock_clear = snap.staubli_interlock_clear
        status_msg.montrac_interlock_clear = snap.montrac_interlock_clear
        status_msg.active_veto_reason = snap.active_veto_reason
        status_msg.active_locks = list(snap.active_locks)
        self._status_pub.publish(status_msg)

        human_msg = PoseStamped()
        human_msg.header.stamp = now
        human_msg.header.frame_id = 'world'
        human_msg.pose.position.x = float(snap.human_pose[0])
        human_msg.pose.position.y = float(snap.human_pose[1])
        human_msg.pose.position.z = float(snap.human_pose[2])
        qx, qy, qz, qw = quaternion_from_yaw(snap.human_pose[3])
        human_msg.pose.orientation.x = qx
        human_msg.pose.orientation.y = qy
        human_msg.pose.orientation.z = qz
        human_msg.pose.orientation.w = qw
        self._human_pose_pub.publish(human_msg)

        # Actively hold TIAGo stopped while global E-Stop or ISO/TS 15066 stop is triggered
        if snap.estop_active or snap.tiago_speed_scale <= 0.0:
            self._tiago_cmd_vel_pub.publish(Twist())

    def _on_publish_timer(self) -> None:
        self._publish_safety_messages()


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = CellSafetySupervisorNode()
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
