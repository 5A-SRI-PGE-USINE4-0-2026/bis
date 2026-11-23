#!/usr/bin/env python3
"""Lot 4 — ROS 2 Jazzy Montrac Intralogistics Sequencer Node.

Orchestrates calibrated Room 315 Left and Right Montrac kinematic shuttles
together with the inter-cell transfer bridge carriage (``usine40_transfer_carriage``)
via the ``/usine40/montrac/convey`` action server.
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import threading
import time
from typing import Any

from geometry_msgs.msg import PoseStamped
from mfja_rail_interfaces.msg import (
    NamedState,
    ShuttleCommand,
    ShuttleState,
    StopperCommand,
    SwitchCommand,
)
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from usine40_interfaces.action import ConveyPart
from usine40_interfaces.msg import SafetyStatus, StationStatus
from usine40_interfaces.srv import AttachWorkpiece, AuthorizeAction

from usine40_montrac.bridge_kinematics import (
    DEFAULT_BRIDGE_END,
    DEFAULT_BRIDGE_START,
    DEFAULT_SLOTS,
    Pose3D,
    RouteStep,
    clamp_speed,
    detect_nearest_slot,
    evaluate_safety_gate,
    is_shuttle_at_slot,
    plan_montrac_route,
    sample_bridge_trajectory,
    validate_route,
    yaw_to_quaternion,
)


@dataclass
class _ShuttleSnapshot:
    """Thread-safe snapshot of the most recent ShuttleState message."""

    name: str
    mode: str
    current_segment: str
    s: float
    x: float
    y: float
    z: float
    yaw: float
    speed: float
    reached_target_slot: str
    seq: int
    received_monotonic: float


class MontracSequencerNode(Node):
    """Action server sequencing Montrac Left/Right rails and the Inter-Cell Transfer Bridge."""

    def __init__(self) -> None:
        super().__init__('montrac_sequencer_node')
        self._cb_group = ReentrantCallbackGroup()
        self._state_lock = threading.Lock()
        self._goal_lock = threading.Lock()
        self._active_goal = False

        self._declare_parameters()
        self._load_parameters()

        # Live runtime state protected by _state_lock
        self._shuttle_states: dict[str, dict[str, _ShuttleSnapshot]] = {
            'left': {},
            'right': {},
        }
        self._shuttle_world_poses: dict[str, tuple[float, float, float]] = {}
        self._state_seq: int = 0
        self._estop_active: bool = False
        self._montrac_interlock_clear: bool = True
        self._safety_status_received: bool = False
        self._bridge_pose: Pose3D = Pose3D(
            x=self._bridge_start[0],
            y=self._bridge_start[1],
            z=self._bridge_start[2],
            yaw=self._bridge_yaw,
        )

        # Station status state
        self._station_state: str = 'IDLE'
        self._current_action: str = ''
        self._current_part_id: str = ''
        self._current_progress: float = 0.0
        self._status_detail: str = 'Montrac sequencer ready'

        # Rail publishers (Left & Right)
        self._shuttle_cmd_pubs = {
            'left': self.create_publisher(
                ShuttleCommand,
                f'{self._left_ns}/shuttles/command',
                10,
                callback_group=self._cb_group,
            ),
            'right': self.create_publisher(
                ShuttleCommand,
                f'{self._right_ns}/shuttles/command',
                10,
                callback_group=self._cb_group,
            ),
        }
        self._switch_cmd_pubs = {
            'left': self.create_publisher(
                SwitchCommand,
                f'{self._left_ns}/switches/command',
                10,
                callback_group=self._cb_group,
            ),
            'right': self.create_publisher(
                SwitchCommand,
                f'{self._right_ns}/switches/command',
                10,
                callback_group=self._cb_group,
            ),
        }
        self._stopper_cmd_pubs = {
            'left': self.create_publisher(
                StopperCommand,
                f'{self._left_ns}/stoppers/command',
                10,
                callback_group=self._cb_group,
            ),
            'right': self.create_publisher(
                StopperCommand,
                f'{self._right_ns}/stoppers/command',
                10,
                callback_group=self._cb_group,
            ),
        }

        # Usine 4.0 status & telemetry publishers
        self._bridge_pose_pub = self.create_publisher(
            PoseStamped,
            '/usine40/montrac/bridge_pose',
            10,
            callback_group=self._cb_group,
        )
        self._montrac_status_pub = self.create_publisher(
            StationStatus,
            '/usine40/montrac/status',
            10,
            callback_group=self._cb_group,
        )
        self._global_status_pub = self.create_publisher(
            StationStatus,
            '/usine40/stations/status',
            10,
            callback_group=self._cb_group,
        )

        # Subscriptions
        self._left_state_sub = self.create_subscription(
            ShuttleState,
            f'{self._left_ns}/shuttles/state',
            lambda msg: self._on_shuttle_state('left', msg),
            20,
            callback_group=self._cb_group,
        )
        self._right_state_sub = self.create_subscription(
            ShuttleState,
            f'{self._right_ns}/shuttles/state',
            lambda msg: self._on_shuttle_state('right', msg),
            20,
            callback_group=self._cb_group,
        )
        self._left_pose_sub = self.create_subscription(
            PoseStamped,
            f'{self._left_ns}/shuttles/pose_cmd',
            lambda msg: self._on_shuttle_world_pose('left', msg),
            20,
            callback_group=self._cb_group,
        )
        self._right_pose_sub = self.create_subscription(
            PoseStamped,
            f'{self._right_ns}/shuttles/pose_cmd',
            lambda msg: self._on_shuttle_world_pose('right', msg),
            20,
            callback_group=self._cb_group,
        )
        self._safety_sub = self.create_subscription(
            SafetyStatus,
            '/usine40/safety/status',
            self._on_safety_status,
            10,
            callback_group=self._cb_group,
        )

        # Service clients
        self._authorize_client = self.create_client(
            AuthorizeAction,
            '/usine40/safety/authorize',
            callback_group=self._cb_group,
        )
        self._workpiece_client = self.create_client(
            AttachWorkpiece,
            '/usine40/workpieces/manage',
            callback_group=self._cb_group,
        )
        self._set_pose_service_name = f'/world/{self._world_name}/set_pose'
        self._set_pose_client = self.create_client(
            SetEntityPose,
            self._set_pose_service_name,
            callback_group=self._cb_group,
        )

        # Action server
        self._action_server = ActionServer(
            self,
            ConveyPart,
            '/usine40/montrac/convey',
            execute_callback=self._execute_convey,
            goal_callback=self._on_goal_request,
            cancel_callback=self._on_cancel_request,
            callback_group=self._cb_group,
        )

        # Periodic status & bridge pose heartbeat timer
        status_period = 1.0 / max(0.5, self._status_publish_rate_hz)
        self._status_timer = self.create_timer(
            status_period,
            self._publish_periodic_telemetry,
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            f'MontracSequencerNode ready (world={self._world_name}, '
            f'left={self._left_shuttle_name}, right={self._right_shuttle_name}, '
            f'bridge={self._transfer_carriage_entity})'
        )

    # ------------------------------------------------------------------
    # Parameter declaration & loading
    # ------------------------------------------------------------------
    def _declare_parameters(self) -> None:
        self.declare_parameter('world_name', 'usine40_room315')
        self.declare_parameter('world_frame_id', 'world')
        self.declare_parameter('left_rail_namespace', '/room_315/rails/left')
        self.declare_parameter('right_rail_namespace', '/room_315/rails/right')
        self.declare_parameter('left_shuttle_name', 'room315_left_shuttle_1')
        self.declare_parameter('right_shuttle_name', 'room315_right_shuttle_1')
        self.declare_parameter('transfer_carriage_entity', 'usine40_transfer_carriage')
        self.declare_parameter('left_shuttle_holder', 'left_shuttle_1')
        self.declare_parameter('transfer_carriage_holder', 'transfer_carriage')
        self.declare_parameter('right_shuttle_holder', 'right_shuttle_1')

        self.declare_parameter('bridge_start_xyz', list(DEFAULT_BRIDGE_START))
        self.declare_parameter('bridge_end_xyz', list(DEFAULT_BRIDGE_END))
        self.declare_parameter('bridge_yaw', math.pi)
        self.declare_parameter('bridge_speed_mps', 0.60)
        self.declare_parameter('bridge_accel_mps2', 0.80)
        self.declare_parameter('bridge_rate_hz', 20.0)

        self.declare_parameter('default_shuttle_speed_mps', 0.45)
        self.declare_parameter('min_shuttle_speed_mps', 0.10)
        self.declare_parameter('max_shuttle_speed_mps', 0.85)

        self.declare_parameter('shuttle_move_timeout_sec', 40.0)
        self.declare_parameter('switch_prep_delay_sec', 0.35)
        self.declare_parameter('service_timeout_sec', 5.0)
        self.declare_parameter('slot_arrival_radius_m', 0.14)
        self.declare_parameter('min_command_grace_sec', 0.20)
        self.declare_parameter('status_publish_rate_hz', 2.0)
        self.declare_parameter('require_safety_authorize', True)

        for rail_side, slots in DEFAULT_SLOTS.items():
            for slot_name, coords in slots.items():
                self.declare_parameter(f'slots.{rail_side}.{slot_name}', list(coords))

    def _load_parameters(self) -> None:
        self._world_name = str(self.get_parameter('world_name').value).strip()
        self._world_frame_id = str(self.get_parameter('world_frame_id').value).strip()
        self._left_ns = str(self.get_parameter('left_rail_namespace').value).rstrip('/')
        self._right_ns = str(self.get_parameter('right_rail_namespace').value).rstrip('/')
        self._left_shuttle_name = str(self.get_parameter('left_shuttle_name').value).strip()
        self._right_shuttle_name = str(self.get_parameter('right_shuttle_name').value).strip()
        self._shuttle_names = {
            'left': self._left_shuttle_name,
            'right': self._right_shuttle_name,
        }
        self._transfer_carriage_entity = str(
            self.get_parameter('transfer_carriage_entity').value
        ).strip()
        self._left_holder = str(self.get_parameter('left_shuttle_holder').value).strip()
        self._bridge_holder = str(
            self.get_parameter('transfer_carriage_holder').value
        ).strip()
        self._right_holder = str(self.get_parameter('right_shuttle_holder').value).strip()

        start_raw = self.get_parameter('bridge_start_xyz').value
        end_raw = self.get_parameter('bridge_end_xyz').value
        self._bridge_start = (float(start_raw[0]), float(start_raw[1]), float(start_raw[2]))
        self._bridge_end = (float(end_raw[0]), float(end_raw[1]), float(end_raw[2]))
        self._bridge_yaw = float(self.get_parameter('bridge_yaw').value)
        self._bridge_speed_mps = float(self.get_parameter('bridge_speed_mps').value)
        self._bridge_accel_mps2 = float(self.get_parameter('bridge_accel_mps2').value)
        self._bridge_rate_hz = float(self.get_parameter('bridge_rate_hz').value)

        self._default_shuttle_speed_mps = float(
            self.get_parameter('default_shuttle_speed_mps').value
        )
        self._min_shuttle_speed_mps = float(
            self.get_parameter('min_shuttle_speed_mps').value
        )
        self._max_shuttle_speed_mps = float(
            self.get_parameter('max_shuttle_speed_mps').value
        )

        self._shuttle_move_timeout_sec = float(
            self.get_parameter('shuttle_move_timeout_sec').value
        )
        self._switch_prep_delay_sec = float(
            self.get_parameter('switch_prep_delay_sec').value
        )
        self._service_timeout_sec = float(
            self.get_parameter('service_timeout_sec').value
        )
        self._slot_arrival_radius_m = float(
            self.get_parameter('slot_arrival_radius_m').value
        )
        self._min_command_grace_sec = float(
            self.get_parameter('min_command_grace_sec').value
        )
        self._status_publish_rate_hz = float(
            self.get_parameter('status_publish_rate_hz').value
        )
        self._require_safety_authorize = bool(
            self.get_parameter('require_safety_authorize').value
        )

        self._slots: dict[str, dict[str, tuple[float, float, float]]] = {
            'left': {},
            'right': {},
        }
        for rail_side, slots in DEFAULT_SLOTS.items():
            for slot_name in slots:
                vals = self.get_parameter(f'slots.{rail_side}.{slot_name}').value
                self._slots[rail_side][slot_name] = (
                    float(vals[0]),
                    float(vals[1]),
                    float(vals[2]),
                )

    # ------------------------------------------------------------------
    # Subscriptions & telemetry
    # ------------------------------------------------------------------
    def _on_shuttle_state(self, rail: str, msg: ShuttleState) -> None:
        now_mono = time.monotonic()
        with self._state_lock:
            self._state_seq += 1
            self._shuttle_states[rail][msg.name] = _ShuttleSnapshot(
                name=msg.name,
                mode=str(msg.mode),
                current_segment=str(msg.current_segment),
                s=float(msg.s),
                x=float(msg.x),
                y=float(msg.y),
                z=float(msg.z),
                yaw=float(msg.yaw),
                speed=float(msg.speed),
                reached_target_slot=str(msg.reached_target_slot),
                seq=self._state_seq,
                received_monotonic=now_mono,
            )

    def _on_shuttle_world_pose(self, rail: str, msg: PoseStamped) -> None:
        with self._state_lock:
            self._shuttle_world_poses[rail] = (
                float(msg.pose.position.x),
                float(msg.pose.position.y),
                float(msg.pose.position.z),
            )

    def _on_safety_status(self, msg: SafetyStatus) -> None:
        trigger_stop = False
        with self._state_lock:
            was_estop = self._estop_active
            self._estop_active = bool(msg.estop_active)
            self._montrac_interlock_clear = bool(msg.montrac_interlock_clear)
            self._safety_status_received = True
            if self._estop_active and not was_estop:
                trigger_stop = True
                self._station_state = 'ESTOP'
                self._status_detail = msg.active_veto_reason or 'Global E-Stop active'
            elif not self._estop_active and was_estop and not self._active_goal:
                self._station_state = 'IDLE'
                self._status_detail = 'E-Stop cleared; Montrac ready'

        if trigger_stop:
            self.get_logger().error('E-Stop detected on /usine40/safety/status -> halting BOTH rails!')
            self._halt_all_rails()
            self._publish_station_status()

    def _set_station_status(
        self,
        state: str,
        *,
        action: str | None = None,
        part_id: str | None = None,
        progress: float | None = None,
        detail: str | None = None,
    ) -> None:
        with self._state_lock:
            self._station_state = state
            if action is not None:
                self._current_action = action
            if part_id is not None:
                self._current_part_id = part_id
            if progress is not None:
                self._current_progress = max(0.0, min(1.0, float(progress)))
            if detail is not None:
                self._status_detail = detail
        self._publish_station_status()

    def _publish_station_status(self) -> None:
        with self._state_lock:
            msg = StationStatus()
            msg.stamp = self.get_clock().now().to_msg()
            msg.station_id = 'montrac'
            msg.state = self._station_state
            msg.current_action = self._current_action
            msg.current_part_id = self._current_part_id
            msg.progress = float(self._current_progress)
            msg.detail = self._status_detail
        self._montrac_status_pub.publish(msg)
        self._global_status_pub.publish(msg)

    def _publish_bridge_pose(self, pose: Pose3D) -> None:
        with self._state_lock:
            self._bridge_pose = pose
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._world_frame_id
        msg.pose.position.x = pose.x
        msg.pose.position.y = pose.y
        msg.pose.position.z = pose.z
        qx, qy, qz, qw = yaw_to_quaternion(pose.yaw)
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        self._bridge_pose_pub.publish(msg)

    def _publish_periodic_telemetry(self) -> None:
        self._publish_station_status()
        with self._state_lock:
            pose = self._bridge_pose
        self._publish_bridge_pose(pose)

    # ------------------------------------------------------------------
    # Low-level rail & Gazebo helpers
    # ------------------------------------------------------------------
    def _halt_rail(self, rail: str, shuttle_name: str = 'ALL') -> None:
        cmd = ShuttleCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.name = shuttle_name
        cmd.command = 'OFF'
        cmd.start_slot = ''
        cmd.speed = 0.0
        cmd.target_slot = ''
        self._shuttle_cmd_pubs[rail].publish(cmd)

    def _halt_all_rails(self) -> None:
        for rail in ('left', 'right'):
            self._halt_rail(rail, shuttle_name='ALL')
            self._halt_rail(rail, shuttle_name=self._shuttle_names[rail])

    def _prepare_rail_exterior_open(self, rail: str) -> None:
        """Set all switches on ``rail`` to EXTERIOR and open all stoppers (``0``)."""
        sw_cmd = SwitchCommand()
        sw_cmd.header.stamp = self.get_clock().now().to_msg()
        sw_state = NamedState()
        sw_state.name = 'ALL'
        sw_state.state = 'EXTERIOR'
        sw_cmd.switches = [sw_state]
        self._switch_cmd_pubs[rail].publish(sw_cmd)

        st_cmd = StopperCommand()
        st_cmd.header.stamp = self.get_clock().now().to_msg()
        st_state = NamedState()
        st_state.name = 'ALL'
        st_state.state = '0'
        st_cmd.stoppers = [st_state]
        self._stopper_cmd_pubs[rail].publish(st_cmd)

    def _send_shuttle_to_slot(
        self,
        rail: str,
        target_slot: str,
        speed_mps: float,
    ) -> int:
        """Publish a closed-loop ShuttleCommand ON with ``target_slot`` and return seq."""
        with self._state_lock:
            seq_at_cmd = self._state_seq

        cmd = ShuttleCommand()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.name = self._shuttle_names[rail]
        cmd.command = 'ON'
        cmd.start_slot = ''
        cmd.speed = float(speed_mps)
        cmd.target_slot = str(target_slot)
        self._shuttle_cmd_pubs[rail].publish(cmd)
        return seq_at_cmd

    def _current_slot_for_rail(self, rail: str) -> str:
        shuttle_name = self._shuttle_names[rail]
        with self._state_lock:
            snap = self._shuttle_states[rail].get(shuttle_name)
            world_pose = self._shuttle_world_poses.get(rail)
        if world_pose is not None:
            wx, wy, _ = world_pose
            return detect_nearest_slot(
                wx,
                wy,
                self._slots[rail],
                radius_m=max(self._slot_arrival_radius_m, 0.18),
            )
        if snap is None:
            return ''
        return detect_nearest_slot(
            snap.x,
            snap.y,
            self._slots[rail],
            radius_m=max(self._slot_arrival_radius_m, 0.18),
        )

    def _call_service_sync(
        self,
        client: Any,
        request: Any,
        timeout_sec: float,
        service_label: str,
    ) -> Any | None:
        """Deadlock-free synchronous service call compatible with MultiThreadedExecutor."""
        if not client.wait_for_service(timeout_sec=min(timeout_sec, 2.0)):
            self.get_logger().warning(f'Service {service_label} not available within timeout.')
            return None
        future = client.call_async(request)
        done_event = threading.Event()
        future.add_done_callback(lambda _fut: done_event.set())
        if not done_event.wait(timeout=timeout_sec):
            self.get_logger().warning(
                f'Service {service_label} timed out after {timeout_sec:.1f}s.'
            )
            return None
        try:
            return future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Service {service_label} call failed: {exc}')
            return None

    def _authorize_route(self, route: str, part_id: str) -> tuple[bool, str]:
        with self._state_lock:
            estop = self._estop_active
            interlock_clear = self._montrac_interlock_clear

        if not self._require_safety_authorize:
            decision = evaluate_safety_gate(
                estop_active=estop,
                montrac_interlock_clear=interlock_clear,
                authorize_granted=True,
            )
            return decision.allowed, decision.reason

        req = AuthorizeAction.Request()
        req.requester = 'montrac'
        req.action_type = f'CONVEY_{route}'
        req.target_zone = 'montrac'
        req.part_id = str(part_id or '')
        req.payload_json = json.dumps({'route': route, 'part_id': part_id})

        resp = self._call_service_sync(
            self._authorize_client,
            req,
            self._service_timeout_sec,
            '/usine40/safety/authorize',
        )
        if resp is None:
            decision = evaluate_safety_gate(
                estop_active=estop,
                montrac_interlock_clear=interlock_clear,
                authorize_granted=False,
                authorize_reason='Safety authorize service unavailable (fail-closed)',
            )
            return decision.allowed, decision.reason

        decision = evaluate_safety_gate(
            estop_active=self._is_estop_active(),
            montrac_interlock_clear=bool(resp.authorized),
            authorize_granted=bool(resp.authorized),
            authorize_reason=str(resp.reason),
        )
        return decision.allowed, decision.reason

    def _attach_workpiece(
        self,
        part_id: str,
        holder: str,
        stage: str,
    ) -> bool:
        if not part_id or not holder:
            return True
        req = AttachWorkpiece.Request()
        req.command = 'ATTACH'
        req.part_id = str(part_id)
        req.batch_id = ''
        req.holder = str(holder)
        req.stage = str(stage)
        req.quality_status = ''
        req.simulated_defect = False
        req.defect_type = ''

        resp = self._call_service_sync(
            self._workpiece_client,
            req,
            self._service_timeout_sec,
            '/usine40/workpieces/manage',
        )
        if resp is None:
            self.get_logger().warning(
                f'Workpiece ATTACH({part_id} -> {holder}, stage={stage}) did not get response.'
            )
            return False
        if not resp.success:
            self.get_logger().warning(
                f'Workpiece ATTACH({part_id} -> {holder}) returned failure: {resp.message}'
            )
            return False
        return True

    def _set_bridge_entity_pose(self, pose: Pose3D, *, wait: bool = False) -> None:
        self._publish_bridge_pose(pose)
        if not self._set_pose_client.service_is_ready():
            return
        req = SetEntityPose.Request()
        req.entity.name = self._transfer_carriage_entity
        req.entity.type = Entity.MODEL
        req.pose.position.x = pose.x
        req.pose.position.y = pose.y
        req.pose.position.z = pose.z
        qx, qy, qz, qw = yaw_to_quaternion(pose.yaw)
        req.pose.orientation.x = qx
        req.pose.orientation.y = qy
        req.pose.orientation.z = qz
        req.pose.orientation.w = qw

        if wait:
            self._call_service_sync(
                self._set_pose_client,
                req,
                min(self._service_timeout_sec, 1.5),
                self._set_pose_service_name,
            )
        else:
            self._set_pose_client.call_async(req)

    # ------------------------------------------------------------------
    # Action Server callbacks
    # ------------------------------------------------------------------
    def _on_goal_request(self, goal_request: ConveyPart.Goal) -> GoalResponse:
        try:
            validate_route(goal_request.route)
        except ValueError as exc:
            self.get_logger().warning(f'Rejecting ConveyPart goal: {exc}')
            return GoalResponse.REJECT

        with self._goal_lock:
            if self._active_goal:
                self.get_logger().warning(
                    'Rejecting ConveyPart goal: another Montrac route is already executing.'
                )
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel_request(self, _goal_handle: Any) -> CancelResponse:
        self.get_logger().info('Cancel requested for active ConveyPart goal; halting rails.')
        self._halt_all_rails()
        return CancelResponse.ACCEPT

    def _execute_convey(self, goal_handle: Any) -> ConveyPart.Result:
        with self._goal_lock:
            if self._active_goal:
                goal_handle.abort()
                res = ConveyPart.Result()
                res.success = False
                res.message = 'Montrac sequencer busy with another goal.'
                res.duration_sec = 0.0
                return res
            self._active_goal = True

        t_start = time.monotonic()
        goal: ConveyPart.Goal = goal_handle.request
        part_id = str(goal.part_id or '').strip()

        try:
            route = validate_route(goal.route)
            speed_mps = clamp_speed(
                goal.speed_mps,
                default_mps=self._default_shuttle_speed_mps,
                min_mps=self._min_shuttle_speed_mps,
                max_mps=self._max_shuttle_speed_mps,
            )

            # Fail-closed safety authorization check before moving anything.
            authorized, reason = self._authorize_route(route, part_id)
            if not authorized:
                self.get_logger().warning(f'ConveyPart({route}) denied: {reason}')
                self._set_station_status(
                    'ESTOP' if self._estop_active else 'VETOED',
                    action=route,
                    part_id=part_id,
                    progress=0.0,
                    detail=reason,
                )
                goal_handle.abort()
                return self._make_result(False, reason, t_start)

            plan = plan_montrac_route(
                route,
                left_current_slot=self._current_slot_for_rail('left'),
                right_current_slot=self._current_slot_for_rail('right'),
                part_id=part_id,
                left_shuttle_holder=self._left_holder,
                transfer_carriage_holder=self._bridge_holder,
                right_shuttle_holder=self._right_holder,
            )

            self._set_station_status(
                'BUSY',
                action=route,
                part_id=part_id,
                progress=0.0,
                detail=f'Starting Montrac route {route} ({len(plan.steps)} steps)',
            )

            # Prepare required rails (EXTERIOR switches & open stoppers).
            for rail in plan.required_rails:
                self._prepare_rail_exterior_open(rail)
            if plan.required_rails:
                ok_wait, abort_msg = self._sleep_monitored(
                    self._switch_prep_delay_sec, goal_handle
                )
                if not ok_wait:
                    return self._finish_aborted_or_canceled(goal_handle, abort_msg, t_start)

            total_steps = max(1, len(plan.steps))
            for idx, step in enumerate(plan.steps):
                base_progress = idx / total_steps
                step_span = 1.0 / total_steps

                ok_step, step_msg = self._execute_route_step(
                    step=step,
                    part_id=part_id,
                    speed_mps=speed_mps,
                    base_progress=base_progress,
                    step_span=step_span,
                    goal_handle=goal_handle,
                )
                if not ok_step:
                    return self._finish_aborted_or_canceled(goal_handle, step_msg, t_start)

            self._publish_feedback(goal_handle, 'complete', f'{route}_DONE', 1.0)
            self._set_station_status(
                'IDLE',
                action='',
                part_id='',
                progress=1.0,
                detail=f'Completed Montrac route {route}',
            )
            goal_handle.succeed()
            return self._make_result(
                True,
                f'Completed Montrac route {route} for part {part_id or "none"}.',
                t_start,
            )

        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Unexpected error in ConveyPart execution: {exc}')
            self._halt_all_rails()
            self._set_station_status(
                'ERROR',
                action=str(goal.route),
                part_id=part_id,
                detail=str(exc),
            )
            goal_handle.abort()
            return self._make_result(False, f'Internal error: {exc}', t_start)

        finally:
            with self._goal_lock:
                self._active_goal = False

    def _execute_route_step(
        self,
        *,
        step: RouteStep,
        part_id: str,
        speed_mps: float,
        base_progress: float,
        step_span: float,
        goal_handle: Any,
    ) -> tuple[bool, str]:
        if step.step_type == 'bridge_transfer':
            return self._execute_bridge_step(
                step=step,
                part_id=part_id,
                base_progress=base_progress,
                step_span=step_span,
                goal_handle=goal_handle,
            )

        if step.step_type == 'shuttle_move':
            return self._execute_shuttle_step(
                step=step,
                part_id=part_id,
                speed_mps=speed_mps,
                base_progress=base_progress,
                step_span=step_span,
                goal_handle=goal_handle,
            )

        return (False, f'Unsupported route step type: {step.step_type}')

    def _execute_shuttle_step(
        self,
        *,
        step: RouteStep,
        part_id: str,
        speed_mps: float,
        base_progress: float,
        step_span: float,
        goal_handle: Any,
    ) -> tuple[bool, str]:
        rail = step.rail
        shuttle_name = self._shuttle_names[rail]
        target_slot = step.target_slot
        slot_xyz = self._slots[rail].get(target_slot)

        if step.attach_holder and part_id:
            self._attach_workpiece(part_id, step.attach_holder, step.attach_stage)

        self._publish_feedback(goal_handle, rail, step.segment_label, base_progress)
        self._set_station_status(
            'BUSY',
            progress=base_progress,
            detail=f'{shuttle_name} -> {target_slot} ({step.segment_label})',
        )

        seq_at_cmd = self._send_shuttle_to_slot(rail, target_slot, speed_mps)
        step_start = time.monotonic()
        saw_motion = False

        while True:
            if self._is_estop_active():
                self._halt_all_rails()
                return (False, 'Aborted due to global E-Stop during shuttle motion.')

            if goal_handle.is_cancel_requested:
                self._halt_all_rails()
                return (False, 'CANCELED')

            elapsed = time.monotonic() - step_start
            if elapsed > self._shuttle_move_timeout_sec:
                self._halt_rail(rail, shuttle_name=shuttle_name)
                return (
                    False,
                    f'Timeout ({self._shuttle_move_timeout_sec:.1f}s) waiting for '
                    f'{shuttle_name} on {rail} rail to reach {target_slot}.',
                )

            with self._state_lock:
                snap = self._shuttle_states[rail].get(shuttle_name)
                world_pose = self._shuttle_world_poses.get(rail)

            if snap is not None and snap.seq > seq_at_cmd:
                mode_upper = snap.mode.strip().upper()
                if mode_upper == 'FALLING':
                    self._halt_all_rails()
                    return (
                        False,
                        f'Shuttle {shuttle_name} entered FALLING state on segment '
                        f'{snap.current_segment}.',
                    )
                if mode_upper == 'MOVING':
                    saw_motion = True

                # Avoid false arrival on stale DISABLED state before the shuttle node
                # processes our new ON+target_slot command.
                fresh_enough = saw_motion or (
                    elapsed >= self._min_command_grace_sec
                    and (snap.seq - seq_at_cmd) >= 2
                )
                state_x = world_pose[0] if world_pose is not None else snap.x
                state_y = world_pose[1] if world_pose is not None else snap.y
                if fresh_enough and is_shuttle_at_slot(
                    state_x=state_x,
                    state_y=state_y,
                    reached_target_slot=snap.reached_target_slot,
                    mode=snap.mode,
                    target_slot=target_slot,
                    slot_xyz=slot_xyz,
                    radius_m=self._slot_arrival_radius_m,
                    require_stopped=True,
                ):
                    break

                # Smooth approximate progress feedback during travel.
                est_frac = min(0.95, elapsed / max(2.0, self._shuttle_move_timeout_sec * 0.25))
                if saw_motion:
                    self._publish_feedback(
                        goal_handle,
                        rail,
                        snap.current_segment or step.segment_label,
                        base_progress + step_span * est_frac,
                    )

            time.sleep(0.05)

        if step.complete_holder and part_id:
            self._attach_workpiece(part_id, step.complete_holder, step.complete_stage)

        self._publish_feedback(
            goal_handle, rail, step.segment_label, base_progress + step_span
        )
        return (True, 'OK')

    def _execute_bridge_step(
        self,
        *,
        step: RouteStep,
        part_id: str,
        base_progress: float,
        step_span: float,
        goal_handle: Any,
    ) -> tuple[bool, str]:
        if step.bridge_reverse:
            with self._state_lock:
                cur = self._bridge_pose
            start_xyz = (cur.x, cur.y, cur.z)
            end_xyz = self._bridge_start
        else:
            # Ensure carriage starts cleanly at bridge_start before loading workpiece.
            start_pose = Pose3D(
                x=self._bridge_start[0],
                y=self._bridge_start[1],
                z=self._bridge_start[2],
                yaw=self._bridge_yaw,
            )
            self._set_bridge_entity_pose(start_pose, wait=True)
            start_xyz = self._bridge_start
            end_xyz = self._bridge_end

        if step.attach_holder and part_id:
            self._attach_workpiece(part_id, step.attach_holder, step.attach_stage)

        samples = sample_bridge_trajectory(
            start=start_xyz,
            end=end_xyz,
            speed_mps=self._bridge_speed_mps,
            accel_mps2=self._bridge_accel_mps2,
            rate_hz=self._bridge_rate_hz,
            yaw=self._bridge_yaw,
        )

        self._set_station_status(
            'BUSY',
            progress=base_progress,
            detail=f'Inter-cell transfer bridge ({step.segment_label})',
        )

        t0 = time.monotonic()
        for idx, sample in enumerate(samples):
            while True:
                if self._is_estop_active():
                    self._halt_all_rails()
                    return (False, 'Aborted due to global E-Stop during bridge transfer.')
                if goal_handle.is_cancel_requested:
                    self._halt_all_rails()
                    return (False, 'CANCELED')
                remaining = sample.time_sec - (time.monotonic() - t0)
                if remaining <= 0.0:
                    break
                time.sleep(min(remaining, 0.02))

            is_last = idx == len(samples) - 1
            self._set_bridge_entity_pose(sample.pose, wait=is_last)
            progress = base_progress + step_span * sample.progress
            self._publish_feedback(goal_handle, 'bridge', step.segment_label, progress)

        return (True, 'OK')

    def _sleep_monitored(self, duration_sec: float, goal_handle: Any) -> tuple[bool, str]:
        deadline = time.monotonic() + max(0.0, duration_sec)
        while time.monotonic() < deadline:
            if self._is_estop_active():
                self._halt_all_rails()
                return (False, 'Aborted due to global E-Stop.')
            if goal_handle.is_cancel_requested:
                self._halt_all_rails()
                return (False, 'CANCELED')
            time.sleep(0.02)
        return (True, 'OK')

    def _is_estop_active(self) -> bool:
        with self._state_lock:
            return self._estop_active

    def _publish_feedback(
        self,
        goal_handle: Any,
        rail: str,
        segment: str,
        progress: float,
    ) -> None:
        fb = ConveyPart.Feedback()
        fb.current_rail = str(rail)
        fb.current_segment = str(segment)
        fb.progress = float(max(0.0, min(1.0, progress)))
        goal_handle.publish_feedback(fb)

    def _finish_aborted_or_canceled(
        self,
        goal_handle: Any,
        message: str,
        t_start: float,
    ) -> ConveyPart.Result:
        if message == 'CANCELED' or goal_handle.is_cancel_requested:
            self._set_station_status(
                'IDLE',
                action='',
                part_id='',
                progress=0.0,
                detail='ConveyPart goal canceled',
            )
            goal_handle.canceled()
            return self._make_result(False, 'ConveyPart canceled by client.', t_start)

        new_state = 'ESTOP' if self._is_estop_active() else 'ERROR'
        self._set_station_status(
            new_state,
            action='',
            progress=0.0,
            detail=message,
        )
        goal_handle.abort()
        return self._make_result(False, message, t_start)

    @staticmethod
    def _make_result(success: bool, message: str, t_start: float) -> ConveyPart.Result:
        res = ConveyPart.Result()
        res.success = bool(success)
        res.message = str(message)
        res.duration_sec = float(max(0.0, time.monotonic() - t_start))
        return res


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = MontracSequencerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._halt_all_rails()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
