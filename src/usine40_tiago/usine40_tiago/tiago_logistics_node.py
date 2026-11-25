#!/usr/bin/env python3
"""Lot 5 — ROS 2 Jazzy TIAGo Autonomous Physical Mobile Logistics Node.

Provides the ``/usine40/tiago/transport`` action server orchestrating:
  - 100% ROS 2 ``Twist`` velocity control on ``/tiago1/cmd_vel`` (``DiffDrive``) with
    4 mm / 0.005 rad central-bay docking precision and bounded base acceleration.
  - 100% ROS 2 ``JointTrajectory`` control on ``/tiago1/joint_trajectory`` with
    closed-loop convergence verification on ``/tiago1/joint_states``.
  - True Gazebo Harmonic DART parallel-jaw grasping on ``/tiago1/gripper/position_command``
    with zero workpiece or robot ``SetEntityPose`` calls.
"""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Any, Sequence

from geometry_msgs.msg import Pose2D, PoseStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from usine40_interfaces.action import TiagoTransport
from usine40_interfaces.msg import SafetyStatus, StationStatus
from usine40_interfaces.srv import AttachWorkpiece, AuthorizeAction

from usine40_tiago.nav_controller import (
    DEFAULT_CARRY_OFFSET,
    DEFAULT_POSTURES,
    DEFAULT_SPAWN_POSE,
    DEFAULT_WAYPOINTS,
    GRIPPER_CLOSE_POS,
    GRIPPER_OPEN_POS,
    TIAGO_JOINT_NAMES,
    DiffDriveParams,
    MissionStep,
    clamp_tiago_posture,
    compute_corridor_path,
    compute_diff_drive_cmd,
    evaluate_posture_convergence,
    interpolate_posture_trajectory,
    odom_to_world,
    plan_transport_mission,
    quaternion_to_yaw,
    resolve_waypoint_name,
    slew_limit_cmd_vel,
    validate_mission,
    validate_tiago_posture,
    yaw_to_quaternion,
)


def _sec_to_ros_duration_fields(t_sec: float) -> tuple[int, int]:
    sec = int(math.floor(t_sec))
    nanosec = int(round((t_sec - sec) * 1_000_000_000))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    return (sec, nanosec)


class TiagoLogisticsNode(Node):
    """Autonomous mobile logistics controller for TIAGo in MFJA Room 315."""

    def __init__(self) -> None:
        super().__init__('tiago_logistics_node')
        self._cb_group = ReentrantCallbackGroup()
        self._state_lock = threading.Lock()
        self._goal_lock = threading.Lock()
        self._active_goal = False

        self._declare_parameters()
        self._load_parameters()

        # Live robot pose in world coordinates (initialized to spawn_pose until odom/GT arrives)
        self._world_x: float = self._spawn_x
        self._world_y: float = self._spawn_y
        self._world_z: float = self._spawn_z
        self._world_yaw: float = self._spawn_yaw
        self._odom_received: bool = False
        self._gt_pose_received: bool = False
        self._latest_joint_positions: dict[str, float] = {}
        self._last_commanded_posture: tuple[float, ...] = self._postures['stow']
        self._cmd_v_lin_prev: float = 0.0
        self._cmd_v_ang_prev: float = 0.0

        # Live ISO/TS 15066 safety status
        self._estop_active: bool = False
        self._human_in_collab_zone: bool = False
        self._human_distance_m: float = 10.0
        self._tiago_speed_scale: float = 1.0
        self._active_veto_reason: str = ''

        # Station status state
        self._station_state: str = 'IDLE'
        self._current_action: str = ''
        self._current_part_id: str = ''
        self._current_progress: float = 0.0
        self._status_detail: str = 'TIAGo physical logistics ready'

        # Publishers
        self._cmd_vel_pub = self.create_publisher(
            Twist,
            self._cmd_vel_topic,
            10,
            callback_group=self._cb_group,
        )
        self._joint_traj_pub = self.create_publisher(
            JointTrajectory,
            self._joint_trajectory_topic,
            10,
            callback_group=self._cb_group,
        )
        self._gripper_pub = self.create_publisher(
            Float64,
            self._gripper_topic,
            10,
            callback_group=self._cb_group,
        )
        self._world_pose_pub = self.create_publisher(
            PoseStamped,
            '/usine40/tiago/world_pose',
            20,
            callback_group=self._cb_group,
        )
        self._tiago_status_pub = self.create_publisher(
            StationStatus,
            '/usine40/tiago/status',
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
        self._odom_sub = self.create_subscription(
            Odometry,
            self._odom_topic,
            self._on_odom,
            30,
            callback_group=self._cb_group,
        )
        self._joint_states_sub = self.create_subscription(
            JointState,
            self._joint_states_topic,
            self._on_joint_states,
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
        self._dynamic_poses_sub = self.create_subscription(
            TFMessage,
            '/usine40/world/dynamic_poses',
            self._on_dynamic_poses,
            30,
            callback_group=self._cb_group,
        )

        # Service clients (purely safety authorization + logical workpiece metadata tracking)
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

        # Action server
        self._action_server = ActionServer(
            self,
            TiagoTransport,
            '/usine40/tiago/transport',
            execute_callback=self._execute_transport,
            goal_callback=self._on_goal_request,
            cancel_callback=self._on_cancel_request,
            callback_group=self._cb_group,
        )

        # 30 Hz world pose publisher & 2 Hz station status heartbeat
        pose_period = 1.0 / max(1.0, self._world_pose_rate_hz)
        self._world_pose_timer = self.create_timer(
            pose_period,
            self._publish_world_pose,
            callback_group=self._cb_group,
        )
        status_period = 1.0 / max(0.5, self._status_publish_rate_hz)
        self._status_timer = self.create_timer(
            status_period,
            self._publish_station_status,
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            f'TiagoLogisticsNode ready (spawn=({self._spawn_x:.2f}, {self._spawn_y:.2f}, '
            f'yaw={self._spawn_yaw:.3f}), cmd_vel={self._cmd_vel_topic}, '
            f'joint_traj={self._joint_trajectory_topic}, gripper={self._gripper_topic})'
        )

    # ------------------------------------------------------------------
    # Parameter declaration & loading
    # ------------------------------------------------------------------
    def _declare_parameters(self) -> None:
        self.declare_parameter('world_name', 'usine40_room315')
        self.declare_parameter('spawn_pose', list(DEFAULT_SPAWN_POSE))
        self.declare_parameter('world_frame_id', 'world')
        self.declare_parameter('carry_offset', list(DEFAULT_CARRY_OFFSET))
        self.declare_parameter('odom_topic', '/tiago1/odom')
        self.declare_parameter('cmd_vel_topic', '/tiago1/cmd_vel')
        self.declare_parameter('joint_trajectory_topic', '/tiago1/joint_trajectory')
        self.declare_parameter('joint_states_topic', '/tiago1/joint_states')
        self.declare_parameter('gripper_topic', '/tiago1/gripper/position_command')

        self.declare_parameter('gripper_open_pos', GRIPPER_OPEN_POS)
        self.declare_parameter('gripper_close_pos', GRIPPER_CLOSE_POS)
        self.declare_parameter('gripper_close_wait_sec', 0.45)
        self.declare_parameter('gripper_open_wait_sec', 0.40)

        self.declare_parameter('joint_prismatic_tol_m', 0.012)
        self.declare_parameter('joint_revolute_tol_rad', 0.035)
        self.declare_parameter('joint_converge_timeout_sec', 2.5)

        self.declare_parameter('world_pose_rate_hz', 30.0)
        self.declare_parameter('control_rate_hz', 30.0)
        self.declare_parameter('trajectory_rate_hz', 25.0)
        self.declare_parameter('status_publish_rate_hz', 2.0)
        self.declare_parameter('arm_motion_duration_sec', 1.0)
        self.declare_parameter('nav_timeout_sec', 180.0)
        self.declare_parameter('service_timeout_sec', 5.0)
        self.declare_parameter('require_safety_authorize', True)

        defaults = DiffDriveParams()
        self.declare_parameter('controller.max_linear_vel', defaults.max_linear_vel)
        self.declare_parameter('controller.max_angular_vel', defaults.max_angular_vel)
        self.declare_parameter('controller.min_linear_vel', defaults.min_linear_vel)
        self.declare_parameter('controller.min_angular_vel', defaults.min_angular_vel)
        self.declare_parameter('controller.max_linear_accel', defaults.max_linear_accel)
        self.declare_parameter('controller.max_angular_accel', defaults.max_angular_accel)
        self.declare_parameter('controller.k_linear', defaults.k_linear)
        self.declare_parameter('controller.k_angular', defaults.k_angular)
        self.declare_parameter('controller.k_yaw', defaults.k_yaw)
        self.declare_parameter('controller.pos_tol', defaults.pos_tol)
        self.declare_parameter('controller.yaw_tol', defaults.yaw_tol)
        self.declare_parameter('controller.dock_pos_tol', defaults.dock_pos_tol)
        self.declare_parameter('controller.dock_yaw_tol', defaults.dock_yaw_tol)
        self.declare_parameter(
            'controller.heading_align_threshold_rad',
            defaults.heading_align_threshold_rad,
        )

        for name, coords in DEFAULT_WAYPOINTS.items():
            self.declare_parameter(f'waypoints.{name}', list(coords))

        for name, joints in DEFAULT_POSTURES.items():
            self.declare_parameter(f'postures.{name}', list(joints))

    def _load_parameters(self) -> None:
        self._world_name = str(self.get_parameter('world_name').value).strip()
        spawn = self.get_parameter('spawn_pose').value
        self._spawn_x = float(spawn[0])
        self._spawn_y = float(spawn[1])
        self._spawn_z = float(spawn[2])
        self._spawn_yaw = float(spawn[3])
        self._world_frame_id = str(self.get_parameter('world_frame_id').value).strip()
        carry_off = self.get_parameter('carry_offset').value
        self._carry_offset = (
            float(carry_off[0]),
            float(carry_off[1]),
            float(carry_off[2]),
        )

        self._odom_topic = str(self.get_parameter('odom_topic').value).strip()
        self._cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value).strip()
        self._joint_trajectory_topic = str(
            self.get_parameter('joint_trajectory_topic').value
        ).strip()
        self._joint_states_topic = str(
            self.get_parameter('joint_states_topic').value
        ).strip()
        self._gripper_topic = str(self.get_parameter('gripper_topic').value).strip()

        self._gripper_open_pos = float(self.get_parameter('gripper_open_pos').value)
        self._gripper_close_pos = float(self.get_parameter('gripper_close_pos').value)
        self._gripper_close_wait_sec = float(
            self.get_parameter('gripper_close_wait_sec').value
        )
        self._gripper_open_wait_sec = float(
            self.get_parameter('gripper_open_wait_sec').value
        )

        self._joint_prismatic_tol_m = float(
            self.get_parameter('joint_prismatic_tol_m').value
        )
        self._joint_revolute_tol_rad = float(
            self.get_parameter('joint_revolute_tol_rad').value
        )
        self._joint_converge_timeout_sec = float(
            self.get_parameter('joint_converge_timeout_sec').value
        )

        self._world_pose_rate_hz = float(self.get_parameter('world_pose_rate_hz').value)
        self._control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        self._trajectory_rate_hz = float(self.get_parameter('trajectory_rate_hz').value)
        self._status_publish_rate_hz = float(
            self.get_parameter('status_publish_rate_hz').value
        )
        self._arm_motion_duration_sec = float(
            self.get_parameter('arm_motion_duration_sec').value
        )
        self._nav_timeout_sec = float(self.get_parameter('nav_timeout_sec').value)
        self._service_timeout_sec = float(
            self.get_parameter('service_timeout_sec').value
        )
        self._require_safety_authorize = bool(
            self.get_parameter('require_safety_authorize').value
        )

        self._ctrl_params = DiffDriveParams(
            max_linear_vel=float(self.get_parameter('controller.max_linear_vel').value),
            max_angular_vel=float(self.get_parameter('controller.max_angular_vel').value),
            min_linear_vel=float(self.get_parameter('controller.min_linear_vel').value),
            min_angular_vel=float(self.get_parameter('controller.min_angular_vel').value),
            max_linear_accel=float(self.get_parameter('controller.max_linear_accel').value),
            max_angular_accel=float(self.get_parameter('controller.max_angular_accel').value),
            k_linear=float(self.get_parameter('controller.k_linear').value),
            k_angular=float(self.get_parameter('controller.k_angular').value),
            k_yaw=float(self.get_parameter('controller.k_yaw').value),
            pos_tol=float(self.get_parameter('controller.pos_tol').value),
            yaw_tol=float(self.get_parameter('controller.yaw_tol').value),
            dock_pos_tol=float(self.get_parameter('controller.dock_pos_tol').value),
            dock_yaw_tol=float(self.get_parameter('controller.dock_yaw_tol').value),
            heading_align_threshold_rad=float(
                self.get_parameter('controller.heading_align_threshold_rad').value
            ),
        )

        self._waypoints: dict[str, tuple[float, float, float]] = {}
        for name in DEFAULT_WAYPOINTS:
            vals = self.get_parameter(f'waypoints.{name}').value
            self._waypoints[name] = (float(vals[0]), float(vals[1]), float(vals[2]))

        self._postures: dict[str, tuple[float, ...]] = {}
        for name in DEFAULT_POSTURES:
            vals = self.get_parameter(f'postures.{name}').value
            self._postures[name] = validate_tiago_posture(vals)

    # ------------------------------------------------------------------
    # Subscriptions & telemetry
    # ------------------------------------------------------------------
    def _on_odom(self, msg: Odometry) -> None:
        ox = float(msg.pose.pose.position.x)
        oy = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        oyaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        wx, wy, wyaw = odom_to_world(
            self._spawn_x,
            self._spawn_y,
            self._spawn_yaw,
            ox,
            oy,
            oyaw,
        )
        with self._state_lock:
            self._odom_received = True
            if not self._gt_pose_received:
                self._world_x = wx
                self._world_y = wy
                self._world_yaw = wyaw

    def _on_dynamic_poses(self, msg: TFMessage) -> None:
        for tf in msg.transforms:
            if tf.child_frame_id == 'tiago1':
                t = tf.transform.translation
                q = tf.transform.rotation
                yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
                with self._state_lock:
                    self._world_x = float(t.x)
                    self._world_y = float(t.y)
                    self._world_z = float(t.z)
                    self._world_yaw = yaw
                    self._gt_pose_received = True
                break

    def _on_joint_states(self, msg: JointState) -> None:
        if len(msg.name) != len(msg.position):
            return
        with self._state_lock:
            for jname, jpos in zip(msg.name, msg.position):
                self._latest_joint_positions[jname] = float(jpos)

    def _read_live_tiago_joints(self) -> tuple[float, ...] | None:
        with self._state_lock:
            if all(jname in self._latest_joint_positions for jname in TIAGO_JOINT_NAMES):
                return tuple(
                    self._latest_joint_positions[jname] for jname in TIAGO_JOINT_NAMES
                )
        return None

    def _resolve_current_posture(self) -> tuple[float, ...]:
        live = self._read_live_tiago_joints()
        if live is not None:
            return clamp_tiago_posture(live)
        with self._state_lock:
            return self._last_commanded_posture

    def _on_safety_status(self, msg: SafetyStatus) -> None:
        must_zero_vel = False
        with self._state_lock:
            was_estop = self._estop_active
            self._estop_active = bool(msg.estop_active)
            self._human_in_collab_zone = bool(msg.human_in_collab_zone)
            self._human_distance_m = float(msg.human_distance_m)
            scale = float(msg.tiago_speed_scale)
            self._tiago_speed_scale = (
                0.0 if (not math.isfinite(scale) or scale < 0.0) else min(1.0, scale)
            )
            self._active_veto_reason = str(msg.active_veto_reason or '')

            if self._estop_active:
                must_zero_vel = True
                if not was_estop:
                    self._station_state = 'ESTOP'
                    self._status_detail = self._active_veto_reason or 'Global E-Stop active'
            elif self._tiago_speed_scale <= 1e-6:
                must_zero_vel = True
            elif was_estop and not self._active_goal:
                self._station_state = 'IDLE'
                self._status_detail = 'E-Stop cleared; TIAGo ready'

        if must_zero_vel:
            self._publish_zero_cmd_vel()

    def _get_world_pose(self) -> tuple[float, float, float]:
        with self._state_lock:
            return (self._world_x, self._world_y, self._world_yaw)

    def _publish_world_pose(self) -> None:
        with self._state_lock:
            wx = self._world_x
            wy = self._world_y
            wz = self._world_z
            wyaw = self._world_yaw

        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._world_frame_id
        msg.pose.position.x = wx
        msg.pose.position.y = wy
        msg.pose.position.z = wz
        qx, qy, qz, qw = yaw_to_quaternion(wyaw)
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        self._world_pose_pub.publish(msg)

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
            msg.station_id = 'tiago'
            msg.state = self._station_state
            msg.current_action = self._current_action
            msg.current_part_id = self._current_part_id
            msg.progress = float(self._current_progress)
            msg.detail = self._status_detail
        self._tiago_status_pub.publish(msg)
        self._global_status_pub.publish(msg)

    # ------------------------------------------------------------------
    # Actuation & service helpers
    # ------------------------------------------------------------------
    def _publish_cmd_vel(self, v_lin: float, v_ang: float) -> None:
        twist = Twist()
        twist.linear.x = float(v_lin)
        twist.angular.z = float(v_ang)
        self._cmd_vel_pub.publish(twist)

    def _publish_zero_cmd_vel(self) -> None:
        with self._state_lock:
            self._cmd_v_lin_prev = 0.0
            self._cmd_v_ang_prev = 0.0
        self._publish_cmd_vel(0.0, 0.0)

    def _publish_gripper_position(self, pos: float) -> None:
        msg = Float64()
        msg.data = float(pos)
        self._gripper_pub.publish(msg)

    def _build_joint_trajectory_msg(
        self,
        q_start: Sequence[float],
        target: Sequence[float],
        dur: float,
    ) -> JointTrajectory:
        samples = interpolate_posture_trajectory(
            q_start,
            target,
            dur,
            rate_hz=self._trajectory_rate_hz,
        )
        traj = JointTrajectory()
        traj.joint_names = list(TIAGO_JOINT_NAMES)
        for sample in samples:
            pt = JointTrajectoryPoint()
            pt.positions = list(sample.positions)
            pt.velocities = list(sample.velocities)
            sec, nanosec = _sec_to_ros_duration_fields(sample.time_from_start_sec)
            pt.time_from_start.sec = sec
            pt.time_from_start.nanosec = nanosec
            traj.points.append(pt)
        return traj

    def _call_service_sync(
        self,
        client: Any,
        request: Any,
        timeout_sec: float,
        service_label: str,
    ) -> Any | None:
        if not client.wait_for_service(timeout_sec=min(timeout_sec, 2.0)):
            self.get_logger().warning(f'Service {service_label} unavailable within timeout.')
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

    def _authorize_mission(self, mission: str, part_id: str, waypoint: str) -> tuple[bool, str]:
        with self._state_lock:
            estop = self._estop_active
        if estop:
            return (False, 'VETO: Global E-Stop is active.')

        if not self._require_safety_authorize:
            return (True, 'Authorized')

        req = AuthorizeAction.Request()
        req.requester = 'tiago'
        req.action_type = mission
        req.target_zone = waypoint or 'north_corridor'
        req.part_id = str(part_id or '')
        req.payload_json = json.dumps(
            {'mission': mission, 'part_id': part_id, 'waypoint_name': waypoint}
        )

        resp = self._call_service_sync(
            self._authorize_client,
            req,
            self._service_timeout_sec,
            '/usine40/safety/authorize',
        )
        if resp is None:
            return (False, 'VETO: Safety authorize service unavailable (fail-closed).')
        if not resp.authorized:
            return (False, f'VETO: {resp.reason or "Denied by safety supervisor"}')
        return (True, str(resp.reason or 'Authorized'))

    def _attach_workpiece(self, part_id: str, holder: str, stage: str) -> bool:
        """Notify WorkpieceTwinManagerNode of logical stage/holder metadata (no SetEntityPose)."""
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
        if resp is not None and resp.success:
            return True

        msg = resp.message if resp is not None else 'no response'
        self.get_logger().warning(
            f'Workpiece metadata ATTACH({part_id} -> {holder}, stage={stage}) response: {msg}'
        )
        return False

    def _actuate_gripper(
        self,
        gripper_state: str,
        *,
        phase: str,
        progress: float,
        goal_handle: Any,
        duration_sec: float | None = None,
    ) -> tuple[bool, str]:
        """Actuate TIAGo's physical parallel-jaw gripper on /tiago1/gripper/position_command."""
        norm = str(gripper_state or '').strip().lower()
        if norm == 'open':
            target_pos = self._gripper_open_pos
            wait_sec = float(
                duration_sec if duration_sec is not None else self._gripper_open_wait_sec
            )
        elif norm == 'close':
            target_pos = self._gripper_close_pos
            wait_sec = float(
                duration_sec if duration_sec is not None else self._gripper_close_wait_sec
            )
        else:
            return (False, f'Unsupported gripper state {gripper_state!r}; expected open or close.')

        ok_clear, msg_clear = self._wait_for_human_safety_clear(goal_handle, progress)
        if not ok_clear:
            return (False, msg_clear)

        self._publish_zero_cmd_vel()
        self._publish_feedback(goal_handle, phase, progress)
        self._set_station_status(
            'BUSY',
            progress=progress,
            detail=f'TIAGo gripper -> {norm} ({target_pos:.3f} m, {phase})',
        )
        self._publish_gripper_position(target_pos)

        active_elapsed = 0.0
        step_dt = 0.04
        republished = False
        while active_elapsed < max(0.05, wait_sec):
            if self._is_estop_active():
                self._publish_zero_cmd_vel()
                return (False, 'Aborted due to global E-Stop during gripper actuation.')
            if goal_handle.is_cancel_requested:
                self._publish_zero_cmd_vel()
                return (False, 'CANCELED')
            if not republished and active_elapsed >= 0.5 * wait_sec:
                self._publish_gripper_position(target_pos)
                republished = True
            active_elapsed += step_dt
            time.sleep(step_dt)

        return (True, 'OK')

    def _move_arm_posture(
        self,
        posture_name: str,
        *,
        phase: str,
        progress: float,
        goal_handle: Any,
        duration_sec: float | None = None,
    ) -> tuple[bool, str]:
        """Publish 10-DOF JointTrajectory and verify closed-loop /tiago1/joint_states convergence."""
        target = self._postures[posture_name]
        q_start = self._resolve_current_posture()
        nominal_dur = float(
            duration_sec if duration_sec is not None else self._arm_motion_duration_sec
        )
        nominal_dur = max(0.2, nominal_dur)

        max_delta = max(abs(b - a) for a, b in zip(q_start, target, strict=True))
        dur = min(nominal_dur, 0.20) if max_delta <= 0.008 else nominal_dur

        ok_clear, msg_clear = self._wait_for_human_safety_clear(goal_handle, progress)
        if not ok_clear:
            return (False, msg_clear)

        traj = self._build_joint_trajectory_msg(q_start, target, dur)
        self._publish_zero_cmd_vel()
        self._publish_feedback(goal_handle, phase, progress)
        self._set_station_status(
            'BUSY',
            progress=progress,
            detail=f'TIAGo arm posture -> {posture_name} ({phase})',
        )
        self._joint_traj_pub.publish(traj)
        with self._state_lock:
            self._last_commanded_posture = target

        active_elapsed = 0.0
        step_dt = 0.04
        while active_elapsed < dur:
            if self._is_estop_active():
                self._publish_zero_cmd_vel()
                return (False, 'Aborted due to global E-Stop during arm motion.')
            if goal_handle.is_cancel_requested:
                self._publish_zero_cmd_vel()
                return (False, 'CANCELED')
            with self._state_lock:
                speed_scale = self._tiago_speed_scale
                human_dist = self._human_distance_m
            if speed_scale <= 1e-6:
                self._publish_zero_cmd_vel()
                self._publish_feedback(goal_handle, 'PAUSED_HUMAN_SAFETY', progress)
                self._set_station_status(
                    'PAUSED_SAFETY',
                    progress=progress,
                    detail=f'ISO/TS 15066 stop during arm motion (human at {human_dist:.2f} m)',
                )
            else:
                active_elapsed += step_dt
            time.sleep(step_dt)

        # Closed-loop /tiago1/joint_states convergence verification when joint_states is active
        live_joints = self._read_live_tiago_joints()
        if live_joints is None:
            return (True, 'OK')

        settle_elapsed = 0.0
        retrimmed = False
        worst_err = 0.0
        worst_joint = TIAGO_JOINT_NAMES[0]
        while settle_elapsed <= max(0.20, self._joint_converge_timeout_sec):
            if self._is_estop_active():
                self._publish_zero_cmd_vel()
                return (False, 'Aborted due to global E-Stop during arm joint settling.')
            if goal_handle.is_cancel_requested:
                self._publish_zero_cmd_vel()
                return (False, 'CANCELED')

            live_joints = self._read_live_tiago_joints()
            if live_joints is None:
                return (True, 'OK')

            converged, worst_err, worst_joint = evaluate_posture_convergence(
                live_joints,
                target,
                prismatic_tol_m=self._joint_prismatic_tol_m,
                revolute_tol_rad=self._joint_revolute_tol_rad,
            )
            if converged:
                return (True, 'OK')

            if not retrimmed and settle_elapsed >= 0.45 * self._joint_converge_timeout_sec:
                trim_traj = self._build_joint_trajectory_msg(
                    clamp_tiago_posture(live_joints), target, 0.45
                )
                self._joint_traj_pub.publish(trim_traj)
                retrimmed = True

            settle_elapsed += step_dt
            time.sleep(step_dt)

        err_msg = (
            f'TIAGo arm posture {posture_name} failed closed-loop /tiago1/joint_states '
            f'convergence ({worst_joint} err={worst_err:.4f}).'
        )
        self.get_logger().error(err_msg)
        return (False, err_msg)

    def _wait_for_human_safety_clear(
        self,
        goal_handle: Any,
        progress: float,
    ) -> tuple[bool, str]:
        while True:
            if self._is_estop_active():
                self._publish_zero_cmd_vel()
                return (False, 'Aborted due to global E-Stop.')
            if goal_handle.is_cancel_requested:
                self._publish_zero_cmd_vel()
                return (False, 'CANCELED')
            with self._state_lock:
                speed_scale = self._tiago_speed_scale
                human_dist = self._human_distance_m
            if speed_scale > 1e-6:
                return (True, 'OK')
            self._publish_zero_cmd_vel()
            self._publish_feedback(goal_handle, 'PAUSED_HUMAN_SAFETY', progress)
            self._set_station_status(
                'PAUSED_SAFETY',
                progress=progress,
                detail=f'ISO/TS 15066 protective stop (human at {human_dist:.2f} m)',
            )
            time.sleep(0.05)

    def _navigate_to_waypoint(
        self,
        goal_wp: str,
        *,
        phase: str,
        progress_start: float,
        progress_end: float,
        goal_handle: Any,
    ) -> tuple[bool, str]:
        """Navigate safely via /tiago1/cmd_vel Twist commands to ``goal_wp`` at 30 Hz."""
        resolved_goal = resolve_waypoint_name(goal_wp, self._waypoints)
        wx, wy, _ = self._get_world_pose()
        path = compute_corridor_path((wx, wy), resolved_goal, self._waypoints)
        dt = 1.0 / max(5.0, self._control_rate_hz)
        num_wps = max(1, len(path))

        for wp_idx, wp_name in enumerate(path):
            tx, ty, tyaw = self._waypoints[wp_name]
            is_final_wp = wp_idx == len(path) - 1
            seg_start = progress_start + (progress_end - progress_start) * (wp_idx / num_wps)
            seg_end = progress_start + (progress_end - progress_start) * ((wp_idx + 1) / num_wps)

            start_x, start_y, _ = self._get_world_pose()
            initial_dist = max(0.10, math.hypot(tx - start_x, ty - start_y))
            active_nav_time = 0.0
            was_paused = False
            in_final_yaw_align = False

            self._set_station_status(
                'BUSY',
                progress=seg_start,
                detail=f'Driving to {wp_name} ({phase})',
            )

            while True:
                tick_start = time.monotonic()
                if self._is_estop_active():
                    self._publish_zero_cmd_vel()
                    return (False, f'Aborted due to global E-Stop while driving to {wp_name}.')
                if goal_handle.is_cancel_requested:
                    self._publish_zero_cmd_vel()
                    return (False, 'CANCELED')

                with self._state_lock:
                    cur_x = self._world_x
                    cur_y = self._world_y
                    cur_yaw = self._world_yaw
                    speed_scale = self._tiago_speed_scale
                    human_dist = self._human_distance_m
                    prev_v_lin = self._cmd_v_lin_prev
                    prev_v_ang = self._cmd_v_ang_prev

                cur_dist = math.hypot(tx - cur_x, ty - cur_y)
                if is_final_wp:
                    if cur_dist <= self._ctrl_params.dock_pos_tol:
                        in_final_yaw_align = True
                    elif cur_dist > max(3.0 * self._ctrl_params.dock_pos_tol, 0.014):
                        in_final_yaw_align = False

                frac = max(0.0, min(1.0, 1.0 - (cur_dist / initial_dist)))
                cur_progress = seg_start + (seg_end - seg_start) * frac

                if speed_scale <= 1e-6:
                    self._publish_zero_cmd_vel()
                    self._publish_feedback(goal_handle, 'PAUSED_HUMAN_SAFETY', cur_progress)
                    if not was_paused:
                        self._set_station_status(
                            'PAUSED_SAFETY',
                            progress=cur_progress,
                            detail=(
                                f'ISO/TS 15066 protective stop near {wp_name} '
                                f'(human at {human_dist:.2f} m)'
                            ),
                        )
                        was_paused = True
                else:
                    if was_paused:
                        self._set_station_status(
                            'BUSY',
                            progress=cur_progress,
                            detail=f'Resuming drive to {wp_name} (scale={speed_scale:.2f})',
                        )
                        was_paused = False

                    raw_v_lin, raw_v_ang, reached = compute_diff_drive_cmd(
                        cur_x,
                        cur_y,
                        cur_yaw,
                        tx,
                        ty,
                        tyaw,
                        speed_scale,
                        self._ctrl_params,
                        align_final_yaw=is_final_wp,
                        in_final_yaw_align=in_final_yaw_align,
                    )

                    if reached:
                        if is_final_wp:
                            self._publish_zero_cmd_vel()
                        self._publish_feedback(goal_handle, phase, seg_end)
                        break

                    v_lin, v_ang = slew_limit_cmd_vel(
                        raw_v_lin,
                        raw_v_ang,
                        prev_v_lin,
                        prev_v_ang,
                        dt,
                        max_linear_accel=self._ctrl_params.max_linear_accel,
                        max_angular_accel=self._ctrl_params.max_angular_accel,
                    )
                    with self._state_lock:
                        self._cmd_v_lin_prev = v_lin
                        self._cmd_v_ang_prev = v_ang

                    self._publish_cmd_vel(v_lin, v_ang)
                    self._publish_feedback(goal_handle, phase, cur_progress)
                    if speed_scale < 0.99:
                        self._set_station_status(
                            'BUSY',
                            progress=cur_progress,
                            detail=(
                                f'REDUCED_SPEED ({speed_scale * 100:.0f}%) driving to '
                                f'{wp_name} (human at {human_dist:.2f} m)'
                            ),
                        )

                    active_nav_time += dt
                    if active_nav_time > self._nav_timeout_sec:
                        self._publish_zero_cmd_vel()
                        return (
                            False,
                            f'Navigation timeout ({self._nav_timeout_sec:.1f}s) reaching '
                            f'waypoint {wp_name} (remaining dist={cur_dist:.3f}m).',
                        )

                elapsed_tick = time.monotonic() - tick_start
                sleep_time = dt - elapsed_tick
                if sleep_time > 0.0:
                    time.sleep(sleep_time)

        self._publish_zero_cmd_vel()
        return (True, 'OK')

    # ------------------------------------------------------------------
    # Action Server callbacks
    # ------------------------------------------------------------------
    def _on_goal_request(self, goal_request: TiagoTransport.Goal) -> GoalResponse:
        try:
            mission = validate_mission(goal_request.mission)
        except ValueError as exc:
            self.get_logger().warning(f'Rejecting TiagoTransport goal: {exc}')
            return GoalResponse.REJECT

        if mission == 'GO_WAYPOINT':
            try:
                resolve_waypoint_name(goal_request.waypoint_name, self._waypoints)
            except ValueError as exc:
                self.get_logger().warning(f'Rejecting GO_WAYPOINT goal: {exc}')
                return GoalResponse.REJECT

        with self._goal_lock:
            if self._active_goal:
                self.get_logger().warning(
                    'Rejecting TiagoTransport goal: TIAGo is already executing a mission.'
                )
                return GoalResponse.REJECT

        return GoalResponse.ACCEPT

    def _on_cancel_request(self, _goal_handle: Any) -> CancelResponse:
        self.get_logger().info('Cancel requested for TiagoTransport goal -> halting base.')
        self._publish_zero_cmd_vel()
        return CancelResponse.ACCEPT

    def _execute_transport(self, goal_handle: Any) -> TiagoTransport.Result:
        with self._goal_lock:
            if self._active_goal:
                goal_handle.abort()
                return self._make_result(False, 'TIAGo busy with another mission.', time.monotonic())
            self._active_goal = True

        t_start = time.monotonic()
        goal: TiagoTransport.Goal = goal_handle.request
        part_id = str(goal.part_id or '').strip()
        waypoint_name = str(goal.waypoint_name or '').strip()

        try:
            mission = validate_mission(goal.mission)
            steps = plan_transport_mission(
                mission,
                waypoint_name=waypoint_name,
                part_id=part_id,
                waypoints=self._waypoints,
            )

            authorized, reason = self._authorize_mission(mission, part_id, waypoint_name)
            if not authorized:
                self.get_logger().warning(f'TiagoTransport({mission}) denied: {reason}')
                self._set_station_status(
                    'ESTOP' if self._is_estop_active() else 'VETOED',
                    action=mission,
                    part_id=part_id,
                    progress=0.0,
                    detail=reason,
                )
                goal_handle.abort()
                return self._make_result(False, reason, t_start)

            self._set_station_status(
                'BUSY',
                action=mission,
                part_id=part_id,
                progress=0.0,
                detail=f'Executing TIAGo mission {mission}',
            )

            ok, msg = self._execute_mission_steps(steps, part_id, goal_handle)
            if not ok:
                return self._finish_aborted_or_canceled(goal_handle, msg, t_start)

            self._publish_zero_cmd_vel()
            self._publish_feedback(goal_handle, f'{mission}_DONE', 1.0)
            self._set_station_status(
                'IDLE',
                action='',
                part_id='',
                progress=1.0,
                detail=f'Completed TIAGo mission {mission}',
            )
            goal_handle.succeed()
            return self._make_result(
                True,
                f'Completed TIAGo mission {mission} for part {part_id or "none"}.',
                t_start,
            )

        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Unexpected error in TiagoTransport: {exc}')
            self._publish_zero_cmd_vel()
            self._set_station_status(
                'ERROR',
                action=str(goal.mission),
                part_id=part_id,
                detail=str(exc),
            )
            goal_handle.abort()
            return self._make_result(False, f'Internal error: {exc}', t_start)

        finally:
            self._publish_zero_cmd_vel()
            with self._goal_lock:
                self._active_goal = False

    def _execute_mission_steps(
        self,
        steps: tuple[MissionStep, ...],
        part_id: str,
        goal_handle: Any,
    ) -> tuple[bool, str]:
        for step in steps:
            if step.kind == 'posture':
                ok, msg = self._move_arm_posture(
                    step.target,
                    phase=step.phase,
                    progress=step.progress_end,
                    goal_handle=goal_handle,
                    duration_sec=step.duration_sec,
                )
            elif step.kind == 'gripper':
                ok, msg = self._actuate_gripper(
                    step.target,
                    phase=step.phase,
                    progress=step.progress_end,
                    goal_handle=goal_handle,
                    duration_sec=step.duration_sec,
                )
            elif step.kind == 'navigate':
                ok, msg = self._navigate_to_waypoint(
                    step.target,
                    phase=step.phase,
                    progress_start=step.progress_start,
                    progress_end=step.progress_end,
                    goal_handle=goal_handle,
                )
            elif step.kind == 'attach':
                ok, msg = self._attach_step(part_id, step.target, step.stage)
                if ok:
                    self._publish_feedback(goal_handle, step.phase, step.progress_end)
            else:
                return (False, f'Unsupported mission step kind: {step.kind}')

            if not ok:
                return (False, msg)
        return (True, 'OK')

    def _attach_step(self, part_id: str, holder: str, stage: str) -> tuple[bool, str]:
        if self._is_estop_active():
            return (False, 'Aborted due to global E-Stop.')
        self._attach_workpiece(part_id, holder, stage)
        return (True, 'OK')

    # ------------------------------------------------------------------
    # Feedback & result helpers
    # ------------------------------------------------------------------
    def _is_estop_active(self) -> bool:
        with self._state_lock:
            return self._estop_active

    def _publish_feedback(
        self,
        goal_handle: Any,
        phase: str,
        progress: float,
    ) -> None:
        wx, wy, wyaw = self._get_world_pose()
        fb = TiagoTransport.Feedback()
        fb.phase = str(phase)
        fb.progress = float(max(0.0, min(1.0, progress)))
        fb.current_pose = Pose2D(x=float(wx), y=float(wy), theta=float(wyaw))
        goal_handle.publish_feedback(fb)

    def _finish_aborted_or_canceled(
        self,
        goal_handle: Any,
        message: str,
        t_start: float,
    ) -> TiagoTransport.Result:
        self._publish_zero_cmd_vel()
        if message == 'CANCELED' or goal_handle.is_cancel_requested:
            self._set_station_status(
                'IDLE',
                action='',
                part_id='',
                progress=0.0,
                detail='TiagoTransport canceled',
            )
            goal_handle.canceled()
            return self._make_result(False, 'TiagoTransport canceled by client.', t_start)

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
    def _make_result(success: bool, message: str, t_start: float) -> TiagoTransport.Result:
        res = TiagoTransport.Result()
        res.success = bool(success)
        res.message = str(message)
        res.duration_sec = float(max(0.0, time.monotonic() - t_start))
        return res


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = TiagoLogisticsNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._publish_zero_cmd_vel()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
