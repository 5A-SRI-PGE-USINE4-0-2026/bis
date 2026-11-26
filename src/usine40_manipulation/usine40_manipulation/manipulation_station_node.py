#!/usr/bin/env python3
"""ROS 2 Jazzy manipulation action server node for Usine 4.0 Collaborative (Lot 3).

Supports running either a single station (`poste_a`, `poste_b`, or `staubli`) or
all three stations concurrently (`station_id:=all`) under one MultiThreadedExecutor.

Exposed action servers (`usine40_interfaces/action/ExecuteManipulation`):
  - /usine40/manipulation/poste_a/execute   (yaskawa_hc10dt_1)
  - /usine40/manipulation/poste_b/execute   (yaskawa_hc10_1)
  - /usine40/manipulation/staubli/execute   (staubli1)

Consumed / published interfaces:
  - /<robot>/joint_states              (sensor_msgs/msg/JointState)
  - /<robot>/joint_trajectory          (trajectory_msgs/msg/JointTrajectory)
  - /<robot>/gripper/position_command  (std_msgs/msg/Float64)
  - /usine40/safety/authorize          (usine40_interfaces/srv/AuthorizeAction) [fail-closed]
  - /usine40/safety/status             (usine40_interfaces/msg/SafetyStatus)
  - /usine40/workpieces/manage         (usine40_interfaces/srv/AttachWorkpiece)
  - /usine40/stations/status           (usine40_interfaces/msg/StationStatus)
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import threading
import time
from typing import Any, Sequence

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import DynamicJointState
from controller_manager_msgs.srv import ListControllers, SwitchController
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from usine40_interfaces.action import ExecuteManipulation
from usine40_interfaces.msg import SafetyStatus, StationStatus
from usine40_interfaces.srv import AttachWorkpiece, AuthorizeAction

try:
    from motoros2_interfaces.srv import ResetError, StartPointQueueMode

    HAS_MOTOROS2_INTERFACES = True
except ImportError:  # pragma: no cover - optional when motoros2_interfaces is absent
    ResetError = None  # type: ignore[assignment,misc]
    StartPointQueueMode = None  # type: ignore[assignment,misc]
    HAS_MOTOROS2_INTERFACES = False

from usine40_manipulation.niel_yaskawa_adapter import (
    NIEL_ARM_PROFILES,
    NIEL_GRIPPER_REQUESTS,
    NIEL_YASKAWA_JOINTS,
    NielArmProfile,
    extract_gripper_states,
    gripper_command_vector,
    is_gripper_flag_set,
    scenario_to_niel_joints,
)

from usine40_manipulation.trajectory_utils import (
    OperationStep,
    StationConfig,
    TrajectoryPoint,
    WorkpieceAction,
    generate_min_jerk_trajectory,
    load_station_trajectories,
    min_duration_for_velocity_limits,
    reorder_joint_vector,
    seconds_to_sec_nanosec,
    validate_station_config,
    validate_trajectory_limits,
)


@dataclass
class StationRuntime:
    """Mutable per-station ROS interfaces and execution state."""

    config: StationConfig
    traj_pub: Any = None
    gripper_pub: Any = None
    joint_state_sub: Any = None
    action_server: Any = None
    niel_profile: NielArmProfile | None = None
    niel_action_client: Any = None
    niel_list_ctrl_client: Any = None
    niel_switch_ctrl_client: Any = None
    niel_start_pq_client: Any = None
    niel_reset_err_client: Any = None
    niel_gripper_pub: Any = None
    niel_dyn_state_sub: Any = None
    latest_gripper_states: dict[str, float] | None = None
    niel_arm_ready: bool = False
    active_niel_goal_handle: Any = None
    lock: threading.Lock = field(default_factory=threading.Lock)
    state: str = 'IDLE'
    current_action: str = ''
    current_part_id: str = ''
    progress: float = 0.0
    detail: str = 'Ready'
    latest_positions: tuple[float, ...] | None = None
    last_commanded_positions: tuple[float, ...] | None = None
    last_tracking_error_rad: float = 0.0
    active_motion: bool = False


class ManipulationStationNode(Node):
    """Unified or per-station ROS 2 manipulation action server node."""

    def __init__(self) -> None:
        super().__init__('usine40_manipulation_station')

        self.declare_parameter('station_id', 'all')
        self.declare_parameter('trajectories_config', '')
        self.declare_parameter('trajectory_rate_hz', 50.0)
        self.declare_parameter('default_speed_scale', 1.0)
        self.declare_parameter('require_safety_authorization', True)
        self.declare_parameter('require_joint_state_feedback', True)
        self.declare_parameter('strict_workpiece_twin', False)
        self.declare_parameter('safety_authorize_timeout_sec', 3.0)
        self.declare_parameter('workpiece_service_timeout_sec', 2.0)
        self.declare_parameter('joint_state_timeout_sec', 2.0)
        self.declare_parameter('joint_convergence_tol_rad', 0.025)
        self.declare_parameter('joint_settle_timeout_sec', 1.20)
        self.declare_parameter('strict_joint_convergence', False)
        self.declare_parameter('status_publish_rate_hz', 2.0)
        self.declare_parameter('gripper_publish_repeats', 3)
        self.declare_parameter('min_gripper_wait_sec', 0.0)
        self.declare_parameter('safety_authorize_service', '/usine40/safety/authorize')
        self.declare_parameter('safety_status_topic', '/usine40/safety/status')
        self.declare_parameter('workpiece_manage_service', '/usine40/workpieces/manage')
        self.declare_parameter('station_status_topic', '/usine40/stations/status')
        self.declare_parameter('yaskawa_backend', 'niel_ros2_control')
        self.declare_parameter('niel_gripper_hold_sec', 0.25)
        self.declare_parameter('niel_gripper_timeout_sec', 4.0)
        self.declare_parameter('niel_controller_timeout_sec', 30.0)
        self.declare_parameter('niel_velocity_safety_factor', 0.65)

        requested_station = str(self.get_parameter('station_id').value).strip()
        config_path = str(self.get_parameter('trajectories_config').value).strip()
        self._yaskawa_backend = str(self.get_parameter('yaskawa_backend').value).strip().lower()
        if self._yaskawa_backend not in {'niel_ros2_control', 'legacy_gz'}:
            raise ValueError(
                f'Unknown yaskawa_backend "{self._yaskawa_backend}". '
                'Valid values: niel_ros2_control, legacy_gz'
            )
        self._niel_gripper_hold_sec = max(
            0.05, float(self.get_parameter('niel_gripper_hold_sec').value)
        )
        self._niel_gripper_timeout_sec = max(
            1.0, float(self.get_parameter('niel_gripper_timeout_sec').value)
        )
        self._niel_ctrl_timeout_sec = max(
            5.0, float(self.get_parameter('niel_controller_timeout_sec').value)
        )
        self._niel_vel_safety = min(
            0.95, max(0.2, float(self.get_parameter('niel_velocity_safety_factor').value))
        )

        self._trajectory_rate_hz = float(self.get_parameter('trajectory_rate_hz').value)
        self._default_speed_scale = float(self.get_parameter('default_speed_scale').value)
        self._require_safety_auth = bool(
            self.get_parameter('require_safety_authorization').value
        )
        self._require_joint_feedback = bool(
            self.get_parameter('require_joint_state_feedback').value
        )
        self._strict_workpiece_twin = bool(
            self.get_parameter('strict_workpiece_twin').value
        )
        self._safety_auth_timeout = float(
            self.get_parameter('safety_authorize_timeout_sec').value
        )
        self._workpiece_timeout = float(
            self.get_parameter('workpiece_service_timeout_sec').value
        )
        self._joint_state_timeout = float(
            self.get_parameter('joint_state_timeout_sec').value
        )
        self._joint_convergence_tol = max(
            1e-4, float(self.get_parameter('joint_convergence_tol_rad').value)
        )
        self._joint_settle_timeout = max(
            0.05, float(self.get_parameter('joint_settle_timeout_sec').value)
        )
        self._strict_joint_convergence = bool(
            self.get_parameter('strict_joint_convergence').value
        )
        self._gripper_repeats = max(
            1, int(self.get_parameter('gripper_publish_repeats').value)
        )
        self._min_gripper_wait_sec = max(
            0.0, float(self.get_parameter('min_gripper_wait_sec').value)
        )

        self._cb_group = ReentrantCallbackGroup()

        # Load and strictly validate all station trajectories at startup.
        all_stations = load_station_trajectories(config_path or None)
        if requested_station == 'all':
            selected_ids = list(all_stations.keys())
        elif requested_station in all_stations:
            selected_ids = [requested_station]
        else:
            valid = ', '.join(['all', *sorted(all_stations.keys())])
            raise ValueError(
                f'Unknown station_id "{requested_station}". Valid values: {valid}'
            )

        for sid in selected_ids:
            errors = validate_station_config(
                all_stations[sid], rate_hz=self._trajectory_rate_hz
            )
            if errors:
                joined = '; '.join(errors)
                raise ValueError(
                    f'Invalid station_trajectories.yaml for "{sid}": {joined}'
                )

        # Safety state cache
        self._safety_lock = threading.Lock()
        self._estop_active: bool = False
        self._latest_safety_status: SafetyStatus | None = None

        safety_auth_srv = str(self.get_parameter('safety_authorize_service').value)
        safety_status_topic = str(self.get_parameter('safety_status_topic').value)
        workpiece_srv = str(self.get_parameter('workpiece_manage_service').value)
        station_status_topic = str(self.get_parameter('station_status_topic').value)

        self._safety_auth_client = self.create_client(
            AuthorizeAction, safety_auth_srv, callback_group=self._cb_group
        )
        self._workpiece_client = self.create_client(
            AttachWorkpiece, workpiece_srv, callback_group=self._cb_group
        )
        self._safety_status_sub = self.create_subscription(
            SafetyStatus,
            safety_status_topic,
            self._on_safety_status,
            10,
            callback_group=self._cb_group,
        )
        self._station_status_pub = self.create_publisher(
            StationStatus, station_status_topic, 10
        )

        self._stations: dict[str, StationRuntime] = {}
        for sid in selected_ids:
            cfg = all_stations[sid]
            action_name = f'/usine40/manipulation/{sid}/execute'
            action_server = ActionServer(
                self,
                ExecuteManipulation,
                action_name,
                execute_callback=lambda gh, station_key=sid: self._execute_goal(
                    station_key, gh
                ),
                goal_callback=lambda req, station_key=sid: self._handle_goal(
                    station_key, req
                ),
                cancel_callback=self._handle_cancel,
                callback_group=self._cb_group,
            )

            use_niel = self._yaskawa_backend == 'niel_ros2_control' and sid in NIEL_ARM_PROFILES
            if use_niel:
                nprofile = NIEL_ARM_PROFILES[sid]
                joint_sub = self.create_subscription(
                    JointState,
                    nprofile.joint_states_topic,
                    lambda msg, station_key=sid: self._on_joint_state(station_key, msg),
                    qos_profile_sensor_data,
                    callback_group=self._cb_group,
                )
                dyn_sub = self.create_subscription(
                    DynamicJointState,
                    nprofile.dynamic_joint_states_topic,
                    lambda msg, station_key=sid: self._on_dyn_joint_state(station_key, msg),
                    qos_profile_sensor_data,
                    callback_group=self._cb_group,
                )
                niel_action = ActionClient(
                    self,
                    FollowJointTrajectory,
                    nprofile.action_name,
                    callback_group=self._cb_group,
                )
                niel_grip_pub = self.create_publisher(
                    Float64MultiArray,
                    nprofile.gripper_commands_topic,
                    10,
                )
                list_cli = self.create_client(
                    ListControllers,
                    f'{nprofile.controller_manager}/list_controllers',
                    callback_group=self._cb_group,
                )
                switch_cli = self.create_client(
                    SwitchController,
                    f'{nprofile.controller_manager}/switch_controller',
                    callback_group=self._cb_group,
                )
                pq_cli = (
                    self.create_client(
                        StartPointQueueMode,
                        nprofile.start_point_queue_service,
                        callback_group=self._cb_group,
                    )
                    if HAS_MOTOROS2_INTERFACES and StartPointQueueMode is not None
                    else None
                )
                rst_cli = (
                    self.create_client(
                        ResetError,
                        nprofile.reset_error_service,
                        callback_group=self._cb_group,
                    )
                    if HAS_MOTOROS2_INTERFACES and ResetError is not None
                    else None
                )
                runtime = StationRuntime(
                    config=cfg,
                    joint_state_sub=joint_sub,
                    action_server=action_server,
                    niel_profile=nprofile,
                    niel_action_client=niel_action,
                    niel_list_ctrl_client=list_cli,
                    niel_switch_ctrl_client=switch_cli,
                    niel_start_pq_client=pq_cli,
                    niel_reset_err_client=rst_cli,
                    niel_gripper_pub=niel_grip_pub,
                    niel_dyn_state_sub=dyn_sub,
                    last_commanded_positions=scenario_to_niel_joints(sid, cfg.waypoints['home']),
                )
                self._stations[sid] = runtime
                self.get_logger().info(
                    f'Station "{sid}" ({nprofile.namespace} via mfja_yaskawa ros2_control) '
                    f'serving {action_name} -> {nprofile.action_name}'
                )
            else:
                traj_pub = self.create_publisher(
                    JointTrajectory, f'/{cfg.robot_name}/joint_trajectory', 10
                )
                gripper_pub = self.create_publisher(
                    Float64, f'/{cfg.robot_name}/gripper/position_command', 10
                )
                joint_sub = self.create_subscription(
                    JointState,
                    f'/{cfg.robot_name}/joint_states',
                    lambda msg, station_key=sid: self._on_joint_state(station_key, msg),
                    10,
                    callback_group=self._cb_group,
                )
                runtime = StationRuntime(
                    config=cfg,
                    traj_pub=traj_pub,
                    gripper_pub=gripper_pub,
                    joint_state_sub=joint_sub,
                    action_server=action_server,
                    last_commanded_positions=cfg.waypoints.get('home'),
                )
                self._stations[sid] = runtime
                self.get_logger().info(
                    f'Station "{sid}" ({cfg.robot_name}) serving {action_name} '
                    f'with operations: {sorted(cfg.operations.keys())}'
                )

        status_rate = max(
            0.2, float(self.get_parameter('status_publish_rate_hz').value)
        )
        self._status_timer = self.create_timer(
            1.0 / status_rate,
            self._publish_all_station_statuses,
            callback_group=self._cb_group,
        )
        self._publish_all_station_statuses()

    # ------------------------------------------------------------------
    # Subscriptions & Status Publishing
    # ------------------------------------------------------------------
    def _on_joint_state(self, station_id: str, msg: JointState) -> None:
        runtime = self._stations[station_id]
        jnames = (
            runtime.niel_profile.joint_names
            if runtime.niel_profile is not None
            else runtime.config.joint_names
        )
        jlimits = (
            runtime.niel_profile.joint_limits
            if runtime.niel_profile is not None
            else runtime.config.joint_limits
        )
        try:
            ordered = reorder_joint_vector(msg.name, msg.position, jnames)
        except ValueError:
            return
        # Clamp tiny physics solver overshoots into exact URDF/SDF bounds.
        clamped = tuple(
            min(max(val, lo), hi)
            for val, (lo, hi) in zip(ordered, jlimits, strict=True)
        )
        runtime.latest_positions = clamped

    def _on_dyn_joint_state(self, station_id: str, msg: DynamicJointState) -> None:
        runtime = self._stations[station_id]
        states = extract_gripper_states(msg.joint_names, msg.interface_values)
        if states is not None:
            runtime.latest_gripper_states = states

    def _on_safety_status(self, msg: SafetyStatus) -> None:
        with self._safety_lock:
            previously_active = self._estop_active
            self._latest_safety_status = msg
            self._estop_active = bool(msg.estop_active)

        if msg.estop_active and not previously_active:
            self.get_logger().error(
                f'E-STOP ACTIVE ({msg.active_veto_reason}) — halting active manipulation stations!'
            )
            for sid, runtime in self._stations.items():
                if runtime.niel_profile is not None:
                    runtime.niel_arm_ready = False
                if runtime.active_motion:
                    self._command_hold_position(runtime)
                    self._set_station_status(
                        runtime,
                        state='ESTOP_ABORTED',
                        detail=f'E-Stop triggered: {msg.active_veto_reason}',
                    )
                    self.get_logger().warn(
                        f'Station "{sid}" commanded to hold current pose due to E-Stop.'
                    )

    def _is_estop_active(self) -> bool:
        with self._safety_lock:
            return self._estop_active

    def _is_interlock_clear(self, station_cfg: StationConfig) -> tuple[bool, str]:
        with self._safety_lock:
            status = self._latest_safety_status
        if status is None:
            return True, ''
        if status.estop_active:
            return False, f'E-Stop active ({status.active_veto_reason})'
        if station_cfg.interlock_field and hasattr(status, station_cfg.interlock_field):
            if not bool(getattr(status, station_cfg.interlock_field)):
                return (
                    False,
                    f'Interlock {station_cfg.interlock_field} not clear '
                    f'({status.active_veto_reason})',
                )
        return True, ''

    def _publish_station_status(self, runtime: StationRuntime) -> None:
        msg = StationStatus()
        msg.stamp = self.get_clock().now().to_msg()
        msg.station_id = runtime.config.station_id
        msg.state = runtime.state
        msg.current_action = runtime.current_action
        msg.current_part_id = runtime.current_part_id
        msg.progress = float(runtime.progress)
        msg.detail = runtime.detail
        self._station_status_pub.publish(msg)

    def _publish_all_station_statuses(self) -> None:
        for runtime in self._stations.values():
            self._publish_station_status(runtime)

    def _set_station_status(
        self,
        runtime: StationRuntime,
        *,
        state: str | None = None,
        current_action: str | None = None,
        current_part_id: str | None = None,
        progress: float | None = None,
        detail: str | None = None,
    ) -> None:
        if state is not None:
            runtime.state = state
        if current_action is not None:
            runtime.current_action = current_action
        if current_part_id is not None:
            runtime.current_part_id = current_part_id
        if progress is not None:
            runtime.progress = max(0.0, min(1.0, float(progress)))
        if detail is not None:
            runtime.detail = detail
        self._publish_station_status(runtime)

    # ------------------------------------------------------------------
    # ROS 2 Service Helpers (Fail-Closed Safety & Workpiece Twin)
    # ------------------------------------------------------------------
    def _call_service_sync(
        self, client: Any, request: Any, timeout_sec: float
    ) -> tuple[bool, Any, str]:
        if not client.wait_for_service(timeout_sec=timeout_sec):
            return False, None, f'service "{client.srv_name}" unavailable after {timeout_sec:.1f}s'

        future = client.call_async(request)
        done_event = threading.Event()
        future.add_done_callback(lambda _f: done_event.set())
        if not done_event.wait(timeout=timeout_sec):
            future.cancel()
            return False, None, f'service "{client.srv_name}" timed out after {timeout_sec:.1f}s'

        try:
            response = future.result()
        except Exception as exc:
            return False, None, f'service "{client.srv_name}" raised exception: {exc}'
        return True, response, ''

    def _authorize_motion(
        self,
        runtime: StationRuntime,
        operation: str,
        part_id: str,
        speed_scale: float,
    ) -> tuple[bool, str]:
        if self._is_estop_active():
            return False, 'Rejected: global E-Stop is active'

        if not self._require_safety_auth:
            interlock_ok, interlock_reason = self._is_interlock_clear(runtime.config)
            if not interlock_ok:
                return False, f'Rejected: {interlock_reason}'
            return True, 'Safety authorization bypassed by parameter'

        req = AuthorizeAction.Request()
        req.requester = f'manipulation_{runtime.config.station_id}'
        req.action_type = operation
        req.target_zone = runtime.config.station_id
        req.part_id = part_id
        req.payload_json = json.dumps(
            {
                'robot_name': runtime.config.robot_name,
                'operation': operation,
                'speed_scale': round(speed_scale, 3),
            }
        )
        ok, resp, err = self._call_service_sync(
            self._safety_auth_client, req, self._safety_auth_timeout
        )
        if not ok or resp is None:
            return False, f'Fail-closed safety veto: {err}'
        if not resp.authorized:
            return False, f'Safety supervisor denied action: {resp.reason}'
        return True, f'Authorized (token={resp.token_id})'

    def _update_workpiece(
        self,
        part_id: str,
        action: WorkpieceAction,
    ) -> tuple[bool, str]:
        if not part_id:
            return True, 'No part_id specified; skipping workpiece twin update'

        req = AttachWorkpiece.Request()
        req.command = action.command
        req.part_id = part_id
        req.batch_id = ''
        req.holder = action.holder
        req.stage = action.stage
        req.quality_status = action.quality_status
        req.simulated_defect = action.simulated_defect
        req.defect_type = action.defect_type

        ok, resp, err = self._call_service_sync(
            self._workpiece_client, req, self._workpiece_timeout
        )
        if not ok or resp is None:
            msg = f'Workpiece twin update failed ({action.command} -> {action.holder}): {err}'
            if self._strict_workpiece_twin:
                return False, msg
            self.get_logger().warn(msg)
            return True, msg
        if not resp.success:
            msg = (
                f'Workpiece twin rejected {action.command} for "{part_id}": '
                f'{resp.message}'
            )
            if self._strict_workpiece_twin:
                return False, msg
            self.get_logger().warn(msg)
            return True, msg
        return True, resp.message

    # ------------------------------------------------------------------
    # Motion & Gripper Primitives
    # ------------------------------------------------------------------
    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _wait_duration(
        self,
        duration_sec: float,
        goal_handle: Any | None = None,
    ) -> tuple[bool, str]:
        """Clock-aware wait supporting sim_time, immediate E-Stop abort, and cancellation."""
        if duration_sec <= 0.0:
            return True, ''

        start_ros = self._now_sec()
        start_wall = time.monotonic()
        # Guard against dead /clock in offline setups when sim_time is not progressing.
        max_wall_guard = max(duration_sec * 10.0 + 10.0, 30.0)

        while rclpy.ok():
            if self._is_estop_active():
                return False, 'Aborted: E-Stop active'
            if goal_handle is not None and goal_handle.is_cancel_requested:
                return False, 'Canceled by client request'

            elapsed_ros = self._now_sec() - start_ros
            if elapsed_ros >= duration_sec:
                return True, ''

            if (time.monotonic() - start_wall) > max_wall_guard:
                return False, (
                    f'Timed out waiting {duration_sec:.2f}s on ROS clock '
                    f'(elapsed={elapsed_ros:.2f}s)'
                )

            time.sleep(0.02)

        return False, 'ROS node shutting down'

    def _resolve_start_positions(
        self, runtime: StationRuntime
    ) -> tuple[tuple[float, ...] | None, str]:
        if runtime.latest_positions is not None:
            return runtime.latest_positions, ''

        deadline = time.monotonic() + self._joint_state_timeout
        while rclpy.ok() and runtime.latest_positions is None and time.monotonic() < deadline:
            if self._is_estop_active():
                return None, 'Aborted: E-Stop active while waiting for joint_states'
            time.sleep(0.02)

        if runtime.latest_positions is not None:
            return runtime.latest_positions, ''

        if self._require_joint_feedback:
            return (
                None,
                f'No joint_states received on /{runtime.config.robot_name}/joint_states '
                f'within {self._joint_state_timeout:.1f}s',
            )

        fallback = runtime.last_commanded_positions or runtime.config.waypoints['home']
        self.get_logger().warn(
            f'Station "{runtime.config.station_id}": no live joint_states on '
            f'/{runtime.config.robot_name}/joint_states; using fallback pose '
            f'(require_joint_state_feedback=False).'
        )
        return fallback, ''

    def _to_ros_trajectory(
        self,
        joint_names: Sequence[str],
        samples: Sequence[TrajectoryPoint],
    ) -> JointTrajectory:
        msg = JointTrajectory()
        msg.joint_names = list(joint_names)
        for sample in samples:
            pt = JointTrajectoryPoint()
            pt.positions = list(sample.positions)
            pt.velocities = list(sample.velocities)
            pt.accelerations = list(sample.accelerations)
            sec, nanosec = seconds_to_sec_nanosec(sample.time_from_start)
            pt.time_from_start.sec = sec
            pt.time_from_start.nanosec = nanosec
            msg.points.append(pt)
        return msg

    def _command_hold_position(self, runtime: StationRuntime) -> None:
        if runtime.niel_profile is not None:
            gh = runtime.active_niel_goal_handle
            if gh is not None:
                try:
                    gh.cancel_goal_async()
                except Exception:
                    pass
            return
        hold_q = runtime.latest_positions or runtime.last_commanded_positions
        if hold_q is None:
            return
        samples = generate_min_jerk_trajectory(
            hold_q, hold_q, duration_sec=0.1, rate_hz=self._trajectory_rate_hz
        )
        runtime.traj_pub.publish(
            self._to_ros_trajectory(runtime.config.joint_names, samples)
        )
        runtime.last_commanded_positions = hold_q

    def _ensure_niel_arm_ready(self, runtime: StationRuntime) -> tuple[bool, str]:
        assert runtime.niel_profile is not None
        nprofile = runtime.niel_profile
        if runtime.niel_arm_ready and runtime.niel_action_client.server_is_ready():
            return True, ''

        ok, list_resp, err = self._call_service_sync(
            runtime.niel_list_ctrl_client,
            ListControllers.Request(),
            self._niel_ctrl_timeout_sec,
        )
        if not ok or list_resp is None:
            return False, f'{nprofile.namespace} controller_manager unavailable: {err}'

        arm_state = next(
            (c.state for c in list_resp.controller if c.name == 'arm_controller'),
            None,
        )
        if arm_state is None:
            return False, f'{nprofile.namespace}/arm_controller not loaded'

        if arm_state != 'active':
            if (
                runtime.niel_start_pq_client is not None
                and StartPointQueueMode is not None
                and runtime.niel_start_pq_client.wait_for_service(timeout_sec=5.0)
            ):
                ok_pq, pq_resp, pq_err = self._call_service_sync(
                    runtime.niel_start_pq_client,
                    StartPointQueueMode.Request(),
                    5.0,
                )
                if ok_pq and pq_resp is not None and pq_resp.result_code.value == 102:
                    if runtime.niel_reset_err_client is not None and ResetError is not None:
                        self._call_service_sync(
                            runtime.niel_reset_err_client, ResetError.Request(), 3.0
                        )
                    ok_pq, pq_resp, pq_err = self._call_service_sync(
                        runtime.niel_start_pq_client,
                        StartPointQueueMode.Request(),
                        5.0,
                    )
                if not ok_pq or pq_resp is None:
                    return False, f'{nprofile.namespace} start_point_queue_mode failed: {pq_err}'
                if pq_resp.result_code.value != 1:
                    return (
                        False,
                        f'{nprofile.namespace} start_point_queue_mode returned '
                        f'{pq_resp.result_code.value}: {pq_resp.message}',
                    )

            sw_req = SwitchController.Request()
            sw_req.activate_controllers = ['arm_controller']
            sw_req.strictness = SwitchController.Request.STRICT
            sw_req.timeout.sec = 5
            ok_sw, sw_resp, sw_err = self._call_service_sync(
                runtime.niel_switch_ctrl_client, sw_req, 10.0
            )
            if not ok_sw or sw_resp is None or not sw_resp.ok:
                return (
                    False,
                    f'{nprofile.namespace} failed to activate arm_controller: {sw_err}',
                )

        if not runtime.niel_action_client.wait_for_server(timeout_sec=10.0):
            return False, f'Action server {nprofile.action_name} unavailable'

        runtime.niel_arm_ready = True
        self.get_logger().info(
            f'Activated {nprofile.namespace}/arm_controller ({nprofile.action_name})'
        )
        return True, ''

    def _wait_niel_gripper_states(
        self,
        runtime: StationRuntime,
        pred,
        timeout_sec: float,
        values: list[float] | None,
        goal_handle: Any,
    ) -> tuple[bool, str]:
        deadline = time.monotonic() + timeout_sec
        last_send = 0.0
        while rclpy.ok() and time.monotonic() < deadline:
            if self._is_estop_active():
                return False, 'Aborted: E-Stop active'
            if goal_handle is not None and goal_handle.is_cancel_requested:
                return False, 'Canceled by client request'
            if values is not None and (time.monotonic() - last_send) >= 0.2:
                runtime.niel_gripper_pub.publish(Float64MultiArray(data=values))
                last_send = time.monotonic()
            st = runtime.latest_gripper_states
            if st is not None and pred(st):
                return True, ''
            time.sleep(0.03)
        return False, 'Timed out waiting for Niel gripper_controller state transition'

    def _publish_niel_gripper(
        self,
        runtime: StationRuntime,
        action: str,
        goal_handle: Any,
    ) -> tuple[bool, str]:
        assert runtime.niel_profile is not None
        req_name = 'open' if action == 'open' else 'close'
        released = gripper_command_vector(None)
        pulsed = gripper_command_vector(req_name)

        if runtime.latest_gripper_states is not None:
            if is_gripper_flag_set(runtime.latest_gripper_states, req_name):
                ok, err = self._wait_niel_gripper_states(
                    runtime,
                    lambda s: not is_gripper_flag_set(s, req_name),
                    self._niel_gripper_timeout_sec,
                    released,
                    goal_handle,
                )
                if not ok:
                    return False, err

            ok, err = self._wait_niel_gripper_states(
                runtime,
                lambda s: is_gripper_flag_set(s, req_name),
                self._niel_gripper_timeout_sec,
                pulsed,
                goal_handle,
            )
            if not ok:
                return False, err

            hold_end = time.monotonic() + self._niel_gripper_hold_sec
            while rclpy.ok() and time.monotonic() < hold_end:
                if self._is_estop_active():
                    runtime.niel_gripper_pub.publish(Float64MultiArray(data=released))
                    return False, 'Aborted: E-Stop active'
                time.sleep(0.03)

            ok, err = self._wait_niel_gripper_states(
                runtime,
                lambda s: not any(is_gripper_flag_set(s, n) for n in NIEL_GRIPPER_REQUESTS),
                self._niel_gripper_timeout_sec,
                released,
                goal_handle,
            )
            if not ok:
                runtime.niel_gripper_pub.publish(Float64MultiArray(data=released))
                return False, err
        else:
            runtime.niel_gripper_pub.publish(Float64MultiArray(data=pulsed))
            time.sleep(0.15)
            runtime.niel_gripper_pub.publish(Float64MultiArray(data=released))

        wait_after = max(
            0.0,
            max(float(runtime.config.gripper.actuation_wait_sec), self._min_gripper_wait_sec)
            - self._niel_gripper_hold_sec,
        )
        if wait_after > 0.0:
            return self._wait_duration(wait_after, goal_handle=goal_handle)
        return True, ''

    def _publish_gripper(
        self,
        runtime: StationRuntime,
        action: str,
        goal_handle: Any,
    ) -> tuple[bool, str]:
        if runtime.niel_profile is not None:
            return self._publish_niel_gripper(runtime, action, goal_handle)

        target_m = (
            max(float(runtime.config.gripper.open_position_m), 0.044)
            if action == 'open'
            else float(runtime.config.gripper.close_position_m)
        )
        msg = Float64()
        msg.data = float(target_m)
        for idx in range(self._gripper_repeats):
            if self._is_estop_active():
                return False, 'Aborted: E-Stop active'
            if goal_handle.is_cancel_requested:
                return False, 'Canceled by client request'
            runtime.gripper_pub.publish(msg)
            if idx + 1 < self._gripper_repeats:
                time.sleep(0.05)

        return self._wait_duration(
            max(float(runtime.config.gripper.actuation_wait_sec), self._min_gripper_wait_sec),
            goal_handle=goal_handle,
        )

    def _execute_niel_trajectory_segment(
        self,
        runtime: StationRuntime,
        q_target_scenario: tuple[float, ...],
        nominal_duration_sec: float,
        speed_scale: float,
        goal_handle: Any,
    ) -> tuple[bool, str]:
        assert runtime.niel_profile is not None
        nprofile = runtime.niel_profile
        ready_ok, ready_err = self._ensure_niel_arm_ready(runtime)
        if not ready_ok:
            return False, ready_err

        q_start, start_err = self._resolve_start_positions(runtime)
        if q_start is None:
            return False, start_err

        q_target = scenario_to_niel_joints(runtime.config.station_id, q_target_scenario)
        max_delta = max(abs(t - s) for s, t in zip(q_start, q_target, strict=True))
        if max_delta < 1e-3:
            runtime.last_commanded_positions = q_target
            return True, ''

        scaled_duration = max(0.35, nominal_duration_sec / speed_scale)
        min_safe_duration = min_duration_for_velocity_limits(
            q_start,
            q_target,
            nprofile.velocity_limits,
            safety_factor=self._niel_vel_safety,
            min_duration_sec=0.35,
        )
        effective_duration = max(scaled_duration, min_safe_duration)
        if max_delta > 0.8:
            effective_duration = max(effective_duration, 2.4)

        sample_rate_hz = min(self._trajectory_rate_hz, 180.0 / max(0.5, effective_duration))
        sample_rate_hz = max(15.0, sample_rate_hz)
        samples = generate_min_jerk_trajectory(
            q_start,
            q_target,
            duration_sec=effective_duration,
            rate_hz=sample_rate_hz,
        )
        check = validate_trajectory_limits(
            samples,
            nprofile.joint_limits,
            nprofile.velocity_limits,
            joint_names=nprofile.joint_names,
            require_velocities=True,
            require_strictly_increasing_time=True,
        )
        if not check.valid:
            return False, f'Generated Niel trajectory failed validation: {check.reason}'

        ros_traj = self._to_ros_trajectory(nprofile.joint_names, samples[1:])
        ros_traj.header.stamp.sec = 0
        ros_traj.header.stamp.nanosec = 0

        goal_msg = FollowJointTrajectory.Goal()
        goal_msg.trajectory = ros_traj
        goal_msg.goal_time_tolerance.sec = 2
        goal_msg.goal_time_tolerance.nanosec = 0

        send_fut = runtime.niel_action_client.send_goal_async(goal_msg)
        accept_deadline = time.monotonic() + 5.0
        while rclpy.ok() and not send_fut.done() and time.monotonic() < accept_deadline:
            if self._is_estop_active():
                return False, 'Aborted: E-Stop active'
            if goal_handle is not None and goal_handle.is_cancel_requested:
                return False, 'Canceled by client request'
            time.sleep(0.02)

        if not send_fut.done():
            return False, f'{nprofile.action_name} goal acceptance timed out'
        client_gh = send_fut.result()
        if client_gh is None or not client_gh.accepted:
            runtime.niel_arm_ready = False
            return False, f'{nprofile.action_name} rejected trajectory goal'

        runtime.active_niel_goal_handle = client_gh
        runtime.last_commanded_positions = q_target
        res_fut = client_gh.get_result_async()
        wait_timeout = max(effective_duration * 6.0 + 15.0, 35.0)
        res_deadline = time.monotonic() + wait_timeout

        try:
            while rclpy.ok() and not res_fut.done() and time.monotonic() < res_deadline:
                if self._is_estop_active():
                    client_gh.cancel_goal_async()
                    return False, 'Aborted: E-Stop active'
                if goal_handle is not None and goal_handle.is_cancel_requested:
                    client_gh.cancel_goal_async()
                    return False, 'Canceled by client request'
                time.sleep(0.02)
        finally:
            runtime.active_niel_goal_handle = None

        if not res_fut.done():
            client_gh.cancel_goal_async()
            runtime.niel_arm_ready = False
            return False, f'{nprofile.action_name} timed out after {wait_timeout:.1f}s'

        wrapped_res = res_fut.result()
        if wrapped_res is None or wrapped_res.status != GoalStatus.STATUS_SUCCEEDED:
            status_code = getattr(wrapped_res, 'status', -1)
            err_code = getattr(getattr(wrapped_res, 'result', None), 'error_code', -1)
            err_str = getattr(getattr(wrapped_res, 'result', None), 'error_string', '')
            if status_code == GoalStatus.STATUS_CANCELED:
                return False, 'Canceled by client request'
            runtime.niel_arm_ready = False
            return (
                False,
                f'{nprofile.action_name} failed (status={status_code}, error_code={err_code} {err_str})',
            )

        # Wait briefly for position servo exp(-K_p*t) settle onto exact grasp/place target
        if runtime.latest_positions is not None:
            tight_tol = min(self._joint_convergence_tol, 0.008)
            settle_deadline = time.monotonic() + 2.0
            max_err = max(abs(a - b) for a, b in zip(runtime.latest_positions, q_target, strict=True))
            while rclpy.ok() and max_err > tight_tol and time.monotonic() < settle_deadline:
                if self._is_estop_active():
                    return False, 'Aborted: E-Stop active'
                cur_q = runtime.latest_positions
                if cur_q is None:
                    break
                max_err = max(abs(a - b) for a, b in zip(cur_q, q_target, strict=True))
                if max_err <= tight_tol:
                    break
                time.sleep(0.02)
            runtime.last_tracking_error_rad = float(max_err)

        return True, ''

    def _execute_trajectory_segment(
        self,
        runtime: StationRuntime,
        q_target: tuple[float, ...],
        nominal_duration_sec: float,
        speed_scale: float,
        goal_handle: Any,
    ) -> tuple[bool, str]:
        if runtime.niel_profile is not None:
            return self._execute_niel_trajectory_segment(
                runtime, q_target, nominal_duration_sec, speed_scale, goal_handle
            )
        q_start, start_err = self._resolve_start_positions(runtime)
        if q_start is None:
            return False, start_err

        max_delta = max(
            abs(t - s) for s, t in zip(q_start, q_target, strict=True)
        )
        if max_delta < 1e-3:
            effective_duration = min(max(0.1, nominal_duration_sec / speed_scale), 0.2)
        else:
            scaled_duration = max(0.1, nominal_duration_sec / speed_scale)
            min_safe_duration = min_duration_for_velocity_limits(
                q_start,
                q_target,
                runtime.config.velocity_limits,
                safety_factor=0.90,
                min_duration_sec=0.1,
            )
            effective_duration = max(scaled_duration, min_safe_duration)

        samples = generate_min_jerk_trajectory(
            q_start,
            q_target,
            duration_sec=effective_duration,
            rate_hz=self._trajectory_rate_hz,
        )
        check = validate_trajectory_limits(
            samples,
            runtime.config.joint_limits,
            runtime.config.velocity_limits,
            joint_names=runtime.config.joint_names,
            require_velocities=True,
            require_strictly_increasing_time=True,
        )
        if not check.valid:
            return False, f'Generated trajectory failed safety validation: {check.reason}'

        runtime.traj_pub.publish(
            self._to_ros_trajectory(runtime.config.joint_names, samples)
        )
        runtime.last_commanded_positions = q_target

        ok, wait_msg = self._wait_duration(effective_duration, goal_handle=goal_handle)
        if not ok:
            self._command_hold_position(runtime)
            return False, wait_msg

        # Closed-loop ROS 2 /<robot>/joint_states PID convergence check before next step / gripper actuation
        if runtime.latest_positions is not None:
            settle_deadline = self._now_sec() + self._joint_settle_timeout
            max_err = max(
                abs(a - b) for a, b in zip(runtime.latest_positions, q_target, strict=True)
            )
            while self._now_sec() < settle_deadline:
                if self._is_estop_active():
                    self._command_hold_position(runtime)
                    return False, 'Aborted: E-Stop active'
                if goal_handle is not None and goal_handle.is_cancel_requested:
                    self._command_hold_position(runtime)
                    return False, 'Canceled by client request'
                cur_q = runtime.latest_positions
                if cur_q is None:
                    break
                max_err = max(abs(a - b) for a, b in zip(cur_q, q_target, strict=True))
                if max_err <= self._joint_convergence_tol:
                    break
                time.sleep(0.015)
            runtime.last_tracking_error_rad = float(max_err)
            if max_err > self._joint_convergence_tol:
                warn_msg = (
                    f'Joint convergence residual on /{runtime.config.robot_name}/joint_states: '
                    f'max|q_actual - q_cmd|={max_err:.4f} rad > tol={self._joint_convergence_tol:.4f} rad'
                )
                if self._strict_joint_convergence:
                    self._command_hold_position(runtime)
                    return False, warn_msg
                self.get_logger().warning(warn_msg)
        return True, ''

    # ------------------------------------------------------------------
    # Action Server Callbacks
    # ------------------------------------------------------------------
    def _handle_goal(
        self, station_id: str, goal_request: ExecuteManipulation.Goal
    ) -> GoalResponse:
        runtime = self._stations[station_id]
        if goal_request.station_id and goal_request.station_id != station_id:
            self.get_logger().warn(
                f'Rejecting goal for station "{goal_request.station_id}" on '
                f'"{station_id}" action server.'
            )
            return GoalResponse.REJECT

        if goal_request.operation not in runtime.config.operations:
            self.get_logger().warn(
                f'Rejecting unknown operation "{goal_request.operation}" on '
                f'station "{station_id}". Available: {sorted(runtime.config.operations.keys())}'
            )
            return GoalResponse.REJECT

        if self._is_estop_active():
            self.get_logger().warn(
                f'Rejecting goal "{goal_request.operation}" on "{station_id}": E-Stop active.'
            )
            return GoalResponse.REJECT

        return GoalResponse.ACCEPT

    def _handle_cancel(self, _goal_handle: Any) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _execute_goal(
        self, station_id: str, goal_handle: Any
    ) -> ExecuteManipulation.Result:
        runtime = self._stations[station_id]
        goal: ExecuteManipulation.Goal = goal_handle.request
        result = ExecuteManipulation.Result()
        start_time = self._now_sec()

        speed_scale = float(goal.speed_scale)
        if speed_scale <= 0.0:
            speed_scale = self._default_speed_scale
        speed_scale = max(0.1, min(2.0, speed_scale))

        with runtime.lock:
            auth_ok, auth_reason = self._authorize_motion(
                runtime, goal.operation, goal.part_id, speed_scale
            )
            if not auth_ok:
                self._set_station_status(
                    runtime,
                    state='ESTOP_ABORTED' if self._is_estop_active() else 'BLOCKED',
                    current_action=goal.operation,
                    current_part_id=goal.part_id,
                    progress=0.0,
                    detail=auth_reason,
                )
                goal_handle.abort()
                result.success = False
                result.message = auth_reason
                result.duration_sec = float(max(0.0, self._now_sec() - start_time))
                return result

            steps: tuple[OperationStep, ...] = runtime.config.operations[goal.operation]
            total_steps = len(steps)
            runtime.active_motion = True
            self._set_station_status(
                runtime,
                state='EXECUTING',
                current_action=goal.operation,
                current_part_id=goal.part_id,
                progress=0.0,
                detail=f'Starting {goal.operation} ({auth_reason})',
            )

            try:
                for idx, step in enumerate(steps):
                    if self._is_estop_active():
                        self._command_hold_position(runtime)
                        self._set_station_status(
                            runtime,
                            state='ESTOP_ABORTED',
                            detail=f'E-Stop aborted {goal.operation} at phase {step.phase}',
                        )
                        goal_handle.abort()
                        result.success = False
                        result.message = f'Aborted: E-Stop active during phase "{step.phase}"'
                        result.duration_sec = float(max(0.0, self._now_sec() - start_time))
                        return result

                    if goal_handle.is_cancel_requested:
                        self._command_hold_position(runtime)
                        self._set_station_status(
                            runtime,
                            state='IDLE',
                            current_action='',
                            current_part_id='',
                            progress=0.0,
                            detail=f'Canceled {goal.operation} at phase {step.phase}',
                        )
                        goal_handle.canceled()
                        result.success = False
                        result.message = f'Canceled during phase "{step.phase}"'
                        result.duration_sec = float(max(0.0, self._now_sec() - start_time))
                        return result

                    step_progress = idx / max(1, total_steps)
                    fb = ExecuteManipulation.Feedback()
                    fb.phase = step.phase
                    fb.progress = float(step_progress)
                    goal_handle.publish_feedback(fb)
                    self._set_station_status(
                        runtime,
                        state='EXECUTING',
                        progress=step_progress,
                        detail=f'{goal.operation}: {step.phase}',
                    )

                    # 1) Joint motion (if waypoint specified)
                    if step.waypoint is not None:
                        target_q = runtime.config.waypoints[step.waypoint]
                        ok, err_msg = self._execute_trajectory_segment(
                            runtime,
                            target_q,
                            step.duration_sec,
                            speed_scale,
                            goal_handle,
                        )
                        if not ok:
                            is_cancel = 'Canceled' in err_msg
                            self._set_station_status(
                                runtime,
                                state=(
                                    'ESTOP_ABORTED'
                                    if self._is_estop_active()
                                    else ('IDLE' if is_cancel else 'ERROR')
                                ),
                                detail=err_msg,
                            )
                            if is_cancel:
                                goal_handle.canceled()
                            else:
                                goal_handle.abort()
                            result.success = False
                            result.message = err_msg
                            result.duration_sec = float(
                                max(0.0, self._now_sec() - start_time)
                            )
                            return result

                    # 2) Gripper actuation (if specified)
                    if step.gripper is not None:
                        ok, err_msg = self._publish_gripper(
                            runtime, step.gripper, goal_handle
                        )
                        if not ok:
                            is_cancel = 'Canceled' in err_msg
                            self._set_station_status(
                                runtime,
                                state=(
                                    'ESTOP_ABORTED'
                                    if self._is_estop_active()
                                    else ('IDLE' if is_cancel else 'ERROR')
                                ),
                                detail=err_msg,
                            )
                            if is_cancel:
                                goal_handle.canceled()
                            else:
                                goal_handle.abort()
                            result.success = False
                            result.message = err_msg
                            result.duration_sec = float(
                                max(0.0, self._now_sec() - start_time)
                            )
                            return result

                    # 3) Workpiece twin attachment / stage / rework update (if specified)
                    if step.workpiece is not None:
                        ok, wp_msg = self._update_workpiece(
                            goal.part_id, step.workpiece
                        )
                        if not ok:
                            self._set_station_status(
                                runtime,
                                state='ERROR',
                                detail=wp_msg,
                            )
                            goal_handle.abort()
                            result.success = False
                            result.message = wp_msg
                            result.duration_sec = float(
                                max(0.0, self._now_sec() - start_time)
                            )
                            return result

                # Completed all steps successfully.
                fb = ExecuteManipulation.Feedback()
                fb.phase = 'completed'
                fb.progress = 1.0
                goal_handle.publish_feedback(fb)

                elapsed = float(max(0.0, self._now_sec() - start_time))
                self._set_station_status(
                    runtime,
                    state='IDLE',
                    current_action='',
                    current_part_id='',
                    progress=1.0,
                    detail=f'Completed {goal.operation} in {elapsed:.2f}s',
                )
                goal_handle.succeed()
                result.success = True
                result.message = (
                    f'{station_id}: completed {goal.operation} '
                    f'for part "{goal.part_id or "none"}"'
                )
                result.duration_sec = elapsed
                return result
            finally:
                runtime.active_motion = False
                if self._require_safety_auth and self._safety_auth_client.service_is_ready():
                    rel_req = AuthorizeAction.Request()
                    rel_req.requester = f'manipulation_{runtime.config.station_id}'
                    rel_req.action_type = 'release_lock'
                    rel_req.target_zone = runtime.config.station_id
                    rel_req.part_id = goal.part_id
                    rel_req.payload_json = runtime.config.station_id
                    try:
                        self._safety_auth_client.call_async(rel_req)
                    except Exception:
                        pass


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ManipulationStationNode()
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
