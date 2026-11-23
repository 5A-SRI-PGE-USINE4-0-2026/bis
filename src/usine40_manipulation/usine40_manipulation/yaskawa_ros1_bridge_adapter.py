#!/usr/bin/env python3
"""ROS 2 Jazzy <-> ROS 1 `ros_yaskawa_hc10` (MotoROS) parity bridge adapter.

Exposes exact `ros_yaskawa_hc10` namespaces (`/yaskawa_LEFT` -> `yaskawa_hc10dt_1`,
`/yaskawa_RIGHT` -> `yaskawa_hc10_1`) backed by Gazebo Harmonic robots:
  - /{ns}/joint_states             (sensor_msgs/msg/JointState)
  - /{ns}/joint_path_command       (trajectory_msgs/msg/JointTrajectory)
  - /{ns}/robot_enable             (std_srvs/srv/Trigger)
  - /{ns}/robot_disable            (std_srvs/srv/Trigger)
  - /{ns}/stop_motion              (std_srvs/srv/Trigger)
  - /{ns}/joint_trajectory_action  (control_msgs/action/FollowJointTrajectory)

All robot mappings, controller IPs, and tolerances are loaded from
`config/ros1_bridge_mapping.yaml` (overrideable via ROS 2 parameters; zero
hardcoded IPs in Python code).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import threading
import time
from typing import Any, Sequence

from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from usine40_interfaces.msg import SafetyStatus

from usine40_manipulation.trajectory_utils import (
    TrajectoryPoint,
    seconds_to_sec_nanosec,
)
from usine40_manipulation.yaskawa_bridge_core import (
    YaskawaMotoRosChannel,
    load_ros1_bridge_mapping,
)


@dataclass
class AdapterChannelRuntime:
    """ROS 2 pubs/subs/services/action server bound to one YaskawaMotoRosChannel."""

    channel: YaskawaMotoRosChannel
    gz_traj_pub: Any
    ns_joint_state_pub: Any
    gz_joint_state_sub: Any
    ns_path_cmd_sub: Any
    srv_enable: Any
    srv_disable: Any
    srv_stop: Any
    action_server: Any
    lock: threading.Lock = field(default_factory=threading.Lock)
    abort_event: threading.Event = field(default_factory=threading.Event)
    latest_velocities: tuple[float, ...] = field(default_factory=lambda: (0.0,) * 6)
    latest_efforts: tuple[float, ...] = field(default_factory=lambda: (0.0,) * 6)


class YaskawaRos1BridgeAdapterNode(Node):
    """Exact `ros_yaskawa_hc10` MotoROS interface adapter for `/yaskawa_LEFT` & `/yaskawa_RIGHT`."""

    def __init__(self) -> None:
        super().__init__('yaskawa_ros1_bridge_adapter')

        self.declare_parameter('bridge_mapping_config', '')
        self.declare_parameter('auto_enable', False)
        self.declare_parameter('start_position_tolerance_rad', -1.0)
        self.declare_parameter('safety_status_topic', '/usine40/safety/status')

        cfg_path = str(self.get_parameter('bridge_mapping_config').value).strip()
        bridge_cfg = load_ros1_bridge_mapping(cfg_path or None)

        auto_enable_param = bool(self.get_parameter('auto_enable').value)
        initial_enabled = auto_enable_param or bridge_cfg.auto_enable

        tol_param = float(self.get_parameter('start_position_tolerance_rad').value)
        start_tol = (
            tol_param if tol_param >= 0.0 else bridge_cfg.start_position_tolerance_rad
        )

        self._trajectory_rate_hz = bridge_cfg.trajectory_rate_hz
        self._cb_group = ReentrantCallbackGroup()

        safety_topic = str(self.get_parameter('safety_status_topic').value)
        self._safety_sub = self.create_subscription(
            SafetyStatus,
            safety_topic,
            self._on_safety_status,
            10,
            callback_group=self._cb_group,
        )

        self._channels: dict[str, AdapterChannelRuntime] = {}
        for ns, mapping in bridge_cfg.robots.items():
            channel = YaskawaMotoRosChannel(
                mapping=mapping,
                joint_names=bridge_cfg.joint_names,
                joint_limits=bridge_cfg.joint_limits,
                velocity_limits=bridge_cfg.velocity_limits,
                start_position_tolerance_rad=start_tol,
                joint_state_stale_sec=bridge_cfg.joint_state_stale_sec,
                initial_enabled=initial_enabled,
            )

            gz_traj_pub = self.create_publisher(
                JointTrajectory, f'/{mapping.gz_robot_name}/joint_trajectory', 10
            )
            ns_js_pub = self.create_publisher(
                JointState, f'/{ns}/joint_states', 10
            )
            gz_js_sub = self.create_subscription(
                JointState,
                f'/{mapping.gz_robot_name}/joint_states',
                lambda msg, key=ns: self._on_gz_joint_state(key, msg),
                10,
                callback_group=self._cb_group,
            )
            ns_path_sub = self.create_subscription(
                JointTrajectory,
                f'/{ns}/joint_path_command',
                lambda msg, key=ns: self._on_joint_path_command(key, msg),
                10,
                callback_group=self._cb_group,
            )
            srv_enable = self.create_service(
                Trigger,
                f'/{ns}/robot_enable',
                lambda req, resp, key=ns: self._on_robot_enable(key, req, resp),
                callback_group=self._cb_group,
            )
            srv_disable = self.create_service(
                Trigger,
                f'/{ns}/robot_disable',
                lambda req, resp, key=ns: self._on_robot_disable(key, req, resp),
                callback_group=self._cb_group,
            )
            srv_stop = self.create_service(
                Trigger,
                f'/{ns}/stop_motion',
                lambda req, resp, key=ns: self._on_stop_motion(key, req, resp),
                callback_group=self._cb_group,
            )
            action_server = ActionServer(
                self,
                FollowJointTrajectory,
                f'/{ns}/joint_trajectory_action',
                execute_callback=lambda gh, key=ns: self._execute_fjt_goal(key, gh),
                goal_callback=lambda req, key=ns: self._handle_fjt_goal(key, req),
                cancel_callback=self._handle_fjt_cancel,
                callback_group=self._cb_group,
            )

            self._channels[ns] = AdapterChannelRuntime(
                channel=channel,
                gz_traj_pub=gz_traj_pub,
                ns_joint_state_pub=ns_js_pub,
                gz_joint_state_sub=gz_js_sub,
                ns_path_cmd_sub=ns_path_sub,
                srv_enable=srv_enable,
                srv_disable=srv_disable,
                srv_stop=srv_stop,
                action_server=action_server,
            )
            self.get_logger().info(
                f'MotoROS parity adapter active: /{ns} <-> /{mapping.gz_robot_name} '
                f'(model={mapping.model}, controller={mapping.controller}, '
                f'enabled={initial_enabled})'
            )

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _to_ros_trajectory(
        self,
        joint_names: Sequence[str],
        points: Sequence[TrajectoryPoint],
    ) -> JointTrajectory:
        msg = JointTrajectory()
        msg.joint_names = list(joint_names)
        for pt in points:
            ros_pt = JointTrajectoryPoint()
            ros_pt.positions = list(pt.positions)
            ros_pt.velocities = list(pt.velocities)
            ros_pt.accelerations = list(pt.accelerations)
            sec, nanosec = seconds_to_sec_nanosec(pt.time_from_start)
            ros_pt.time_from_start.sec = sec
            ros_pt.time_from_start.nanosec = nanosec
            msg.points.append(ros_pt)
        return msg

    def _send_hold_stop(self, rt: AdapterChannelRuntime) -> None:
        rt.abort_event.set()
        hold_points = rt.channel.build_hold_trajectory(
            duration_sec=0.1, rate_hz=self._trajectory_rate_hz
        )
        if hold_points:
            rt.gz_traj_pub.publish(
                self._to_ros_trajectory(rt.channel.joint_names, hold_points)
            )

    # ------------------------------------------------------------------
    # Safety & JointState Mirroring
    # ------------------------------------------------------------------
    def _on_safety_status(self, msg: SafetyStatus) -> None:
        for ns, rt in self._channels.items():
            with rt.lock:
                must_stop = rt.channel.set_estop(bool(msg.estop_active))
            if must_stop:
                self._send_hold_stop(rt)
                self.get_logger().error(
                    f'/{ns}: E-Stop active ({msg.active_veto_reason}) — '
                    'disabled MotoROS channel and halted motion.'
                )

    def _on_gz_joint_state(self, ns: str, msg: JointState) -> None:
        rt = self._channels[ns]
        now_sec = self._now_sec()
        with rt.lock:
            ordered_pos = rt.channel.update_joint_state(
                msg.name, msg.position, timestamp_sec=now_sec
            )
            if ordered_pos is None:
                return

            vel_map = (
                dict(zip(msg.name, msg.velocity))
                if len(msg.velocity) == len(msg.name)
                else {}
            )
            eff_map = (
                dict(zip(msg.name, msg.effort))
                if len(msg.effort) == len(msg.name)
                else {}
            )
            ordered_vel = tuple(
                float(vel_map.get(name, 0.0)) for name in rt.channel.joint_names
            )
            ordered_eff = tuple(
                float(eff_map.get(name, 0.0)) for name in rt.channel.joint_names
            )
            rt.latest_velocities = ordered_vel
            rt.latest_efforts = ordered_eff

        mirrored = JointState()
        mirrored.header = msg.header
        mirrored.name = list(rt.channel.joint_names)
        mirrored.position = list(ordered_pos)
        mirrored.velocity = list(ordered_vel)
        mirrored.effort = list(ordered_eff)
        rt.ns_joint_state_pub.publish(mirrored)

    # ------------------------------------------------------------------
    # MotoROS Trigger Services
    # ------------------------------------------------------------------
    def _on_robot_enable(
        self, ns: str, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        rt = self._channels[ns]
        with rt.lock:
            ok, msg = rt.channel.enable()
        response.success = ok
        response.message = msg
        self.get_logger().info(msg)
        return response

    def _on_robot_disable(
        self, ns: str, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        rt = self._channels[ns]
        with rt.lock:
            ok, msg = rt.channel.disable()
        self._send_hold_stop(rt)
        response.success = ok
        response.message = msg
        self.get_logger().warn(msg)
        return response

    def _on_stop_motion(
        self, ns: str, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        rt = self._channels[ns]
        with rt.lock:
            ok, msg = rt.channel.stop_motion()
        self._send_hold_stop(rt)
        response.success = ok
        response.message = msg
        self.get_logger().info(msg)
        return response

    # ------------------------------------------------------------------
    # Topic Interface: /{ns}/joint_path_command
    # ------------------------------------------------------------------
    def _on_joint_path_command(self, ns: str, msg: JointTrajectory) -> None:
        rt = self._channels[ns]
        with rt.lock:
            decision = rt.channel.validate_and_prepare_command(
                msg.joint_names,
                msg.points,
                now_sec=self._now_sec(),
            )

        if not decision.accepted:
            self.get_logger().error(decision.reason)
            return

        if decision.action == 'STOP':
            self.get_logger().info(decision.reason)
            self._send_hold_stop(rt)
            return

        rt.abort_event.clear()
        rt.gz_traj_pub.publish(
            self._to_ros_trajectory(rt.channel.joint_names, decision.normalized_points)
        )
        self.get_logger().info(
            f'{decision.reason} Forwarded to /{rt.channel.gz_robot_name}/joint_trajectory '
            f'(duration={decision.duration_sec:.2f}s).'
        )

    # ------------------------------------------------------------------
    # Action Interface: /{ns}/joint_trajectory_action (FollowJointTrajectory)
    # ------------------------------------------------------------------
    def _handle_fjt_goal(
        self, ns: str, goal_request: FollowJointTrajectory.Goal
    ) -> GoalResponse:
        rt = self._channels[ns]
        traj = goal_request.trajectory
        with rt.lock:
            decision = rt.channel.validate_and_prepare_command(
                traj.joint_names,
                traj.points,
                now_sec=self._now_sec(),
            )
            # Validation in goal_callback should not leave in_motion stuck if goal is later skipped.
            if decision.action == 'EXECUTE':
                rt.channel.in_motion = False

        if not decision.accepted:
            self.get_logger().warn(
                f'/{ns}/joint_trajectory_action rejecting goal: {decision.reason}'
            )
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _handle_fjt_cancel(self, _goal_handle: Any) -> CancelResponse:
        return CancelResponse.ACCEPT

    @staticmethod
    def _error_code_from_name(name: str) -> int:
        return int(getattr(FollowJointTrajectory.Result, name, FollowJointTrajectory.Result.INVALID_GOAL))

    def _execute_fjt_goal(
        self, ns: str, goal_handle: Any
    ) -> FollowJointTrajectory.Result:
        rt = self._channels[ns]
        traj = goal_handle.request.trajectory
        result = FollowJointTrajectory.Result()

        with rt.lock:
            decision = rt.channel.validate_and_prepare_command(
                traj.joint_names,
                traj.points,
                now_sec=self._now_sec(),
            )

        if not decision.accepted:
            result.error_code = self._error_code_from_name(decision.error_code_name)
            result.error_string = decision.reason
            goal_handle.abort()
            return result

        if decision.action == 'STOP':
            self._send_hold_stop(rt)
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            result.error_string = decision.reason
            goal_handle.succeed()
            return result

        rt.abort_event.clear()
        rt.gz_traj_pub.publish(
            self._to_ros_trajectory(rt.channel.joint_names, decision.normalized_points)
        )

        start_ros = self._now_sec()
        start_wall = time.monotonic()
        duration = max(0.0, decision.duration_sec)
        max_wall_guard = max(duration * 10.0 + 10.0, 30.0)
        last_feedback_wall = 0.0
        final_point = decision.normalized_points[-1]

        try:
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    self._send_hold_stop(rt)
                    result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
                    result.error_string = f'/{ns}: FollowJointTrajectory canceled.'
                    goal_handle.canceled()
                    return result

                if rt.abort_event.is_set() or rt.channel.estop_active or not rt.channel.enabled:
                    self._send_hold_stop(rt)
                    result.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
                    result.error_string = (
                        f'/{ns}: trajectory aborted by stop_motion, robot_disable, or E-Stop.'
                    )
                    goal_handle.abort()
                    return result

                elapsed = self._now_sec() - start_ros
                now_wall = time.monotonic()

                if (now_wall - last_feedback_wall) >= 0.1:
                    last_feedback_wall = now_wall
                    fb = self._build_feedback(
                        rt, decision.normalized_points, elapsed
                    )
                    goal_handle.publish_feedback(fb)

                if elapsed >= duration:
                    break

                if (now_wall - start_wall) > max_wall_guard:
                    self._send_hold_stop(rt)
                    result.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
                    result.error_string = (
                        f'/{ns}: timed out waiting for trajectory duration ({duration:.2f}s).'
                    )
                    goal_handle.abort()
                    return result

                time.sleep(0.02)

            fb = self._build_feedback(rt, (final_point,), duration)
            goal_handle.publish_feedback(fb)
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            result.error_string = f'/{ns}: trajectory execution succeeded.'
            goal_handle.succeed()
            return result
        finally:
            with rt.lock:
                rt.channel.in_motion = False

    def _build_feedback(
        self,
        rt: AdapterChannelRuntime,
        points: Sequence[TrajectoryPoint],
        elapsed_sec: float,
    ) -> FollowJointTrajectory.Feedback:
        desired = points[-1]
        for pt in points:
            if pt.time_from_start >= elapsed_sec:
                desired = pt
                break

        with rt.lock:
            actual_pos = rt.channel.latest_positions or desired.positions
            actual_vel = rt.latest_velocities

        fb = FollowJointTrajectory.Feedback()
        fb.header.stamp = self.get_clock().now().to_msg()
        fb.joint_names = list(rt.channel.joint_names)

        sec, nanosec = seconds_to_sec_nanosec(max(0.0, elapsed_sec))

        fb.desired.positions = list(desired.positions)
        fb.desired.velocities = list(desired.velocities)
        fb.desired.time_from_start.sec = sec
        fb.desired.time_from_start.nanosec = nanosec

        fb.actual.positions = list(actual_pos)
        fb.actual.velocities = list(actual_vel)
        fb.actual.time_from_start.sec = sec
        fb.actual.time_from_start.nanosec = nanosec

        fb.error.positions = [
            desired.positions[i] - actual_pos[i]
            for i in range(len(rt.channel.joint_names))
        ]
        fb.error.velocities = [
            desired.velocities[i] - actual_vel[i]
            for i in range(len(rt.channel.joint_names))
        ]
        fb.error.time_from_start.sec = sec
        fb.error.time_from_start.nanosec = nanosec
        return fb


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = YaskawaRos1BridgeAdapterNode()
    executor = MultiThreadedExecutor(num_threads=6)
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
