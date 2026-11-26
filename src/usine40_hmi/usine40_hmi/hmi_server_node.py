#!/usr/bin/env python3
"""ROS 2 Jazzy node wrapper for Usine 4.0 Lot 7 Industry 4.0 Web HMI Dashboard.

Runs `http.server.ThreadingHTTPServer` in a background thread alongside an
`rclpy` `MultiThreadedExecutor` with `ReentrantCallbackGroup`, bridging all
Usine 4.0 telemetry topics, ZED 2 annotated camera frames, and supervision/safety/L8
services into a zero-dependency web SCADA interface.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import threading
import time
from typing import Any, Dict, Optional

from usine40_hmi.hmi_state import HmiStateStore, encode_ros_image_to_jpeg, quaternion_to_yaw
from usine40_hmi.http_server import CommandResult, HmiCommandCallbacks, HmiHttpServer


def _ordered_arm_positions(msg: Any) -> list[float]:
    names = list(getattr(msg, 'name', []) or [])
    positions = list(getattr(msg, 'position', []) or [])
    if len(names) == len(positions) and names:
        name_map = dict(zip(names, positions))
        niel_keys = ('joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6')
        legacy_keys = ('joint_1_s', 'joint_2_l', 'joint_3_u', 'joint_4_r', 'joint_5_b', 'joint_6_t')
        if all(k in name_map for k in niel_keys):
            return [float(name_map[k]) for k in niel_keys]
        if all(k in name_map for k in legacy_keys):
            return [float(name_map[k]) for k in legacy_keys]
    return [float(v) for v in positions[:6]]


def _resolve_static_dir(configured_dir: str) -> Path:
    if configured_dir:
        candidate = Path(configured_dir).expanduser().resolve()
        if candidate.is_dir():
            return candidate
    try:
        from ament_index_python.packages import get_package_share_directory

        share_static = Path(get_package_share_directory('usine40_hmi')) / 'static'
        if share_static.is_dir():
            return share_static
    except Exception:
        pass
    return Path(__file__).resolve().parent / 'static'


def _build_ros_node_class():
    import rclpy  # noqa: F401
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

    from geometry_msgs.msg import PoseStamped, Twist
    from mfja_rail_interfaces.msg import ShuttleState
    from sensor_msgs.msg import Image, JointState
    from std_msgs.msg import String
    from std_srvs.srv import SetBool, Trigger
    from usine40_interfaces.msg import (
        CellKpi,
        InspectionResult,
        NaturalLanguagePlanProposal,
        SafetyStatus,
        StationStatus,
        WorkpieceState,
    )
    from usine40_interfaces.srv import (
        ApprovePlanProposal,
        ParseNaturalLanguage,
        StartProductionOrder,
    )

    class HmiServerNode(Node):
        """ROS 2 node hosting the Industry 4.0 Web HMI HTTP server."""

        def __init__(self) -> None:
            super().__init__('usine40_hmi_server')

            self.declare_parameter('host', '0.0.0.0')
            self.declare_parameter('port', 8080)
            self.declare_parameter('jpeg_quality', 80)
            self.declare_parameter('mjpeg_fps', 10.0)
            self.declare_parameter('traceability_max_events', 100)
            self.declare_parameter('service_timeout_sec', 5.0)
            self.declare_parameter('static_dir', '')

            self._host = str(self.get_parameter('host').value)
            self._port = int(self.get_parameter('port').value)
            self._jpeg_quality = int(self.get_parameter('jpeg_quality').value)
            self._mjpeg_fps = float(self.get_parameter('mjpeg_fps').value)
            self._service_timeout = float(self.get_parameter('service_timeout_sec').value)
            trace_max = int(self.get_parameter('traceability_max_events').value)
            static_dir = _resolve_static_dir(str(self.get_parameter('static_dir').value))

            self._cb_group = ReentrantCallbackGroup()
            self._state_store = HmiStateStore(traceability_max_events=trace_max)
            self._state_store.set_ros_connected(True)

            sensor_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=2,
            )

            # Subscriptions (authoritative INTERFACE_CONTRACT.md)
            self.create_subscription(
                CellKpi, '/usine40/kpi', self._on_kpi, 10, callback_group=self._cb_group
            )
            self.create_subscription(
                SafetyStatus,
                '/usine40/safety/status',
                self._on_safety_status,
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                PoseStamped,
                '/usine40/safety/human_pose',
                lambda msg: self._on_pose('human', msg),
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                StationStatus,
                '/usine40/stations/status',
                self._on_station_status,
                20,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                StationStatus,
                '/usine40/montrac/status',
                self._on_station_status,
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                StationStatus,
                '/usine40/tiago/status',
                self._on_station_status,
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                String,
                '/usine40/workpieces/states',
                self._on_workpieces_states,
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                WorkpieceState,
                '/usine40/workpieces/active_state',
                self._on_active_workpiece,
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                PoseStamped,
                '/usine40/tiago/world_pose',
                lambda msg: self._on_pose('tiago', msg),
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                Twist,
                '/tiago1/cmd_vel',
                lambda msg: self._state_store.update_tiago_cmd_vel(msg.linear.x, msg.angular.z),
                sensor_qos,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                JointState,
                '/tiago1/joint_states',
                lambda msg: self._state_store.update_tiago_joints(list(msg.name), list(msg.position)),
                sensor_qos,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                JointState,
                '/yaskawa_hc10dt_1/joint_states',
                lambda msg: self._state_store.update_robot_joints(
                    'poste_a', _ordered_arm_positions(msg)
                ),
                sensor_qos,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                JointState,
                '/yaskawa_LEFT/joint_state_broadcaster/joint_states',
                lambda msg: self._state_store.update_robot_joints(
                    'poste_a', _ordered_arm_positions(msg)
                ),
                sensor_qos,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                JointState,
                '/yaskawa_hc10_1/joint_states',
                lambda msg: self._state_store.update_robot_joints(
                    'poste_b', _ordered_arm_positions(msg)
                ),
                sensor_qos,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                JointState,
                '/yaskawa_RIGHT/joint_state_broadcaster/joint_states',
                lambda msg: self._state_store.update_robot_joints(
                    'poste_b', _ordered_arm_positions(msg)
                ),
                sensor_qos,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                JointState,
                '/staubli1/joint_states',
                lambda msg: self._state_store.update_robot_joints('staubli', list(msg.position)),
                sensor_qos,
                callback_group=self._cb_group,
            )
            self._shuttle_world_poses: Dict[str, Dict[str, float]] = {}
            self.create_subscription(
                PoseStamped,
                '/room_315/rails/left/shuttles/pose_cmd',
                lambda msg: self._on_shuttle_pose_cmd('left', msg),
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                PoseStamped,
                '/room_315/rails/right/shuttles/pose_cmd',
                lambda msg: self._on_shuttle_pose_cmd('right', msg),
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                ShuttleState,
                '/room_315/rails/left/shuttles/state',
                lambda msg: self._on_shuttle_state('left', msg),
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                ShuttleState,
                '/room_315/rails/right/shuttles/state',
                lambda msg: self._on_shuttle_state('right', msg),
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                InspectionResult,
                '/usine40/perception/poste_a/result',
                lambda msg: self._on_inspection('poste_a', msg),
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                InspectionResult,
                '/usine40/perception/poste_b/result',
                lambda msg: self._on_inspection('poste_b', msg),
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                Image,
                '/usine40/perception/poste_a/annotated_image',
                lambda msg: self._on_camera_image('poste_a', msg),
                sensor_qos,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                Image,
                '/usine40/perception/poste_b/annotated_image',
                lambda msg: self._on_camera_image('poste_b', msg),
                sensor_qos,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                String,
                '/usine40/traceability',
                self._on_traceability,
                50,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                NaturalLanguagePlanProposal,
                '/usine40/nl/proposals',
                self._on_nl_proposal,
                10,
                callback_group=self._cb_group,
            )

            # Service clients
            self._cli_start_order = self.create_client(
                StartProductionOrder,
                '/usine40/supervision/start_order',
                callback_group=self._cb_group,
            )
            self._cli_pause = self.create_client(
                SetBool, '/usine40/supervision/pause', callback_group=self._cb_group
            )
            self._cli_reset = self.create_client(
                Trigger, '/usine40/supervision/reset', callback_group=self._cb_group
            )
            self._cli_estop = self.create_client(
                SetBool, '/usine40/safety/estop', callback_group=self._cb_group
            )
            self._cli_human = self.create_client(
                SetBool,
                '/usine40/safety/set_human_presence',
                callback_group=self._cb_group,
            )
            self._cli_nl_parse = self.create_client(
                ParseNaturalLanguage, '/usine40/nl/parse', callback_group=self._cb_group
            )
            self._cli_nl_approve = self.create_client(
                ApprovePlanProposal, '/usine40/nl/approve', callback_group=self._cb_group
            )

            callbacks = HmiCommandCallbacks(
                start_order=self._call_start_order,
                set_pause=self._call_pause,
                reset_cell=self._call_reset,
                set_estop=self._call_estop,
                set_human_presence=self._call_human_presence,
                parse_nl=self._call_nl_parse,
                approve_nl=self._call_nl_approve,
            )
            self._http_server = HmiHttpServer(
                host=self._host,
                port=self._port,
                state_store=self._state_store,
                callbacks=callbacks,
                static_dir=static_dir,
                mjpeg_fps=self._mjpeg_fps,
            )
            self._http_server.start()
            self.get_logger().info(
                f'Usine 4.0 Web HMI listening on {self._http_server.address} '
                f'(static_dir={static_dir})'
            )

        # ---- Topic callbacks ----
        def _on_kpi(self, msg: CellKpi) -> None:
            self._state_store.update_kpi({
                'line_state': msg.line_state,
                'active_batch_id': msg.active_batch_id,
                'target_quantity': msg.target_quantity,
                'parts_started': msg.parts_started,
                'parts_completed': msg.parts_completed,
                'parts_conforming_first_pass': msg.parts_conforming_first_pass,
                'parts_reworked': msg.parts_reworked,
                'parts_scrapped': msg.parts_scrapped,
                'wip_count': msg.wip_count,
                'availability_ratio': msg.availability_ratio,
                'performance_ratio': msg.performance_ratio,
                'quality_ratio': msg.quality_ratio,
                'oee_trs': msg.oee_trs,
                'conformity_rate': msg.conformity_rate,
                'cadence_parts_per_hour': msg.cadence_parts_per_hour,
                'avg_cycle_time_sec': msg.avg_cycle_time_sec,
                'elapsed_sec': msg.elapsed_sec,
                'current_step_description': msg.current_step_description,
                'active_plan_json': msg.active_plan_json,
            })

        def _on_safety_status(self, msg: SafetyStatus) -> None:
            self._state_store.update_safety({
                'estop_active': msg.estop_active,
                'cell_ready': msg.cell_ready,
                'human_in_collab_zone': msg.human_in_collab_zone,
                'human_distance_m': msg.human_distance_m,
                'tiago_speed_scale': msg.tiago_speed_scale,
                'poste_a_interlock_clear': msg.poste_a_interlock_clear,
                'poste_b_interlock_clear': msg.poste_b_interlock_clear,
                'staubli_interlock_clear': msg.staubli_interlock_clear,
                'montrac_interlock_clear': msg.montrac_interlock_clear,
                'active_veto_reason': msg.active_veto_reason,
                'active_locks': list(msg.active_locks),
            })

        def _on_pose(self, target: str, msg: PoseStamped) -> None:
            p = msg.pose.position
            q = msg.pose.orientation
            yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
            self._state_store.update_pose(target, p.x, p.y, p.z, yaw)

        def _on_station_status(self, msg: StationStatus) -> None:
            self._state_store.update_station_status({
                'station_id': msg.station_id,
                'state': msg.state,
                'current_action': msg.current_action,
                'current_part_id': msg.current_part_id,
                'progress': msg.progress,
                'detail': msg.detail,
            })

        def _on_shuttle_pose_cmd(self, side: str, msg: PoseStamped) -> None:
            p = msg.pose.position
            q = msg.pose.orientation
            self._shuttle_world_poses[side] = {
                'x': float(p.x),
                'y': float(p.y),
                'z': float(p.z),
                'yaw': float(quaternion_to_yaw(q.x, q.y, q.z, q.w)),
            }

        def _on_shuttle_state(self, side: str, msg: ShuttleState) -> None:
            world_pose = self._shuttle_world_poses.get(side)
            self._state_store.update_shuttle_state(side, {
                'name': msg.name,
                'mode': msg.mode,
                'current_segment': msg.current_segment,
                's': msg.s,
                'x': world_pose['x'] if world_pose else msg.x,
                'y': world_pose['y'] if world_pose else msg.y,
                'z': world_pose['z'] if world_pose else msg.z,
                'yaw': world_pose['yaw'] if world_pose else msg.yaw,
                'speed': msg.speed,
                'reached_target_slot': msg.reached_target_slot,
            })

        def _on_workpieces_states(self, msg: String) -> None:
            self._state_store.update_workpieces_json(msg.data)

        def _on_active_workpiece(self, msg: WorkpieceState) -> None:
            p = msg.pose.position
            q = msg.pose.orientation
            self._state_store.update_active_workpiece({
                'part_id': msg.part_id,
                'batch_id': msg.batch_id,
                'stage': msg.stage,
                'holder': msg.holder,
                'quality_status': msg.quality_status,
                'simulated_defect': msg.simulated_defect,
                'defect_type': msg.defect_type,
                'rework_count': msg.rework_count,
                'pose': {
                    'x': p.x,
                    'y': p.y,
                    'z': p.z,
                    'yaw': quaternion_to_yaw(q.x, q.y, q.z, q.w),
                },
            })

        def _on_inspection(self, station_id: str, msg: InspectionResult) -> None:
            self._state_store.update_inspection(station_id, {
                'station_id': msg.station_id or station_id,
                'inspection_phase': msg.inspection_phase,
                'part_id': msg.part_id,
                'part_detected': msg.part_detected,
                'orientation_ok': msg.orientation_ok,
                'conforming': msg.conforming,
                'defect_type': msg.defect_type,
                'confidence': msg.confidence,
                'orientation_deg': msg.orientation_deg,
                'red_ratio': msg.red_ratio,
                'green_ratio': msg.green_ratio,
                'estimated_position': {
                    'x': msg.estimated_position.x,
                    'y': msg.estimated_position.y,
                    'z': msg.estimated_position.z,
                },
                'summary': msg.summary,
            })

        def _on_camera_image(self, camera_id: str, msg: Image) -> None:
            jpeg = encode_ros_image_to_jpeg(
                width=int(msg.width),
                height=int(msg.height),
                encoding=str(msg.encoding),
                data=bytes(msg.data),
                step=int(msg.step),
                quality=self._jpeg_quality,
            )
            if jpeg is not None:
                self._state_store.update_camera_jpeg(
                    camera_id, jpeg, width=int(msg.width), height=int(msg.height)
                )

        def _on_traceability(self, msg: String) -> None:
            self._state_store.add_traceability_event(msg.data)

        def _on_nl_proposal(self, msg: NaturalLanguagePlanProposal) -> None:
            self._state_store.update_nl_proposal(self._proposal_to_dict(msg))

        @staticmethod
        def _proposal_to_dict(msg: NaturalLanguagePlanProposal) -> Dict[str, Any]:
            return {
                'proposal_id': msg.proposal_id,
                'raw_instruction': msg.raw_instruction,
                'detected_language': msg.detected_language,
                'quantity': int(msg.quantity),
                'enable_qc': bool(msg.enable_qc),
                'enable_rework': bool(msg.enable_rework),
                'inject_defect_count': int(msg.inject_defect_count),
                'visual_grounding_summary': msg.visual_grounding_summary,
                'pddl_actions': list(msg.pddl_actions),
                'supervisor_valid': bool(msg.supervisor_valid),
                'supervisor_reason': msg.supervisor_reason,
                'status': msg.status,
            }

        # ---- Thread-safe ROS 2 service call helper ----
        def _call_service_sync(self, client: Any, request: Any, service_label: str) -> Optional[Any]:
            if not client.wait_for_service(timeout_sec=min(1.5, self._service_timeout)):
                self.get_logger().warning(f'Service unavailable: {service_label}')
                return None
            done = threading.Event()
            future = client.call_async(request)
            future.add_done_callback(lambda _: done.set())
            if not done.wait(timeout=self._service_timeout):
                self.get_logger().warning(f'Service timeout: {service_label}')
                return None
            return future.result()

        def _call_start_order(self, payload: Dict[str, Any]) -> CommandResult:
            req = StartProductionOrder.Request()
            req.batch_id = str(payload.get('batch_id', ''))
            req.quantity = int(payload.get('quantity', 1))
            req.enable_qc = bool(payload.get('enable_qc', True))
            req.enable_rework = bool(payload.get('enable_rework', True))
            req.inject_defect_on_index = int(payload.get('inject_defect_on_index', 0))
            req.source = str(payload.get('source', 'hmi'))
            resp = self._call_service_sync(
                self._cli_start_order, req, '/usine40/supervision/start_order'
            )
            if resp is None:
                return {'ok': False, 'message': 'Service /usine40/supervision/start_order indisponible.'}
            return {
                'ok': bool(resp.accepted),
                'accepted': bool(resp.accepted),
                'batch_id': resp.batch_id,
                'message': resp.message,
            }

        def _call_pause(self, paused: bool) -> CommandResult:
            req = SetBool.Request()
            req.data = bool(paused)
            resp = self._call_service_sync(self._cli_pause, req, '/usine40/supervision/pause')
            if resp is None:
                return {'ok': False, 'message': 'Service /usine40/supervision/pause indisponible.'}
            return {'ok': bool(resp.success), 'paused': bool(paused), 'message': resp.message}

        def _call_reset(self) -> CommandResult:
            req = Trigger.Request()
            resp = self._call_service_sync(self._cli_reset, req, '/usine40/supervision/reset')
            if resp is None:
                return {'ok': False, 'message': 'Service /usine40/supervision/reset indisponible.'}
            return {'ok': bool(resp.success), 'message': resp.message}

        def _call_estop(self, active: bool) -> CommandResult:
            req = SetBool.Request()
            req.data = bool(active)
            resp = self._call_service_sync(self._cli_estop, req, '/usine40/safety/estop')
            if resp is None:
                return {'ok': False, 'message': 'Service /usine40/safety/estop indisponible.'}
            return {'ok': bool(resp.success), 'estop_active': bool(active), 'message': resp.message}

        def _call_human_presence(self, present: bool) -> CommandResult:
            req = SetBool.Request()
            req.data = bool(present)
            resp = self._call_service_sync(
                self._cli_human, req, '/usine40/safety/set_human_presence'
            )
            if resp is None:
                return {
                    'ok': False,
                    'message': 'Service /usine40/safety/set_human_presence indisponible.',
                }
            return {'ok': bool(resp.success), 'present': bool(present), 'message': resp.message}

        def _call_nl_parse(self, instruction: str, auto_confirm: bool) -> CommandResult:
            req = ParseNaturalLanguage.Request()
            req.instruction = instruction
            req.auto_confirm = bool(auto_confirm)
            resp = self._call_service_sync(self._cli_nl_parse, req, '/usine40/nl/parse')
            if resp is None:
                return {'ok': False, 'message': 'Service /usine40/nl/parse (Lot 8) indisponible.'}
            proposal_dict = self._proposal_to_dict(resp.proposal)
            self._state_store.update_nl_proposal(proposal_dict)
            return {
                'ok': bool(resp.success),
                'success': bool(resp.success),
                'proposal': proposal_dict,
                'message': proposal_dict.get('supervisor_reason', ''),
            }

        def _call_nl_approve(self, proposal_id: str, approve: bool) -> CommandResult:
            req = ApprovePlanProposal.Request()
            req.proposal_id = proposal_id
            req.approve = bool(approve)
            resp = self._call_service_sync(self._cli_nl_approve, req, '/usine40/nl/approve')
            if resp is None:
                return {'ok': False, 'message': 'Service /usine40/nl/approve (Lot 8) indisponible.'}
            return {
                'ok': bool(resp.accepted),
                'accepted': bool(resp.accepted),
                'proposal_id': proposal_id,
                'message': resp.message,
            }

        def shutdown_http(self) -> None:
            self._http_server.stop()

    return HmiServerNode


def _run_standalone(host: str, port: int, static_dir: str) -> None:
    """Run the HTTP dashboard without ROS 2 for offline UI inspection."""
    store = HmiStateStore()
    store.add_traceability_event({
        'source': 'HMI',
        'level': 'INFO',
        'message': 'Mode autonome sans ROS 2 actif — prévisualisation tableau de bord',
    })
    server = HmiHttpServer(
        host=host,
        port=port,
        state_store=store,
        callbacks=HmiCommandCallbacks(),
        static_dir=_resolve_static_dir(static_dir),
    )
    server.start()
    print(f'[usine40_hmi] Standalone HMI running at {server.address} (Ctrl+C to stop)', flush=True)
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()


def main(args: Optional[list[str]] = None) -> None:
    raw_args = list(sys.argv[1:] if args is None else args)
    if '--standalone' in raw_args:
        parser = argparse.ArgumentParser(description='Usine 4.0 HMI standalone preview')
        parser.add_argument('--standalone', action='store_true')
        parser.add_argument('--host', default='0.0.0.0')
        parser.add_argument('--port', type=int, default=8080)
        parser.add_argument('--static-dir', default='')
        parsed, _ = parser.parse_known_args(raw_args)
        _run_standalone(parsed.host, parsed.port, parsed.static_dir)
        return

    import rclpy
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init(args=args)
    node_cls = _build_ros_node_class()
    node = node_cls()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_http()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
