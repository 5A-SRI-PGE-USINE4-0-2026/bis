"""ROS 2 PlanSys2/POPF collaborative production orchestrator node (Lot 1).

Serves:
  - /usine40/supervision/start_order   (usine40_interfaces/srv/StartProductionOrder)
  - /usine40/supervision/pause         (std_srvs/srv/SetBool)
  - /usine40/supervision/reset         (std_srvs/srv/Trigger)

Publishes:
  - /usine40/kpi                       (usine40_interfaces/msg/CellKpi, 2 Hz)
  - /usine40/traceability              (std_msgs/msg/String, JSON events)
  - /usine40/stations/status           (usine40_interfaces/msg/StationStatus)

Subscribes:
  - /usine40/safety/status             (usine40_interfaces/msg/SafetyStatus)

Orchestrates end-to-end production across TIAGo (Stock -> Poste A, exclusive
Poste A -> Poste B inter-bloc transfer, and Poste B -> Expedition), ZED 2 Perception,
Yaskawa Poste A/B, and intra-Bloc-B Montrac + Staubli TX2 dynamic rework replanning
with strict fail-closed safety authorization, pause, and E-Stop handling at every step.
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
import threading
import time
from typing import Any, Dict, Optional, Tuple

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from usine40_interfaces.action import ConveyPart, ExecuteManipulation, TiagoTransport
from usine40_interfaces.msg import CellKpi, InspectionResult, SafetyStatus, StationStatus
from usine40_interfaces.srv import (
    AttachWorkpiece,
    AuthorizeAction,
    InspectPart,
    StartProductionOrder,
)

from .kpi_tracker import CellKpiTracker
from .pddl_planner import PlanningResult, Usine40PddlPlanner


class _BatchAborted(Exception):
    """Internal control-flow exception raised when a batch is reset/aborted."""


class _StepInterruptedByEstop(Exception):
    """Internal control-flow exception raised when E-Stop interrupts an active step."""


class ProductionOrchestratorNode(Node):
    """End-to-end PlanSys2/POPF orchestrator running on a dedicated worker thread."""

    def __init__(self) -> None:
        super().__init__('production_orchestrator_node')
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.RLock()

        # Parameters
        self.declare_parameter('world_name', 'usine40_room315')
        self.declare_parameter('ideal_cycle_time_sec', 45.0)
        self.declare_parameter('kpi_publish_rate_hz', 2.0)
        self.declare_parameter('pddl_domain_path', '')
        self.declare_parameter('popf_binary_path', '')
        self.declare_parameter('popf_timeout_sec', 8.0)
        self.declare_parameter('tiago_a_to_b_mission', 'PICK_POSTE_A_DELIVER_POSTE_B')
        self.declare_parameter('montrac_speed_mps', 0.45)
        self.declare_parameter('manipulation_speed_scale', 1.0)
        self.declare_parameter('camera_settle_sec', 0.35)
        self.declare_parameter('action_server_wait_timeout_sec', 15.0)
        self.declare_parameter('action_goal_timeout_sec', 240.0)
        self.declare_parameter('service_call_timeout_sec', 15.0)
        self.declare_parameter('safety_retry_timeout_sec', 60.0)
        self.declare_parameter('poll_interval_sec', 0.25)
        self.declare_parameter('max_batch_quantity', 20)

        self._tiago_a_to_b_mission = str(self.get_parameter('tiago_a_to_b_mission').value).strip()
        self._montrac_speed_mps = float(self.get_parameter('montrac_speed_mps').value)
        self._manip_speed_scale = float(self.get_parameter('manipulation_speed_scale').value)
        self._camera_settle_sec = float(self.get_parameter('camera_settle_sec').value)
        self._action_wait_timeout = float(self.get_parameter('action_server_wait_timeout_sec').value)
        self._action_goal_timeout = float(self.get_parameter('action_goal_timeout_sec').value)
        self._service_timeout = float(self.get_parameter('service_call_timeout_sec').value)
        self._safety_retry_timeout = float(self.get_parameter('safety_retry_timeout_sec').value)
        self._poll_interval = max(0.05, float(self.get_parameter('poll_interval_sec').value))
        self._max_batch_quantity = int(self.get_parameter('max_batch_quantity').value)

        self._planner = Usine40PddlPlanner(
            domain_path=str(self.get_parameter('pddl_domain_path').value),
            popf_binary_path=str(self.get_parameter('popf_binary_path').value),
            popf_timeout_sec=float(self.get_parameter('popf_timeout_sec').value),
        )
        self._kpi = CellKpiTracker(
            ideal_cycle_time_sec=float(self.get_parameter('ideal_cycle_time_sec').value),
        )

        # Runtime execution flags
        self._estop_active = False
        self._paused = False
        self._batch_running = False
        self._abort_event = threading.Event()
        self._worker_thread: Optional[threading.Thread] = None
        self._active_plan_state: Dict[str, Any] = {}

        # Publishers
        self._kpi_pub = self.create_publisher(CellKpi, '/usine40/kpi', 10)
        self._trace_pub = self.create_publisher(String, '/usine40/traceability', 50)
        self._station_status_pub = self.create_publisher(StationStatus, '/usine40/stations/status', 10)

        # Safety subscription
        self.create_subscription(
            SafetyStatus,
            '/usine40/safety/status',
            self._on_safety_status,
            10,
            callback_group=self._cb_group,
        )

        # Supervision services
        self.create_service(
            StartProductionOrder,
            '/usine40/supervision/start_order',
            self._on_start_order,
            callback_group=self._cb_group,
        )
        self.create_service(
            SetBool,
            '/usine40/supervision/pause',
            self._on_pause,
            callback_group=self._cb_group,
        )
        self.create_service(
            Trigger,
            '/usine40/supervision/reset',
            self._on_reset,
            callback_group=self._cb_group,
        )

        # Downstream service clients (ReentrantCallbackGroup avoids deadlocks)
        self._authorize_client = self.create_client(
            AuthorizeAction, '/usine40/safety/authorize', callback_group=self._cb_group
        )
        self._workpiece_client = self.create_client(
            AttachWorkpiece, '/usine40/workpieces/manage', callback_group=self._cb_group
        )
        self._inspect_client = self.create_client(
            InspectPart, '/usine40/perception/inspect', callback_group=self._cb_group
        )

        # Downstream action clients
        self._tiago_client = ActionClient(
            self, TiagoTransport, '/usine40/tiago/transport', callback_group=self._cb_group
        )
        self._poste_a_client = ActionClient(
            self,
            ExecuteManipulation,
            '/usine40/manipulation/poste_a/execute',
            callback_group=self._cb_group,
        )
        self._poste_b_client = ActionClient(
            self,
            ExecuteManipulation,
            '/usine40/manipulation/poste_b/execute',
            callback_group=self._cb_group,
        )
        self._staubli_client = ActionClient(
            self,
            ExecuteManipulation,
            '/usine40/manipulation/staubli/execute',
            callback_group=self._cb_group,
        )
        self._montrac_client = ActionClient(
            self, ConveyPart, '/usine40/montrac/convey', callback_group=self._cb_group
        )

        # 2 Hz KPI publisher timer
        kpi_rate = max(0.5, float(self.get_parameter('kpi_publish_rate_hz').value))
        self.create_timer(1.0 / kpi_rate, self._on_kpi_timer, callback_group=self._cb_group)
        self.get_logger().info(
            f'ProductionOrchestratorNode ready (domain={self._planner.domain_name}, '
            f'ideal_cycle={self._kpi.ideal_cycle_time_sec:.1f}s)'
        )

    # ------------------------------------------------------------------
    # Safety & supervision callbacks
    # ------------------------------------------------------------------

    def _on_safety_status(self, msg: SafetyStatus) -> None:
        with self._lock:
            self._estop_active = bool(msg.estop_active)
            if self._batch_running:
                if self._estop_active:
                    self._kpi.set_line_state('ESTOP')
                elif self._paused:
                    self._kpi.set_line_state('PAUSED')
                else:
                    self._kpi.set_line_state('RUNNING')

    def _on_start_order(
        self,
        request: StartProductionOrder.Request,
        response: StartProductionOrder.Response,
    ) -> StartProductionOrder.Response:
        with self._lock:
            if self._estop_active:
                response.accepted = False
                response.message = 'FAIL_CLOSED: Cannot start production order while E-Stop is active'
                response.batch_id = ''
                return response

            if self._worker_thread is not None and self._worker_thread.is_alive():
                response.accepted = False
                response.message = f'Batch {self._kpi.active_batch_id} is already running'
                response.batch_id = self._kpi.active_batch_id
                return response

            quantity = int(request.quantity)
            if quantity < 1 or quantity > self._max_batch_quantity:
                response.accepted = False
                response.message = (
                    f'Requested quantity ({quantity}) must be in [1..{self._max_batch_quantity}]'
                )
                response.batch_id = ''
                return response

            batch_id = (request.batch_id or '').strip()
            if not batch_id:
                batch_id = 'BATCH_' + datetime.now(timezone.utc).strftime('%Y%m%d_%H%M%S')

            self._paused = False
            self._batch_running = True
            self._abort_event.clear()

            start_event = self._kpi.start_batch(
                batch_id=batch_id,
                target_quantity=quantity,
                source=(request.source or 'manual').strip(),
            )
            self._publish_trace_record(start_event)

            self._worker_thread = threading.Thread(
                target=self._run_batch_worker,
                args=(
                    batch_id,
                    quantity,
                    bool(request.enable_qc),
                    bool(request.enable_rework),
                    int(request.inject_defect_on_index),
                    (request.source or 'manual').strip(),
                ),
                name=f'usine40_batch_{batch_id}',
                daemon=True,
            )
            self._worker_thread.start()

        response.accepted = True
        response.batch_id = batch_id
        response.message = (
            f'Started batch {batch_id} (qty={quantity}, qc={request.enable_qc}, '
            f'rework={request.enable_rework}, defect_idx={request.inject_defect_on_index})'
        )
        self.get_logger().info(response.message)
        return response

    def _on_pause(
        self,
        request: SetBool.Request,
        response: SetBool.Response,
    ) -> SetBool.Response:
        pause_req = bool(request.data)
        with self._lock:
            self._paused = pause_req
            if self._batch_running:
                if self._estop_active:
                    self._kpi.set_line_state('ESTOP')
                else:
                    self._kpi.set_line_state('PAUSED' if pause_req else 'RUNNING')
            rec = self._kpi.record_event(
                event_type='BATCH_PAUSED' if pause_req else 'BATCH_RESUMED',
                station_id='orchestrator',
                status='PAUSED' if pause_req else 'RUNNING',
            )
        self._publish_trace_record(rec)
        response.success = True
        response.message = 'Production batch PAUSED' if pause_req else 'Production batch RESUMED'
        self.get_logger().info(response.message)
        return response

    def _on_reset(
        self,
        _request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        self._abort_event.set()
        self._paused = False
        worker = self._worker_thread
        if worker is not None and worker.is_alive():
            worker.join(timeout=5.0)

        with self._lock:
            self._batch_running = False
            self._kpi.reset()
            self._active_plan_state = {}
            reset_event = self._kpi.record_event(
                event_type='CELL_RESET',
                station_id='orchestrator',
                status='IDLE',
            )

        self._publish_trace_record(reset_event)

        # Reset workpiece digital twin if available
        if self._workpiece_client.service_is_ready():
            req = AttachWorkpiece.Request()
            req.command = 'RESET_ALL'
            self._workpiece_client.call_async(req)

        self._publish_orchestrator_status('IDLE', '', '', 0.0, 'Cell reset complete')
        response.success = True
        response.message = 'Orchestrator KPIs, active batch, and workpieces reset to IDLE'
        self.get_logger().info(response.message)
        return response

    # ------------------------------------------------------------------
    # Deadlock-free async wait helpers (MultiThreadedExecutor-safe)
    # ------------------------------------------------------------------

    def _sleep_interruptible(self, duration_sec: float) -> None:
        deadline = time.monotonic() + max(0.0, duration_sec)
        while time.monotonic() < deadline:
            if self._abort_event.is_set():
                raise _BatchAborted('Batch aborted during settle wait')
            if self._estop_active:
                raise _StepInterruptedByEstop('E-Stop triggered during wait')
            time.sleep(min(self._poll_interval, max(0.0, deadline - time.monotonic())))

    def _wait_until_runnable(self, step_description: str, part_id: str = '') -> None:
        while True:
            if self._abort_event.is_set():
                raise _BatchAborted('Batch aborted by reset')
            if self._estop_active:
                with self._lock:
                    self._kpi.set_line_state('ESTOP')
                    self._kpi.set_current_step(f'HALTED (E-Stop): {step_description}')
                self._publish_orchestrator_status('ESTOP', step_description, part_id, 0.0, 'E-Stop active')
                time.sleep(self._poll_interval)
                continue
            if self._paused:
                with self._lock:
                    self._kpi.set_line_state('PAUSED')
                    self._kpi.set_current_step(f'PAUSED: {step_description}')
                self._publish_orchestrator_status('PAUSED', step_description, part_id, 0.0, 'Operator pause')
                time.sleep(self._poll_interval)
                continue
            with self._lock:
                self._kpi.set_line_state('RUNNING')
                self._kpi.set_current_step(step_description)
            return

    def _await_future(
        self,
        future,
        timeout_sec: float,
        interrupt_on_estop: bool = False,
    ) -> Tuple[Any, str]:
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        deadline = time.monotonic() + timeout_sec
        while not done.is_set():
            if self._abort_event.is_set():
                return None, 'aborted'
            if interrupt_on_estop and self._estop_active:
                return None, 'estop'
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                return None, 'timeout'
            done.wait(timeout=min(self._poll_interval, remaining))
        try:
            return future.result(), 'ok'
        except Exception as exc:
            return None, f'exception:{exc}'

    def _call_service_sync(
        self,
        client,
        request,
        service_label: str,
        timeout_sec: Optional[float] = None,
    ) -> Any:
        timeout = timeout_sec if timeout_sec is not None else self._service_timeout
        deadline = time.monotonic() + timeout
        while not client.service_is_ready():
            if self._abort_event.is_set():
                raise _BatchAborted(f'Aborted waiting for service {service_label}')
            if time.monotonic() >= deadline:
                raise RuntimeError(f'Service {service_label} unavailable after {timeout:.1f}s')
            time.sleep(min(self._poll_interval, max(0.0, deadline - time.monotonic())))

        future = client.call_async(request)
        result, status = self._await_future(future, timeout_sec=timeout, interrupt_on_estop=False)
        if status == 'aborted':
            raise _BatchAborted(f'Aborted waiting for {service_label} response')
        if status != 'ok' or result is None:
            raise RuntimeError(f'Service {service_label} failed ({status})')
        return result

    def _authorize_with_retry(
        self,
        action_type: str,
        target_zone: str,
        part_id: str,
        step_description: str,
    ) -> str:
        """Fail-closed authorization loop that waits cleanly for E-Stop/human/interlock clearance."""
        deadline = time.monotonic() + self._safety_retry_timeout
        while True:
            self._wait_until_runnable(step_description, part_id=part_id)

            req = AuthorizeAction.Request()
            req.requester = 'production_orchestrator'
            req.action_type = action_type
            req.target_zone = target_zone
            req.part_id = part_id
            req.payload_json = ''

            res = self._call_service_sync(self._authorize_client, req, '/usine40/safety/authorize')
            if res.authorized:
                return str(res.token_id)

            self.get_logger().warn(
                f'Authorization pending for {action_type}@{target_zone} ({part_id}): {res.reason}'
            )
            with self._lock:
                self._kpi.set_current_step(f'Safety hold ({target_zone}): {res.reason}')

            if self._estop_active:
                continue
            if time.monotonic() >= deadline:
                raise RuntimeError(
                    f'Safety authorization timed out for {action_type}@{target_zone}: {res.reason}'
                )
            time.sleep(self._poll_interval)

    def _release_safety_lock(self, target_zone_or_token: str, part_id: str) -> None:
        if not target_zone_or_token or not self._authorize_client.service_is_ready():
            return
        req = AuthorizeAction.Request()
        req.requester = 'production_orchestrator'
        req.action_type = 'release_lock'
        req.target_zone = target_zone_or_token
        req.part_id = part_id
        req.payload_json = target_zone_or_token
        try:
            self._authorize_client.call_async(req)
        except Exception:
            pass

    def _call_action_sync(
        self,
        client: ActionClient,
        goal_msg,
        action_label: str,
    ) -> Any:
        deadline = time.monotonic() + self._action_wait_timeout
        while not client.server_is_ready():
            if self._abort_event.is_set():
                raise _BatchAborted(f'Aborted waiting for action server {action_label}')
            if self._estop_active:
                raise _StepInterruptedByEstop(f'E-Stop while waiting for {action_label}')
            if time.monotonic() >= deadline:
                raise RuntimeError(f'Action server {action_label} not ready after {self._action_wait_timeout:.1f}s')
            time.sleep(min(self._poll_interval, max(0.0, deadline - time.monotonic())))

        goal_future = client.send_goal_async(goal_msg)
        goal_handle, status = self._await_future(
            goal_future, timeout_sec=self._service_timeout, interrupt_on_estop=True
        )
        if status == 'aborted':
            raise _BatchAborted(f'Aborted sending goal to {action_label}')
        if status == 'estop':
            raise _StepInterruptedByEstop(f'E-Stop sending goal to {action_label}')
        if status != 'ok' or goal_handle is None or not goal_handle.accepted:
            raise RuntimeError(f'Goal rejected by {action_label} (status={status})')

        result_future = goal_handle.get_result_async()
        wrapped_result, res_status = self._await_future(
            result_future, timeout_sec=self._action_goal_timeout, interrupt_on_estop=True
        )
        if res_status in ('aborted', 'estop', 'timeout'):
            try:
                goal_handle.cancel_goal_async()
            except Exception:
                pass
            if res_status == 'aborted':
                raise _BatchAborted(f'Aborted during {action_label}')
            if res_status == 'estop':
                raise _StepInterruptedByEstop(f'E-Stop interrupted {action_label}')
            raise RuntimeError(f'Action {action_label} timed out after {self._action_goal_timeout:.1f}s')

        if res_status != 'ok' or wrapped_result is None:
            raise RuntimeError(f'Action {action_label} failed ({res_status})')

        action_result = wrapped_result.result
        if hasattr(action_result, 'success') and not action_result.success:
            if self._estop_active:
                raise _StepInterruptedByEstop(f'{action_label} halted due to E-Stop')
            msg = getattr(action_result, 'message', 'unknown failure')
            raise RuntimeError(f'Action {action_label} returned success=False: {msg}')
        return action_result

    def _execute_authorized_step(
        self,
        action_type: str,
        target_zone: str,
        part_id: str,
        step_description: str,
        execute_fn,
    ) -> Any:
        """Authorize, execute, release lock, and seamlessly retry if paused by E-Stop."""
        while True:
            token_id = self._authorize_with_retry(
                action_type=action_type,
                target_zone=target_zone,
                part_id=part_id,
                step_description=step_description,
            )
            try:
                return execute_fn()
            except _StepInterruptedByEstop:
                self.get_logger().warn(
                    f'Step "{step_description}" interrupted by E-Stop; will resume after E-Stop clear'
                )
                self._emit_trace(
                    'STEP_INTERRUPTED_ESTOP',
                    part_id=part_id,
                    station_id=target_zone,
                    status='ESTOP',
                    details={'step': step_description},
                )
                # Loop waits for E-Stop clear and re-authorizes cleanly
            finally:
                self._release_safety_lock(token_id or target_zone, part_id)

    def _manage_workpiece(
        self,
        command: str,
        part_id: str,
        batch_id: str,
        holder: str = '',
        stage: str = '',
        quality_status: str = '',
        simulated_defect: bool = False,
        defect_type: str = '',
    ) -> None:
        req = AttachWorkpiece.Request()
        req.command = command
        req.part_id = part_id
        req.batch_id = batch_id
        req.holder = holder
        req.stage = stage
        req.quality_status = quality_status
        req.simulated_defect = bool(simulated_defect)
        req.defect_type = defect_type
        res = self._call_service_sync(self._workpiece_client, req, '/usine40/workpieces/manage')
        if not res.success:
            raise RuntimeError(f'Workpiece manage({command}) failed: {res.message}')

    def _inspect_part(self, station_id: str, phase: str, part_id: str) -> InspectionResult:
        while True:
            self._wait_until_runnable(f'ZED 2 {station_id} inspection ({phase}) on {part_id}', part_id=part_id)
            req = InspectPart.Request()
            req.station_id = station_id
            req.inspection_phase = phase
            req.part_id = part_id
            try:
                res = self._call_service_sync(self._inspect_client, req, '/usine40/perception/inspect')
            except RuntimeError:
                if self._estop_active:
                    continue
                raise
            if not res.success:
                raise RuntimeError(f'Inspection {station_id}/{phase} failed for {part_id}')
            return res.result

    # ------------------------------------------------------------------
    # Plan tracking, traceability & status publishing
    # ------------------------------------------------------------------

    def _set_plan_progress(self, plan: PlanningResult, completed_steps: int = 0) -> None:
        payload = plan.to_dict()
        payload['completed_steps'] = completed_steps
        payload['total_steps'] = len(plan.steps)
        with self._lock:
            self._active_plan_state = payload
            self._kpi.set_active_plan(payload)

    def _advance_plan_step(self, action_name: str) -> None:
        with self._lock:
            if not self._active_plan_state:
                return
            completed = int(self._active_plan_state.get('completed_steps', 0)) + 1
            self._active_plan_state['completed_steps'] = completed
            self._active_plan_state['last_completed_action'] = action_name
            self._kpi.set_active_plan(self._active_plan_state)

    def _publish_trace_record(self, record: Dict[str, Any]) -> None:
        msg = String()
        msg.data = json.dumps(record, ensure_ascii=False)
        self._trace_pub.publish(msg)

    def _emit_trace(
        self,
        event_type: str,
        part_id: str = '',
        station_id: str = 'orchestrator',
        status: str = 'OK',
        details: Optional[Dict[str, Any]] = None,
    ) -> None:
        with self._lock:
            rec = self._kpi.record_event(
                event_type=event_type,
                part_id=part_id,
                station_id=station_id,
                status=status,
                details=details,
            )
        self._publish_trace_record(rec)

    def _publish_orchestrator_status(
        self,
        state: str,
        action: str,
        part_id: str,
        progress: float,
        detail: str,
    ) -> None:
        msg = StationStatus()
        msg.stamp = self.get_clock().now().to_msg()
        msg.station_id = 'orchestrator'
        msg.state = state
        msg.current_action = action
        msg.current_part_id = part_id
        msg.progress = float(max(0.0, min(1.0, progress)))
        msg.detail = detail
        self._station_status_pub.publish(msg)

    # ------------------------------------------------------------------
    # End-to-end CDC production workflow worker
    # ------------------------------------------------------------------

    @staticmethod
    def _should_inject_defect(part_idx: int, inject_defect_on_index: int) -> bool:
        if inject_defect_on_index == 999:
            return (part_idx % 2) == 0
        return inject_defect_on_index > 0 and part_idx == inject_defect_on_index

    def _run_batch_worker(
        self,
        batch_id: str,
        quantity: int,
        enable_qc: bool,
        enable_rework: bool,
        inject_defect_on_index: int,
        source: str,
    ) -> None:
        self.get_logger().info(
            f'Batch worker started: {batch_id}, qty={quantity}, qc={enable_qc}, '
            f'rework={enable_rework}, defect_idx={inject_defect_on_index}, source={source}'
        )
        try:
            for part_idx in range(1, quantity + 1):
                part_id = f'{batch_id}_P{part_idx:02d}'
                is_defect = self._should_inject_defect(part_idx, inject_defect_on_index)
                self._process_single_part(
                    batch_id=batch_id,
                    part_id=part_id,
                    part_idx=part_idx,
                    quantity=quantity,
                    enable_qc=enable_qc,
                    enable_rework=enable_rework,
                    simulated_defect=is_defect,
                )

            with self._lock:
                self._batch_running = False
                finish_rec = self._kpi.finish_batch('COMPLETED')
            self._publish_trace_record(finish_rec)
            self._publish_orchestrator_status('IDLE', 'BATCH_COMPLETED', '', 1.0, f'Batch {batch_id} complete')
            self.get_logger().info(f'Batch {batch_id} COMPLETED successfully')

        except _BatchAborted as exc:
            self.get_logger().warn(f'Batch {batch_id} aborted: {exc}')
            with self._lock:
                self._batch_running = False
                rec = self._kpi.finish_batch('ABORTED')
            self._publish_trace_record(rec)
            self._publish_orchestrator_status('IDLE', 'BATCH_ABORTED', '', 0.0, str(exc))

        except Exception as exc:
            self.get_logger().error(f'Batch {batch_id} failed with error: {exc}')
            with self._lock:
                self._batch_running = False
                self._kpi.set_current_step(f'ERROR: {exc}')
                rec = self._kpi.finish_batch('FAULT')
            self._publish_trace_record(rec)
            self._publish_orchestrator_status('FAULT', 'BATCH_ERROR', '', 0.0, str(exc))

    def _process_single_part(
        self,
        batch_id: str,
        part_id: str,
        part_idx: int,
        quantity: int,
        enable_qc: bool,
        enable_rework: bool,
        simulated_defect: bool,
    ) -> None:
        progress_base = (part_idx - 1) / float(quantity)
        progress_span = 1.0 / float(quantity)

        def _pub_prog(frac: float, action: str, detail: str) -> None:
            self._publish_orchestrator_status(
                'RUNNING', action, part_id, progress_base + frac * progress_span, detail
            )

        # 1. Generate symbolic PlanSys2 / POPF plan for nominal production
        self._wait_until_runnable(f'[{part_id}] Generating PlanSys2/POPF nominal plan', part_id)
        nominal_plan = self._planner.plan_nominal(part_id=part_id, enable_qc=enable_qc)
        self._set_plan_progress(nominal_plan, completed_steps=0)
        self._emit_trace(
            'PLAN_GENERATED',
            part_id=part_id,
            station_id='plansys2',
            status='OK',
            details={
                'plan_type': 'nominal',
                'planner_backend': nominal_plan.planner_backend,
                'actions': nominal_plan.action_names,
            },
        )
        _pub_prog(0.05, 'PLAN_GENERATED', f'Plan ready ({nominal_plan.planner_backend})')

        # 2. Spawn raw workpiece at Stock
        self._wait_until_runnable(f'[{part_id}] Spawning raw workpiece at Stock', part_id)
        self._manage_workpiece(
            command='SPAWN_STOCK',
            part_id=part_id,
            batch_id=batch_id,
            holder='stock',
            stage='RAW_STOCK',
            quality_status='PENDING',
            simulated_defect=simulated_defect,
            defect_type='SURFACE_MISALIGNMENT' if simulated_defect else '',
        )
        with self._lock:
            self._kpi.start_part(part_id)
        self._emit_trace(
            'PART_SPAWNED',
            part_id=part_id,
            station_id='stock',
            details={'simulated_defect': simulated_defect},
        )
        _pub_prog(0.10, 'SPAWN_STOCK', f'Spawned at stock (defect={simulated_defect})')

        # 3. TIAGo Stock -> Poste A
        def _tiago_to_poste_a():
            goal = TiagoTransport.Goal()
            goal.mission = 'PICK_STOCK_DELIVER_POSTE_A'
            goal.part_id = part_id
            goal.waypoint_name = 'poste_a'
            return self._call_action_sync(self._tiago_client, goal, '/usine40/tiago/transport')

        _pub_prog(0.15, 'tiago_deliver_poste_a', 'TIAGo transporting Stock -> Poste A')
        self._execute_authorized_step(
            action_type='tiago_deliver_poste_a',
            target_zone='tiago',
            part_id=part_id,
            step_description=f'[{part_id}] TIAGo transport Stock -> Poste A',
            execute_fn=_tiago_to_poste_a,
        )
        self._manage_workpiece('ATTACH', part_id, batch_id, holder='poste_a_in', stage='POSTE_A_IN')
        self._advance_plan_step('tiago_deliver_poste_a')
        self._emit_trace('TIAGO_DELIVERED_POSTE_A', part_id=part_id, station_id='tiago')

        # 4. ZED 2 Poste A pre_op1 inspection
        if enable_qc:
            _pub_prog(0.25, 'zed_inspect_pre_op1', 'ZED 2 Poste A pre-Op1 inspection')
            self._sleep_interruptible(self._camera_settle_sec)
            pre_res = self._inspect_part('poste_a', 'pre_op1', part_id)
            self._advance_plan_step('zed_inspect_pre_op1')
            self._emit_trace(
                'INSPECTION_PRE_OP1',
                part_id=part_id,
                station_id='zed2_poste_a',
                status='OK' if pre_res.part_detected else 'WARN',
                details={
                    'part_detected': bool(pre_res.part_detected),
                    'orientation_ok': bool(pre_res.orientation_ok),
                    'confidence': round(float(pre_res.confidence), 3),
                    'summary': pre_res.summary,
                },
            )

        # 5. Yaskawa HC10DT Poste A Op1 (stages assembled part at poste_a_out for TIAGo)
        def _poste_a_op1():
            goal = ExecuteManipulation.Goal()
            goal.station_id = 'poste_a'
            goal.operation = 'OP1_ASSEMBLE_TO_HANDOFF'
            goal.part_id = part_id
            goal.speed_scale = float(self._manip_speed_scale)
            return self._call_action_sync(
                self._poste_a_client, goal, '/usine40/manipulation/poste_a/execute'
            )

        _pub_prog(0.35, 'yaskawa_poste_a_op1', 'Poste A HC10DT executing Op1 assembly -> TIAGo handoff')
        self._execute_authorized_step(
            action_type='poste_a_op1',
            target_zone='poste_a',
            part_id=part_id,
            step_description=f'[{part_id}] Poste A (HC10DT) Op1 assembly -> poste_a_out',
            execute_fn=_poste_a_op1,
        )
        self._manage_workpiece('MARK_OP1_DONE', part_id, batch_id, holder='poste_a_out', stage='OP1_DONE')
        self._advance_plan_step('yaskawa_poste_a_op1')
        self._emit_trace('POSTE_A_OP1_DONE', part_id=part_id, station_id='poste_a')

        # 6. ZED 2 Poste A post_op1 inspection
        if enable_qc:
            _pub_prog(0.42, 'zed_inspect_post_op1', 'ZED 2 Poste A post-Op1 confirmation')
            self._sleep_interruptible(self._camera_settle_sec)
            post_res = self._inspect_part('poste_a', 'post_op1', part_id)
            self._advance_plan_step('zed_inspect_post_op1')
            self._emit_trace(
                'INSPECTION_POST_OP1',
                part_id=part_id,
                station_id='zed2_poste_a',
                status='OK' if post_res.conforming else 'WARN',
                details={
                    'part_detected': bool(post_res.part_detected),
                    'conforming': bool(post_res.conforming),
                    'confidence': round(float(post_res.confidence), 3),
                    'summary': post_res.summary,
                },
            )

        # 7. TIAGo inter-bloc transfer Bloc A (poste_a_out) -> Bloc B (poste_b_in)
        def _tiago_a_to_b():
            goal = TiagoTransport.Goal()
            goal.mission = self._tiago_a_to_b_mission
            goal.part_id = part_id
            goal.waypoint_name = 'poste_b'
            return self._call_action_sync(self._tiago_client, goal, '/usine40/tiago/transport')

        _pub_prog(0.52, 'tiago_transfer_a_to_b', 'TIAGo transporting Bloc A -> Bloc B')
        self._execute_authorized_step(
            action_type='tiago_transfer_a_to_b',
            target_zone='tiago',
            part_id=part_id,
            step_description=f'[{part_id}] TIAGo transfer Poste A -> Poste B',
            execute_fn=_tiago_a_to_b,
        )
        self._manage_workpiece('ATTACH', part_id, batch_id, holder='poste_b_in', stage='POSTE_B_IN')
        self._advance_plan_step('tiago_transfer_a_to_b')
        self._emit_trace('TIAGO_A_TO_B_DONE', part_id=part_id, station_id='tiago')

        # 8. Yaskawa HC10 Poste B Op2 condition & stage (picks from poste_b_in handoff)
        def _poste_b_op2():
            goal = ExecuteManipulation.Goal()
            goal.station_id = 'poste_b'
            goal.operation = (
                'OP2_CONDITION_AND_STAGE_SKEW' if simulated_defect else 'OP2_CONDITION_AND_STAGE'
            )
            goal.part_id = part_id
            goal.speed_scale = float(self._manip_speed_scale)
            return self._call_action_sync(
                self._poste_b_client, goal, '/usine40/manipulation/poste_b/execute'
            )

        _pub_prog(0.62, 'yaskawa_poste_b_op2', 'Poste B HC10 executing Op2 conditioning')
        self._execute_authorized_step(
            action_type='poste_b_op2',
            target_zone='poste_b',
            part_id=part_id,
            step_description=f'[{part_id}] Poste B (HC10) Op2 conditioning & QC staging',
            execute_fn=_poste_b_op2,
        )
        self._manage_workpiece(
            'MARK_OP2_DONE', part_id, batch_id, holder='poste_b_fixture', stage='OP2_QC_READY'
        )
        self._advance_plan_step('yaskawa_poste_b_op2')
        self._emit_trace('POSTE_B_OP2_DONE', part_id=part_id, station_id='poste_b')

        # 9. ZED 2 Poste B Quality Control (op2_qc)
        was_reworked = False
        conforming = True
        defect_type = ''
        if enable_qc:
            _pub_prog(0.70, 'zed_qc_poste_b', 'ZED 2 Poste B Op2 visual quality control')
            self._sleep_interruptible(self._camera_settle_sec)
            qc_res = self._inspect_part('poste_b', 'op2_qc', part_id)
            conforming = bool(qc_res.conforming)
            defect_type = str(qc_res.defect_type)
            self._advance_plan_step('zed_qc_poste_b')
            self._emit_trace(
                'INSPECTION_OP2_QC',
                part_id=part_id,
                station_id='zed2_poste_b',
                status='CONFORMING' if conforming else 'NON_CONFORMING',
                details={
                    'conforming': conforming,
                    'defect_type': defect_type,
                    'confidence': round(float(qc_res.confidence), 3),
                    'orientation_deg': round(float(qc_res.orientation_deg), 2),
                    'red_ratio': round(float(qc_res.red_ratio), 4),
                    'green_ratio': round(float(qc_res.green_ratio), 4),
                    'summary': qc_res.summary,
                },
            )

        # 10. Dynamic Rework Replanning Branch if NON_CONFORMING
        if not conforming:
            if not enable_rework:
                self._manage_workpiece(
                    'SCRAP',
                    part_id,
                    batch_id,
                    holder='scrap_bin',
                    stage='SCRAPPED',
                    quality_status='SCRAPPED',
                    defect_type=defect_type,
                )
                with self._lock:
                    cycle_s = self._kpi.record_part_scrapped(part_id)
                self._emit_trace(
                    'PART_SCRAPPED',
                    part_id=part_id,
                    station_id='poste_b',
                    status='SCRAPPED',
                    details={'reason': 'rework_disabled', 'defect_type': defect_type, 'cycle_sec': round(cycle_s, 2)},
                )
                _pub_prog(1.0, 'PART_SCRAPPED', f'{part_id} scrapped (rework disabled)')
                return

            rework_ok = self._execute_rework_branch(
                batch_id=batch_id,
                part_id=part_id,
                pub_prog=_pub_prog,
            )
            if not rework_ok:
                self._manage_workpiece(
                    'SCRAP',
                    part_id,
                    batch_id,
                    holder='scrap_bin',
                    stage='SCRAPPED',
                    quality_status='SCRAPPED',
                    defect_type='POST_REWORK_NOK',
                )
                with self._lock:
                    cycle_s = self._kpi.record_part_scrapped(part_id)
                self._emit_trace(
                    'PART_SCRAPPED',
                    part_id=part_id,
                    station_id='poste_b',
                    status='SCRAPPED',
                    details={'reason': 'failed_post_rework_qc', 'cycle_sec': round(cycle_s, 2)},
                )
                _pub_prog(1.0, 'PART_SCRAPPED', f'{part_id} scrapped after rework')
                return
            was_reworked = True

        # 11. Poste B Final Unload
        def _poste_b_unload():
            goal = ExecuteManipulation.Goal()
            goal.station_id = 'poste_b'
            goal.operation = 'OP2_FINAL_UNLOAD'
            goal.part_id = part_id
            goal.speed_scale = float(self._manip_speed_scale)
            return self._call_action_sync(
                self._poste_b_client, goal, '/usine40/manipulation/poste_b/execute'
            )

        _pub_prog(0.88, 'yaskawa_poste_b_unload', 'Poste B unloading conforming part to handoff')
        self._execute_authorized_step(
            action_type='op2_final_unload',
            target_zone='poste_b',
            part_id=part_id,
            step_description=f'[{part_id}] Poste B final unload -> poste_b_out',
            execute_fn=_poste_b_unload,
        )
        self._manage_workpiece(
            'ATTACH',
            part_id,
            batch_id,
            holder='poste_b_out',
            stage='READY_FOR_EXPEDITION',
            quality_status='CONFORMING',
        )
        self._advance_plan_step('yaskawa_poste_b_unload')
        self._emit_trace('POSTE_B_UNLOADED', part_id=part_id, station_id='poste_b')

        # 12. TIAGo Deliver Poste B -> Expedition
        def _tiago_to_expedition():
            goal = TiagoTransport.Goal()
            goal.mission = 'PICK_POSTE_B_DELIVER_EXPEDITION'
            goal.part_id = part_id
            goal.waypoint_name = 'expedition'
            return self._call_action_sync(self._tiago_client, goal, '/usine40/tiago/transport')

        _pub_prog(0.95, 'tiago_deliver_expedition', 'TIAGo delivering finished part to Expedition')
        self._execute_authorized_step(
            action_type='tiago_deliver_expedition',
            target_zone='tiago',
            part_id=part_id,
            step_description=f'[{part_id}] TIAGo transport Poste B -> Expedition',
            execute_fn=_tiago_to_expedition,
        )
        self._manage_workpiece(
            'MARK_SHIPPED',
            part_id,
            batch_id,
            holder='expedition',
            stage='SHIPPED',
            quality_status='CONFORMING',
        )
        self._advance_plan_step('tiago_deliver_expedition')

        with self._lock:
            cycle_s = self._kpi.record_part_completed(part_id, reworked=was_reworked)
        self._emit_trace(
            'PART_SHIPPED',
            part_id=part_id,
            station_id='expedition',
            status='REWORKED_OK' if was_reworked else 'FIRST_PASS_OK',
            details={'reworked': was_reworked, 'cycle_time_sec': round(cycle_s, 2)},
        )
        _pub_prog(1.0, 'PART_SHIPPED', f'{part_id} delivered to Expedition')

    def _execute_rework_branch(self, batch_id: str, part_id: str, pub_prog) -> bool:
        """Dynamic PlanSys2/POPF rework replanning and execution via Staubli TX2."""
        self._wait_until_runnable(f'[{part_id}] Dynamic PDDL replanning for Staubli rework', part_id)
        rework_plan = self._planner.plan_rework(part_id=part_id)
        self._set_plan_progress(rework_plan, completed_steps=0)
        self._emit_trace(
            'REWORK_REPLAN_GENERATED',
            part_id=part_id,
            station_id='plansys2',
            status='REPLANNING',
            details={
                'plan_type': 'rework',
                'planner_backend': rework_plan.planner_backend,
                'actions': rework_plan.action_names,
            },
        )
        pub_prog(0.73, 'stage_for_rework', 'NOK detected — replanned for Staubli TX2 rework')

        # 10a. Poste B stage for rework
        def _stage_rework():
            goal = ExecuteManipulation.Goal()
            goal.station_id = 'poste_b'
            goal.operation = 'OP2_STAGE_FOR_REWORK'
            goal.part_id = part_id
            goal.speed_scale = float(self._manip_speed_scale)
            return self._call_action_sync(
                self._poste_b_client, goal, '/usine40/manipulation/poste_b/execute'
            )

        self._execute_authorized_step(
            action_type='op2_stage_for_rework',
            target_zone='poste_b',
            part_id=part_id,
            step_description=f'[{part_id}] Poste B staging defective part onto Right slot_1',
            execute_fn=_stage_rework,
        )
        self._manage_workpiece(
            'ATTACH',
            part_id,
            batch_id,
            holder='right_shuttle',
            stage='STAGED_FOR_REWORK',
            quality_status='NON_CONFORMING',
        )
        self._advance_plan_step('stage_for_rework')
        self._emit_trace('STAGED_FOR_REWORK', part_id=part_id, station_id='poste_b')

        # 10b. Montrac Poste B -> Staubli
        def _convey_to_staubli():
            goal = ConveyPart.Goal()
            goal.route = 'POSTE_B_TO_STAUBLI'
            goal.part_id = part_id
            goal.speed_mps = float(self._montrac_speed_mps)
            return self._call_action_sync(self._montrac_client, goal, '/usine40/montrac/convey')

        pub_prog(0.76, 'montrac_convey_b_to_staubli', 'Montrac conveying Poste B -> Staubli TX2')
        self._execute_authorized_step(
            action_type='montrac_b_to_staubli',
            target_zone='montrac_right',
            part_id=part_id,
            step_description=f'[{part_id}] Montrac Right slot_1 -> slot_3 (Staubli)',
            execute_fn=_convey_to_staubli,
        )
        self._manage_workpiece('ATTACH', part_id, batch_id, holder='right_slot_3', stage='AT_STAUBLI')
        self._advance_plan_step('montrac_convey_b_to_staubli')
        self._emit_trace('MONTRAC_B_TO_STAUBLI_DONE', part_id=part_id, station_id='montrac')

        # 10c. Staubli TX2 Rework
        def _staubli_rework():
            goal = ExecuteManipulation.Goal()
            goal.station_id = 'staubli'
            goal.operation = 'REWORK_PART'
            goal.part_id = part_id
            goal.speed_scale = float(self._manip_speed_scale)
            return self._call_action_sync(
                self._staubli_client, goal, '/usine40/manipulation/staubli/execute'
            )

        pub_prog(0.80, 'staubli_rework', 'Staubli TX2 executing precision rework')
        self._execute_authorized_step(
            action_type='staubli_rework',
            target_zone='staubli',
            part_id=part_id,
            step_description=f'[{part_id}] Staubli TX2 precision defect rework',
            execute_fn=_staubli_rework,
        )
        # Rework clears the defect -> Gazebo swaps visual variant from RED to BRIGHT GREEN
        self._manage_workpiece(
            'MARK_REWORKED',
            part_id,
            batch_id,
            holder='right_shuttle',
            stage='REWORKED',
            quality_status='PENDING_RECHECK',
        )
        self._advance_plan_step('staubli_rework')
        self._emit_trace('STAUBLI_REWORK_DONE', part_id=part_id, station_id='staubli')

        # 10d. Montrac Staubli -> Poste B
        def _convey_from_staubli():
            goal = ConveyPart.Goal()
            goal.route = 'STAUBLI_TO_POSTE_B'
            goal.part_id = part_id
            goal.speed_mps = float(self._montrac_speed_mps)
            return self._call_action_sync(self._montrac_client, goal, '/usine40/montrac/convey')

        pub_prog(0.83, 'montrac_convey_staubli_to_b', 'Montrac returning reworked part to Poste B')
        self._execute_authorized_step(
            action_type='montrac_staubli_to_b',
            target_zone='montrac_right',
            part_id=part_id,
            step_description=f'[{part_id}] Montrac Right slot_3 -> slot_1 (Poste B)',
            execute_fn=_convey_from_staubli,
        )
        self._manage_workpiece(
            'ATTACH', part_id, batch_id, holder='right_shuttle', stage='RETURNED_FROM_REWORK'
        )
        self._advance_plan_step('montrac_convey_staubli_to_b')
        self._emit_trace('MONTRAC_STAUBLI_TO_B_DONE', part_id=part_id, station_id='montrac')

        # 10e. Poste B restage reworked part from intra-Bloc-B right shuttle onto QC fixture
        def _poste_b_restage():
            goal = ExecuteManipulation.Goal()
            goal.station_id = 'poste_b'
            goal.operation = 'OP2_RESTAGE_FROM_SHUTTLE'
            goal.part_id = part_id
            goal.speed_scale = float(self._manip_speed_scale)
            return self._call_action_sync(
                self._poste_b_client, goal, '/usine40/manipulation/poste_b/execute'
            )

        pub_prog(0.85, 'yaskawa_poste_b_recheck', 'Poste B staging reworked part for QC recheck')
        self._execute_authorized_step(
            action_type='poste_b_recheck',
            target_zone='poste_b',
            part_id=part_id,
            step_description=f'[{part_id}] Poste B restaging reworked part on QC fixture',
            execute_fn=_poste_b_restage,
        )
        self._manage_workpiece(
            'ATTACH', part_id, batch_id, holder='poste_b_fixture', stage='POST_REWORK_QC_READY'
        )
        self._advance_plan_step('yaskawa_poste_b_recheck')

        # 10f. ZED 2 Poste B post_rework_qc verification
        pub_prog(0.86, 'zed_qc_post_rework', 'ZED 2 Poste B post-rework visual confirmation')
        self._sleep_interruptible(self._camera_settle_sec)
        recheck_res = self._inspect_part('poste_b', 'post_rework_qc', part_id)
        recheck_ok = bool(recheck_res.conforming)
        self._advance_plan_step('zed_qc_post_rework')
        self._emit_trace(
            'INSPECTION_POST_REWORK_QC',
            part_id=part_id,
            station_id='zed2_poste_b',
            status='CONFORMING' if recheck_ok else 'NON_CONFORMING',
            details={
                'conforming': recheck_ok,
                'defect_type': recheck_res.defect_type,
                'confidence': round(float(recheck_res.confidence), 3),
                'summary': recheck_res.summary,
            },
        )
        return recheck_ok

    # ------------------------------------------------------------------
    # 2 Hz KPI publisher
    # ------------------------------------------------------------------

    def _on_kpi_timer(self) -> None:
        with self._lock:
            snap = self._kpi.snapshot()
        msg = CellKpi()
        msg.stamp = self.get_clock().now().to_msg()
        msg.line_state = snap.line_state
        msg.active_batch_id = snap.active_batch_id
        msg.target_quantity = int(snap.target_quantity)
        msg.parts_started = int(snap.parts_started)
        msg.parts_completed = int(snap.parts_completed)
        msg.parts_conforming_first_pass = int(snap.parts_conforming_first_pass)
        msg.parts_reworked = int(snap.parts_reworked)
        msg.parts_scrapped = int(snap.parts_scrapped)
        msg.wip_count = int(snap.wip_count)
        msg.availability_ratio = float(snap.availability_ratio)
        msg.performance_ratio = float(snap.performance_ratio)
        msg.quality_ratio = float(snap.quality_ratio)
        msg.oee_trs = float(snap.oee_trs)
        msg.conformity_rate = float(snap.conformity_rate)
        msg.cadence_parts_per_hour = float(snap.cadence_parts_per_hour)
        msg.avg_cycle_time_sec = float(snap.avg_cycle_time_sec)
        msg.elapsed_sec = float(snap.elapsed_sec)
        msg.current_step_description = snap.current_step_description
        msg.active_plan_json = snap.active_plan_json
        self._kpi_pub.publish(msg)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = ProductionOrchestratorNode()
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._abort_event.set()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
