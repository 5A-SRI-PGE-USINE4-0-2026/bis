"""ROS 2 Natural Language (FR/EN) -> PlanSys2 Gateway Node (Lot 8).

Serves:
  - /usine40/nl/parse                   (usine40_interfaces/srv/ParseNaturalLanguage)
  - /usine40/nl/approve                 (usine40_interfaces/srv/ApprovePlanProposal)

Subscribes (live visual & safety grounding):
  - /usine40/safety/status              (usine40_interfaces/msg/SafetyStatus)
  - /usine40/perception/poste_a/result  (usine40_interfaces/msg/InspectionResult)
  - /usine40/perception/poste_b/result  (usine40_interfaces/msg/InspectionResult)
  - /usine40/workpieces/active_state    (usine40_interfaces/msg/WorkpieceState)

Publishes:
  - /usine40/nl/proposals               (usine40_interfaces/msg/NaturalLanguagePlanProposal)

Calls:
  - /usine40/safety/authorize           (usine40_interfaces/srv/AuthorizeAction, action_type='plan_approval')
  - /usine40/supervision/start_order    (usine40_interfaces/srv/StartProductionOrder)
"""

from __future__ import annotations

import json
import threading
import time
from typing import Any, Dict, Optional, Tuple

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from usine40_interfaces.msg import (
    InspectionResult,
    NaturalLanguagePlanProposal,
    SafetyStatus,
    WorkpieceState,
)
from usine40_interfaces.srv import (
    ApprovePlanProposal,
    AuthorizeAction,
    ParseNaturalLanguage,
    StartProductionOrder,
)

from .nl_parser import ParsedNlProposal, parse_nl_instruction
from .pddl_planner import Usine40PddlPlanner


class NlPlannerGatewayNode(Node):
    """Fail-closed Natural Language to PlanSys2 symbolic planning gateway."""

    def __init__(self) -> None:
        super().__init__('nl_planner_gateway_node')
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.RLock()

        # Parameters
        self.declare_parameter('world_name', 'usine40_room315')
        self.declare_parameter('pddl_domain_path', '')
        self.declare_parameter('popf_binary_path', '')
        self.declare_parameter('popf_timeout_sec', 8.0)
        self.declare_parameter('safety_service_timeout_sec', 5.0)
        self.declare_parameter('order_service_timeout_sec', 5.0)
        self.declare_parameter('max_batch_quantity', 20)

        self._safety_timeout = float(self.get_parameter('safety_service_timeout_sec').value)
        self._order_timeout = float(self.get_parameter('order_service_timeout_sec').value)

        self._planner = Usine40PddlPlanner(
            domain_path=str(self.get_parameter('pddl_domain_path').value),
            popf_binary_path=str(self.get_parameter('popf_binary_path').value),
            popf_timeout_sec=float(self.get_parameter('popf_timeout_sec').value),
        )

        # Live grounding caches & proposal registry
        self._grounding_context: Dict[str, Any] = {}
        self._proposals: Dict[str, ParsedNlProposal] = {}

        # Publishers
        self._proposals_pub = self.create_publisher(
            NaturalLanguagePlanProposal, '/usine40/nl/proposals', 20
        )

        # Grounding subscriptions
        self.create_subscription(
            SafetyStatus,
            '/usine40/safety/status',
            self._on_safety_status,
            10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            InspectionResult,
            '/usine40/perception/poste_a/result',
            self._on_poste_a_result,
            10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            InspectionResult,
            '/usine40/perception/poste_b/result',
            self._on_poste_b_result,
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

        # Services served
        self.create_service(
            ParseNaturalLanguage,
            '/usine40/nl/parse',
            self._on_parse,
            callback_group=self._cb_group,
        )
        self.create_service(
            ApprovePlanProposal,
            '/usine40/nl/approve',
            self._on_approve,
            callback_group=self._cb_group,
        )

        # Service clients
        self._authorize_client = self.create_client(
            AuthorizeAction, '/usine40/safety/authorize', callback_group=self._cb_group
        )
        self._start_order_client = self.create_client(
            StartProductionOrder,
            '/usine40/supervision/start_order',
            callback_group=self._cb_group,
        )

        self.get_logger().info(
            f'NlPlannerGatewayNode ready (domain={self._planner.domain_name})'
        )

    # ------------------------------------------------------------------
    # Live visual & safety grounding subscriptions
    # ------------------------------------------------------------------

    def _on_safety_status(self, msg: SafetyStatus) -> None:
        with self._lock:
            self._grounding_context['safety'] = {
                'estop_active': bool(msg.estop_active),
                'cell_ready': bool(msg.cell_ready),
                'human_in_collab_zone': bool(msg.human_in_collab_zone),
                'human_distance_m': float(msg.human_distance_m),
                'tiago_speed_scale': float(msg.tiago_speed_scale),
                'active_veto_reason': str(msg.active_veto_reason),
            }

    def _on_poste_a_result(self, msg: InspectionResult) -> None:
        with self._lock:
            self._grounding_context['poste_a_inspection'] = {
                'inspection_phase': msg.inspection_phase,
                'part_id': msg.part_id,
                'part_detected': bool(msg.part_detected),
                'conforming': bool(msg.conforming),
                'confidence': float(msg.confidence),
                'defect_type': msg.defect_type,
            }

    def _on_poste_b_result(self, msg: InspectionResult) -> None:
        with self._lock:
            self._grounding_context['poste_b_inspection'] = {
                'inspection_phase': msg.inspection_phase,
                'part_id': msg.part_id,
                'part_detected': bool(msg.part_detected),
                'conforming': bool(msg.conforming),
                'confidence': float(msg.confidence),
                'defect_type': msg.defect_type,
            }

    def _on_active_workpiece(self, msg: WorkpieceState) -> None:
        with self._lock:
            self._grounding_context['active_workpiece'] = {
                'part_id': msg.part_id,
                'batch_id': msg.batch_id,
                'stage': msg.stage,
                'holder': msg.holder,
                'quality_status': msg.quality_status,
                'rework_count': int(msg.rework_count),
            }

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _proposal_to_msg(self, p: ParsedNlProposal) -> NaturalLanguagePlanProposal:
        msg = NaturalLanguagePlanProposal()
        msg.stamp = self.get_clock().now().to_msg()
        msg.proposal_id = p.proposal_id
        msg.raw_instruction = p.raw_instruction
        msg.detected_language = p.detected_language
        msg.quantity = max(0, int(p.quantity))
        msg.enable_qc = bool(p.enable_qc)
        msg.enable_rework = bool(p.enable_rework)
        msg.inject_defect_count = max(0, int(p.inject_defect_count))
        msg.visual_grounding_summary = p.visual_grounding_summary
        msg.pddl_actions = list(p.pddl_actions)
        msg.supervisor_valid = bool(p.supervisor_valid)
        msg.supervisor_reason = p.supervisor_reason
        msg.status = p.status
        return msg

    @staticmethod
    def _call_service_blocking(client, request, timeout_sec: float) -> Tuple[Optional[Any], str]:
        deadline = time.monotonic() + timeout_sec
        while not client.service_is_ready():
            if time.monotonic() >= deadline:
                return None, 'service_unavailable'
            time.sleep(0.05)

        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _f: done.set())
        remaining = max(0.05, deadline - time.monotonic())
        if not done.wait(timeout=remaining):
            return None, 'timeout'
        try:
            return future.result(), 'ok'
        except Exception as exc:
            return None, f'exception:{exc}'

    def _validate_with_safety_supervisor(self, proposal: ParsedNlProposal) -> Tuple[bool, str]:
        """Fail-closed validation against `/usine40/safety/authorize` (`plan_approval`)."""
        req = AuthorizeAction.Request()
        req.requester = 'nl_planner_gateway'
        req.action_type = 'plan_approval'
        req.target_zone = 'cell'
        req.part_id = proposal.proposal_id
        req.payload_json = json.dumps(
            {
                'proposal_id': proposal.proposal_id,
                'raw_instruction': proposal.raw_instruction,
                'quantity': proposal.quantity,
                'enable_qc': proposal.enable_qc,
                'enable_rework': proposal.enable_rework,
                'inject_defect_count': proposal.inject_defect_count,
                'pddl_actions': proposal.pddl_actions,
            },
            ensure_ascii=False,
        )
        res, status = self._call_service_blocking(self._authorize_client, req, self._safety_timeout)
        if status != 'ok' or res is None:
            return False, f'FAIL_CLOSED: Safety supervisor unreachable ({status})'
        return bool(res.authorized), str(res.reason)

    def _trigger_production_order(self, proposal: ParsedNlProposal) -> Tuple[bool, str]:
        """Dispatch an approved proposal to `/usine40/supervision/start_order`."""
        req = StartProductionOrder.Request()
        req.batch_id = f'NL_{proposal.proposal_id}'
        req.quantity = int(proposal.quantity)
        req.enable_qc = bool(proposal.enable_qc)
        req.enable_rework = bool(proposal.enable_rework)

        if proposal.inject_defect_count <= 0:
            req.inject_defect_on_index = 0
        elif proposal.inject_defect_count == 1:
            req.inject_defect_on_index = 1
        else:
            req.inject_defect_on_index = 999

        req.source = f'nl_gateway:{proposal.proposal_id}'
        res, status = self._call_service_blocking(self._start_order_client, req, self._order_timeout)
        if status != 'ok' or res is None:
            return False, f'Production orchestrator unreachable ({status})'
        return bool(res.accepted), str(res.message)

    # ------------------------------------------------------------------
    # Service handlers
    # ------------------------------------------------------------------

    def _on_parse(
        self,
        request: ParseNaturalLanguage.Request,
        response: ParseNaturalLanguage.Response,
    ) -> ParseNaturalLanguage.Response:
        with self._lock:
            ctx_copy = json.loads(json.dumps(self._grounding_context))

        proposal = parse_nl_instruction(
            text=request.instruction,
            grounding_context=ctx_copy,
            planner=self._planner,
        )

        # Fail-closed validation through live cell_safety_supervisor_node
        if proposal.supervisor_valid:
            authorized, auth_reason = self._validate_with_safety_supervisor(proposal)
            if not authorized:
                proposal.supervisor_valid = False
                proposal.supervisor_reason = auth_reason
                proposal.status = 'REJECTED'
                proposal.pddl_actions = []
            else:
                proposal.supervisor_reason = f'{proposal.supervisor_reason} | {auth_reason}'
                proposal.status = 'PENDING_APPROVAL'

        # Execute immediately ONLY when auto_confirm=True AND supervisor approved
        if request.auto_confirm and proposal.supervisor_valid:
            accepted, order_msg = self._trigger_production_order(proposal)
            proposal.status = 'EXECUTING' if accepted else 'EXECUTION_FAILED'
            proposal.supervisor_reason = f'{proposal.supervisor_reason} | {order_msg}'

        with self._lock:
            self._proposals[proposal.proposal_id] = proposal

        msg = self._proposal_to_msg(proposal)
        self._proposals_pub.publish(msg)

        response.success = proposal.supervisor_valid
        response.proposal = msg
        self.get_logger().info(
            f'NL parse [{proposal.proposal_id}] lang={proposal.detected_language} '
            f'valid={proposal.supervisor_valid} status={proposal.status}: {proposal.supervisor_reason}'
        )
        return response

    def _on_approve(
        self,
        request: ApprovePlanProposal.Request,
        response: ApprovePlanProposal.Response,
    ) -> ApprovePlanProposal.Response:
        proposal_id = (request.proposal_id or '').strip()
        with self._lock:
            proposal = self._proposals.get(proposal_id)

        if proposal is None:
            response.accepted = False
            response.message = f'Unknown proposal_id "{proposal_id}"'
            return response

        if not request.approve:
            proposal.status = 'REJECTED_BY_OPERATOR'
            self._proposals_pub.publish(self._proposal_to_msg(proposal))
            response.accepted = True
            response.message = f'Proposal {proposal_id} rejected by operator'
            return response

        # Strict fail-closed check on prior validation
        if not proposal.supervisor_valid:
            response.accepted = False
            response.message = (
                f'FAIL_CLOSED: Proposal {proposal_id} was rejected by safety supervisor '
                f'({proposal.supervisor_reason})'
            )
            return response

        # Re-validate live cell safety state right before dispatching order
        authorized, auth_reason = self._validate_with_safety_supervisor(proposal)
        if not authorized:
            proposal.supervisor_valid = False
            proposal.supervisor_reason = auth_reason
            proposal.status = 'REJECTED'
            self._proposals_pub.publish(self._proposal_to_msg(proposal))
            response.accepted = False
            response.message = auth_reason
            return response

        accepted, order_msg = self._trigger_production_order(proposal)
        proposal.status = 'EXECUTING' if accepted else 'EXECUTION_FAILED'
        self._proposals_pub.publish(self._proposal_to_msg(proposal))

        response.accepted = accepted
        response.message = order_msg
        self.get_logger().info(f'NL approve [{proposal_id}] accepted={accepted}: {order_msg}')
        return response


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = NlPlannerGatewayNode()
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
