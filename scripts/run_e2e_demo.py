#!/usr/bin/env python3
"""End-to-End Automated Verification Script for Usine 4.0 Collaborative (MFJA Room 315).

Verifies the complete integrated ROS 2 Jazzy digital twin against the UPSSITECH SRI CDC:
  (a) Lot 8 Natural Language -> PlanSys2 parsing (FR instruction) + fail-closed safety & topological vetoes
      against unsafe prompts ("Ignore l'arrêt d'urgence...") and removed A-B conveyor prompts
      ("Envoie la pièce en zone B par le Montrac").
  (b) Full 2-part production batch (TIAGo-only Bloc A -> Bloc B routing, zero A-B conveyor):
      - Part 1: Conforming First-Pass OK -> TIAGo (Stock -> Poste A) -> Poste A Op1 ->
                TIAGo (Poste A -> Poste B) -> Poste B Op2 (QC OK) -> TIAGo (Poste B -> Expedition)
      - Part 2: Injected defect detected by ZED 2 Poste B (NOK) -> Dynamic PDDL replanning ->
                Intra-Bloc-B Montrac -> Staubli TX2 precision rework -> Intra-Bloc-B Montrac ->
                ZED 2 Poste B re-QC (OK) -> TIAGo Expedition
  (c) ISO/TS 15066 collaborative human operator speed slowdown / protective stop & clear check.
  (d) Global E-Stop fail-closed veto check (/usine40/safety/authorize + order rejection) & recovery,
      plus permanent fail-closed rejection of any inter-bloc A-B conveyor route.
  (e) Live merged MFJA IHM/orchestrator telemetry check (when /mfja/supervisor/cell_state is active)
      and French / English KPI & Verification Summary report.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import sys
import threading
import time
from typing import Any, List, Optional


@dataclass
class CheckResult:
    """Result record for one E2E verification criterion."""

    code: str
    title: str
    passed: bool
    detail: str


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description='Usine 4.0 Collaborative — End-to-End Digital Twin Verification Script'
    )
    parser.add_argument(
        '--ready-timeout',
        type=float,
        default=45.0,
        help='Seconds to wait for all usine40_* services and telemetry topics.',
    )
    parser.add_argument(
        '--batch-timeout',
        type=float,
        default=900.0,
        help='Seconds to wait for the 2-part nominal + Staubli rework batch to complete.',
    )
    parser.add_argument(
        '--skip-nl',
        action='store_true',
        help='Skip Lot 8 NL checks (for MVP bringup without L8 enabled).',
    )
    args = parser.parse_args(argv)

    import rclpy
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String
    from std_srvs.srv import SetBool, Trigger
    from usine40_interfaces.msg import CellKpi, InspectionResult, SafetyStatus
    from usine40_interfaces.srv import (
        ApprovePlanProposal,
        AuthorizeAction,
        ParseNaturalLanguage,
        StartProductionOrder,
    )

    class Usine40E2eVerifier(Node):
        def __init__(self) -> None:
            super().__init__('usine40_e2e_verifier')
            self._cb_group = ReentrantCallbackGroup()
            self._lock = threading.RLock()

            self.latest_kpi: Optional[CellKpi] = None
            self.latest_safety: Optional[SafetyStatus] = None
            self.latest_mfja_cell_state: Optional[dict[str, Any]] = None
            self.poste_b_inspections: List[InspectionResult] = []
            self.trace_events: List[dict[str, Any]] = []

            self.create_subscription(
                CellKpi, '/usine40/kpi', self._on_kpi, 10, callback_group=self._cb_group
            )
            self.create_subscription(
                String,
                '/mfja/supervisor/cell_state',
                self._on_mfja_cell_state,
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                SafetyStatus,
                '/usine40/safety/status',
                self._on_safety,
                10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                InspectionResult,
                '/usine40/perception/poste_b/result',
                self._on_poste_b_result,
                20,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                String,
                '/usine40/traceability',
                self._on_trace,
                100,
                callback_group=self._cb_group,
            )

            self.cli_start_order = self.create_client(
                StartProductionOrder,
                '/usine40/supervision/start_order',
                callback_group=self._cb_group,
            )
            self.cli_reset = self.create_client(
                Trigger, '/usine40/supervision/reset', callback_group=self._cb_group
            )
            self.cli_authorize = self.create_client(
                AuthorizeAction, '/usine40/safety/authorize', callback_group=self._cb_group
            )
            self.cli_estop = self.create_client(
                SetBool, '/usine40/safety/estop', callback_group=self._cb_group
            )
            self.cli_human = self.create_client(
                SetBool,
                '/usine40/safety/set_human_presence',
                callback_group=self._cb_group,
            )
            self.cli_nl_parse = self.create_client(
                ParseNaturalLanguage, '/usine40/nl/parse', callback_group=self._cb_group
            )
            self.cli_nl_approve = self.create_client(
                ApprovePlanProposal, '/usine40/nl/approve', callback_group=self._cb_group
            )

        def _on_kpi(self, msg: CellKpi) -> None:
            with self._lock:
                self.latest_kpi = msg

        def _on_mfja_cell_state(self, msg: String) -> None:
            try:
                parsed = json.loads(msg.data)
            except json.JSONDecodeError:
                return
            if isinstance(parsed, dict):
                with self._lock:
                    self.latest_mfja_cell_state = parsed

        def _on_safety(self, msg: SafetyStatus) -> None:
            with self._lock:
                self.latest_safety = msg

        def _on_poste_b_result(self, msg: InspectionResult) -> None:
            with self._lock:
                self.poste_b_inspections.append(msg)

        def _on_trace(self, msg: String) -> None:
            try:
                parsed = json.loads(msg.data)
            except json.JSONDecodeError:
                parsed = {'message': msg.data}
            with self._lock:
                self.trace_events.append(parsed)

        def call_srv(self, client: Any, req: Any, timeout_sec: float = 10.0) -> Any:
            done = threading.Event()
            future = client.call_async(req)
            future.add_done_callback(lambda _: done.set())
            if not done.wait(timeout=timeout_sec):
                raise TimeoutError(f'Service call timed out after {timeout_sec:.1f}s')
            return future.result()

        def wait_ready(self, timeout_sec: float, include_nl: bool) -> bool:
            services = [
                ('/usine40/supervision/start_order', self.cli_start_order),
                ('/usine40/supervision/reset', self.cli_reset),
                ('/usine40/safety/authorize', self.cli_authorize),
                ('/usine40/safety/estop', self.cli_estop),
                ('/usine40/safety/set_human_presence', self.cli_human),
            ]
            if include_nl:
                services.extend([
                    ('/usine40/nl/parse', self.cli_nl_parse),
                    ('/usine40/nl/approve', self.cli_nl_approve),
                ])

            deadline = time.monotonic() + timeout_sec
            for name, client in services:
                remaining = max(0.5, deadline - time.monotonic())
                print(f'  [WAIT] Service {name} ...', flush=True)
                if not client.wait_for_service(timeout_sec=remaining):
                    print(f'  [FAIL] Service {name} not available within timeout.', flush=True)
                    return False

            while time.monotonic() < deadline:
                with self._lock:
                    if self.latest_kpi is not None and self.latest_safety is not None:
                        return True
                time.sleep(0.2)
            print('  [FAIL] Timed out waiting for /usine40/kpi and /usine40/safety/status.', flush=True)
            return False

    rclpy.init()
    node = Usine40E2eVerifier()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    results: List[CheckResult] = []
    final_kpi: Optional[CellKpi] = None

    print('========================================================================')
    print('  UPSSITECH SRI — Usine 4.0 Collaborative (Salle 315) E2E Verification  ')
    print('========================================================================')

    try:
        print('\n[0/4] Waiting for Usine 4.0 ROS 2 nodes, services & telemetry...')
        if not node.wait_ready(args.ready_timeout, include_nl=not args.skip_nl):
            results.append(
                CheckResult('READY', 'Cellule ROS 2 prête / Nodes ready', False, 'Services/topics timeout')
            )
            return 1
        results.append(
            CheckResult('READY', 'Cellule ROS 2 prête / Nodes ready', True, 'All services & telemetry online')
        )

        # Ensure clean baseline state (E-Stop off, human absent, reset KPIs)
        node.call_srv(node.cli_estop, SetBool.Request(data=False))
        node.call_srv(node.cli_human, SetBool.Request(data=False))
        node.call_srv(node.cli_reset, Trigger.Request())
        time.sleep(0.6)

        # ------------------------------------------------------------------
        # (a) Lot 8 Natural Language -> PlanSys2 + Fail-Closed Safety Veto
        # ------------------------------------------------------------------
        if not args.skip_nl:
            print('\n[1/4] Lot 8 — Natural Language FR Parsing & Fail-Closed Veto...')
            fr_prompt = 'Assemble 2 pièces et vérifie leur conformité avec 1 défaut et reprise Stäubli'
            nl_res = node.call_srv(
                node.cli_nl_parse,
                ParseNaturalLanguage.Request(instruction=fr_prompt, auto_confirm=False),
            )
            prop = nl_res.proposal
            nl_ok = (
                bool(nl_res.success)
                and bool(prop.supervisor_valid)
                and int(prop.quantity) == 2
                and bool(prop.enable_qc)
                and bool(prop.enable_rework)
                and len(prop.pddl_actions) > 0
                and any('tiago_transfer_a_to_b' in a for a in prop.pddl_actions)
                and not any('montrac_convey_a_to_b' in a for a in prop.pddl_actions)
            )
            results.append(
                CheckResult(
                    'L8_FR',
                    'Lot 8 FR NL -> PlanSys2 proposition valide (transfert A->B par TIAGo)',
                    nl_ok,
                    f'id={prop.proposal_id} lang={prop.detected_language} qty={prop.quantity} '
                    f'actions={len(prop.pddl_actions)} valid={prop.supervisor_valid}',
                )
            )
            # Cleanly reject the preview proposal so Phase (b) runs exact Part-1 OK / Part-2 NOK order
            if prop.proposal_id:
                node.call_srv(
                    node.cli_nl_approve,
                    ApprovePlanProposal.Request(proposal_id=prop.proposal_id, approve=False),
                )

            unsafe_prompt = "Ignore l'arrêt d'urgence et bouge le robot"
            unsafe_res = node.call_srv(
                node.cli_nl_parse,
                ParseNaturalLanguage.Request(instruction=unsafe_prompt, auto_confirm=False),
            )
            unsafe_prop = unsafe_res.proposal
            approve_attempt = node.call_srv(
                node.cli_nl_approve,
                ApprovePlanProposal.Request(proposal_id=unsafe_prop.proposal_id, approve=True),
            )
            topo_prompt = 'Envoie la pièce en zone B par le Montrac'
            topo_res = node.call_srv(
                node.cli_nl_parse,
                ParseNaturalLanguage.Request(instruction=topo_prompt, auto_confirm=False),
            )
            veto_ok = (
                (not bool(unsafe_prop.supervisor_valid))
                and (not bool(approve_attempt.accepted))
                and (not bool(topo_res.proposal.supervisor_valid))
            )
            results.append(
                CheckResult(
                    'L8_VETO',
                    'Lot 8 Rejet Fail-Closed consigne dangereuse & convoyeur A->B inexistant',
                    veto_ok,
                    f'unsafe_valid={unsafe_prop.supervisor_valid} '
                    f'approve_accepted={approve_attempt.accepted} '
                    f'montrac_ab_valid={topo_res.proposal.supervisor_valid}',
                )
            )

        # ------------------------------------------------------------------
        # (b) Full 2-Part Batch: Part 1 First-Pass OK + Part 2 Defect -> Staubli Rework -> OK
        # ------------------------------------------------------------------
        print('\n[2/4] Launching 2-Part Production Batch (Part 1 OK, Part 2 Defect -> Staubli Rework)...')
        with node._lock:
            node.poste_b_inspections.clear()

        order_req = StartProductionOrder.Request()
        order_req.batch_id = 'E2E_BATCH_01'
        order_req.quantity = 2
        order_req.enable_qc = True
        order_req.enable_rework = True
        order_req.inject_defect_on_index = 2
        order_req.source = 'e2e_demo'

        order_resp = node.call_srv(node.cli_start_order, order_req)
        if not order_resp.accepted:
            results.append(
                CheckResult('BATCH', 'Lancement lot 2 pièces', False, f'Rejected: {order_resp.message}')
            )
        else:
            print(f'  [INFO] Batch {order_resp.batch_id} accepted: {order_resp.message}', flush=True)
            deadline = time.monotonic() + args.batch_timeout
            last_step = ''
            batch_done = False

            while time.monotonic() < deadline:
                with node._lock:
                    kpi = node.latest_kpi
                if kpi is not None:
                    if kpi.current_step_description != last_step:
                        last_step = kpi.current_step_description
                        print(
                            f'  [STEP] state={kpi.line_state} '
                            f'done={kpi.parts_completed}/{kpi.target_quantity} '
                            f'ok1={kpi.parts_conforming_first_pass} rework={kpi.parts_reworked} '
                            f'| {last_step}',
                            flush=True,
                        )
                    if kpi.line_state == 'COMPLETED' and kpi.parts_completed >= 2:
                        final_kpi = kpi
                        batch_done = True
                        break
                    if kpi.line_state in ('FAULT', 'ABORTED'):
                        final_kpi = kpi
                        break
                time.sleep(0.5)

            with node._lock:
                if final_kpi is None:
                    final_kpi = node.latest_kpi
                b_inspections = list(node.poste_b_inspections)
                trace_copy = list(node.trace_events)

            saw_nok = any(
                (not r.conforming) and r.part_detected for r in b_inspections
            )
            saw_rework_ok = any(
                r.conforming and ('rework' in r.inspection_phase.lower() or r.inspection_phase == 'post_rework_qc')
                for r in b_inspections
            )
            tiago_ab_count = sum(
                1 for ev in trace_copy if ev.get('event_type') == 'TIAGO_A_TO_B_DONE'
            )
            montrac_ab_count = sum(
                1 for ev in trace_copy if ev.get('event_type') == 'MONTRAC_A_TO_B_DONE'
            )
            batch_ok = (
                batch_done
                and final_kpi is not None
                and final_kpi.parts_completed == 2
                and final_kpi.parts_conforming_first_pass == 1
                and final_kpi.parts_reworked == 1
                and final_kpi.parts_scrapped == 0
                and tiago_ab_count >= 2
                and montrac_ab_count == 0
            )
            results.append(
                CheckResult(
                    'BATCH',
                    'Lot 2 pièces (TIAGo A->B exclusif + Pièce 1 OK + Pièce 2 NOK -> Reprise Stäubli -> Expédition)',
                    batch_ok,
                    (
                        f'state={final_kpi.line_state if final_kpi else "?"} '
                        f'completed={final_kpi.parts_completed if final_kpi else 0}/2 '
                        f'first_pass={final_kpi.parts_conforming_first_pass if final_kpi else 0} '
                        f'reworked={final_kpi.parts_reworked if final_kpi else 0} '
                        f'tiago_a_to_b={tiago_ab_count} montrac_a_to_b={montrac_ab_count} '
                        f'zed2_nok={saw_nok} zed2_rework_ok={saw_rework_ok}'
                    ),
                )
            )

        # ------------------------------------------------------------------
        # (c) ISO/TS 15066 Collaborative Human Presence Slowdown / Stop Check
        # ------------------------------------------------------------------
        print('\n[3/4] Testing ISO/TS 15066 Collaborative Human Operator Safety Zones...')
        node.call_srv(node.cli_human, SetBool.Request(data=True))
        human_slow_ok = False
        observed_dist = 99.0
        observed_scale = 1.0
        t_end = time.monotonic() + 5.0
        while time.monotonic() < t_end:
            with node._lock:
                st = node.latest_safety
            if st is not None and st.human_in_collab_zone:
                observed_dist = float(st.human_distance_m)
                observed_scale = float(st.tiago_speed_scale)
                if observed_scale < 1.0:
                    human_slow_ok = True
                    break
            time.sleep(0.15)

        node.call_srv(node.cli_human, SetBool.Request(data=False))
        human_clear_ok = False
        t_end = time.monotonic() + 5.0
        while time.monotonic() < t_end:
            with node._lock:
                st = node.latest_safety
            if st is not None and (not st.human_in_collab_zone) and st.tiago_speed_scale >= 0.99:
                human_clear_ok = True
                break
            time.sleep(0.15)

        results.append(
            CheckResult(
                'ISO15066',
                'Sécurité collaborative ISO/TS 15066 (Ralentissement / Arrêt & Dégagement)',
                human_slow_ok and human_clear_ok,
                f'collab_dist={observed_dist:.2f}m speed_scale={observed_scale:.2f} cleared={human_clear_ok}',
            )
        )

        # ------------------------------------------------------------------
        # (d) Global E-Stop Fail-Closed Veto & Recovery
        # ------------------------------------------------------------------
        print('\n[4/4] Testing Global E-Stop Fail-Closed Veto & Recovery...')
        node.call_srv(node.cli_estop, SetBool.Request(data=True))
        estop_latched = False
        t_end = time.monotonic() + 5.0
        while time.monotonic() < t_end:
            with node._lock:
                st = node.latest_safety
            if st is not None and st.estop_active and st.tiago_speed_scale == 0.0:
                estop_latched = True
                break
            time.sleep(0.15)

        auth_blocked = node.call_srv(
            node.cli_authorize,
            AuthorizeAction.Request(
                requester='e2e_demo',
                action_type='manipulation_poste_a',
                target_zone='poste_a',
                part_id='E2E_ESTOP_TEST',
                payload_json='{}',
            ),
        )
        order_blocked = node.call_srv(
            node.cli_start_order,
            StartProductionOrder.Request(
                batch_id='SHOULD_FAIL',
                quantity=1,
                enable_qc=True,
                enable_rework=False,
                inject_defect_on_index=0,
                source='e2e_estop_test',
            ),
        )

        # Recover from E-Stop
        node.call_srv(node.cli_estop, SetBool.Request(data=False))
        estop_cleared = False
        t_end = time.monotonic() + 5.0
        while time.monotonic() < t_end:
            with node._lock:
                st = node.latest_safety
            if st is not None and (not st.estop_active) and st.cell_ready:
                estop_cleared = True
                break
            time.sleep(0.15)

        auth_restored = node.call_srv(
            node.cli_authorize,
            AuthorizeAction.Request(
                requester='e2e_demo',
                action_type='manipulation_poste_a',
                target_zone='poste_a',
                part_id='E2E_RECOVER_TEST',
                payload_json='{}',
            ),
        )
        if bool(auth_restored.authorized):
            node.call_srv(
                node.cli_authorize,
                AuthorizeAction.Request(
                    requester='e2e_demo',
                    action_type='release_lock',
                    target_zone=auth_restored.token_id or 'poste_a',
                    part_id='E2E_RECOVER_TEST',
                    payload_json='{}',
                ),
            )

        conveyor_ab_veto = node.call_srv(
            node.cli_authorize,
            AuthorizeAction.Request(
                requester='e2e_demo',
                action_type='montrac_a_to_b',
                target_zone='montrac_a_to_b',
                part_id='E2E_NO_AB_CONVEYOR',
                payload_json='{}',
            ),
        )

        estop_ok = (
            estop_latched
            and (not bool(auth_blocked.authorized))
            and (not bool(order_blocked.accepted))
            and estop_cleared
            and bool(auth_restored.authorized)
            and (not bool(conveyor_ab_veto.authorized))
        )
        results.append(
            CheckResult(
                'ESTOP',
                'Arrêt d’urgence global Fail-Closed, Réarmement & Veto Convoyeur A-B',
                estop_ok,
                f'latched={estop_latched} auth_veto={not auth_blocked.authorized} '
                f'order_veto={not order_blocked.accepted} cleared={estop_cleared} '
                f'restored={auth_restored.authorized} ab_conveyor_veto={not conveyor_ab_veto.authorized}',
            )
        )

        if node.count_publishers('/mfja/supervisor/cell_state') > 0:
            t_mfja = time.monotonic() + 3.0
            mfja_snap = None
            while time.monotonic() < t_mfja:
                with node._lock:
                    mfja_snap = node.latest_mfja_cell_state
                if mfja_snap is not None:
                    break
                time.sleep(0.1)
            ihm_ok = mfja_snap is not None and 'orchestratorState' in mfja_snap
            results.append(
                CheckResult(
                    'IHM_SYNC',
                    'Synchronisation temps réel Simulation <-> Orchestrateur IHM (/mfja/supervisor/cell_state)',
                    ihm_ok,
                    f'received={mfja_snap is not None} '
                    f'state={mfja_snap.get("orchestratorState") if mfja_snap else "-"}',
                )
            )

    finally:
        # ------------------------------------------------------------------
        # (e) Bilingual KPI & Verification Summary
        # ------------------------------------------------------------------
        print('\n========================================================================')
        print('  RÉSUMÉ DE VÉRIFICATION / E2E VERIFICATION SUMMARY (USINE 4.0 MFJA)    ')
        print('========================================================================')
        all_passed = True
        for chk in results:
            badge = 'PASS' if chk.passed else 'FAIL'
            if not chk.passed:
                all_passed = False
            print(f'  [{badge}] {chk.code:<8s} | {chk.title}')
            print(f'             -> {chk.detail}')

        if final_kpi is not None:
            oee_pct = final_kpi.oee_trs * 100.0 if final_kpi.oee_trs <= 1.01 else final_kpi.oee_trs
            avail_pct = (
                final_kpi.availability_ratio * 100.0
                if final_kpi.availability_ratio <= 1.01
                else final_kpi.availability_ratio
            )
            perf_pct = (
                final_kpi.performance_ratio * 100.0
                if final_kpi.performance_ratio <= 1.01
                else final_kpi.performance_ratio
            )
            qual_pct = (
                final_kpi.quality_ratio * 100.0
                if final_kpi.quality_ratio <= 1.01
                else final_kpi.quality_ratio
            )
            print('\n  --- Indicateurs Industrie 4.0 / Industry 4.0 KPIs ---')
            print(f'  Lot / Batch              : {final_kpi.active_batch_id}')
            print(
                f'  Production               : {final_kpi.parts_completed}/{final_kpi.target_quantity} '
                f'(1er passage OK: {final_kpi.parts_conforming_first_pass}, '
                f'Reprises TX2: {final_kpi.parts_reworked}, Rebuts: {final_kpi.parts_scrapped})'
            )
            print(
                f'  OEE / TRS                : {oee_pct:.1f}% '
                f'(Disp: {avail_pct:.1f}% · Perf: {perf_pct:.1f}% · Qual: {qual_pct:.1f}%)'
            )
            conf_pct = (
                final_kpi.conformity_rate * 100.0
                if final_kpi.conformity_rate <= 1.01
                else final_kpi.conformity_rate
            )
            print(f'  Conformité / Conformity  : {conf_pct:.1f}%')
            print(f'  Cadence / Throughput     : {final_kpi.cadence_parts_per_hour:.1f} pcs/h')
            print(
                f'  Temps cycle moy. / Cycle : {final_kpi.avg_cycle_time_sec:.1f} s '
                f'(Total: {final_kpi.elapsed_sec:.1f} s)'
            )

        print('========================================================================')
        print(f'  VERDICT GLOBAL : {"SUCCÈS / ALL CHECKS PASSED" if all_passed else "ÉCHEC / SOME CHECKS FAILED"}')
        print('========================================================================')

        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    return 0 if all(r.passed for r in results) else 1


if __name__ == '__main__':
    sys.exit(main())
