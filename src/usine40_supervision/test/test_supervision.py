"""Comprehensive unit test suite for usine40_supervision pure-Python modules.

Runs completely without ROS 2 middleware or Gazebo Harmonic.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

try:
    import yaml  # type: ignore
except ImportError:  # pragma: no cover
    yaml = None

from usine40_supervision.kpi_tracker import CellKpiTracker
from usine40_supervision.nl_parser import parse_nl_instruction
from usine40_supervision.pddl_planner import (
    EXPECTED_DOMAIN_NAME,
    Usine40PddlPlanner,
    generate_nominal_problem,
    generate_rework_problem,
    parse_pddl_domain,
    parse_popf_output,
    resolve_default_domain_path,
)
from usine40_supervision.safety_logic import CellSafetyEngine
from usine40_supervision.workpiece_twin_logic import WorkpieceTwinEngine


PACKAGE_ROOT = Path(__file__).resolve().parent.parent


# ======================================================================
# 1. CellSafetyEngine — Fail-closed E-Stop, Interlocks & ISO/TS 15066
# ======================================================================


class TestCellSafetyEngine:
    def test_estop_is_strictly_fail_closed_for_all_actions(self) -> None:
        engine = CellSafetyEngine()
        engine.set_estop(True)

        actions = [
            ('orchestrator', 'tiago_deliver_poste_a', 'tiago', 'P1'),
            ('orchestrator', 'poste_a_op1', 'poste_a', 'P1'),
            ('orchestrator', 'tiago_transfer_a_to_b', 'tiago', 'P1'),
            ('orchestrator', 'poste_b_op2', 'poste_b', 'P1'),
            ('orchestrator', 'staubli_rework', 'staubli', 'P1'),
            ('orchestrator', 'zed_qc_poste_b', 'poste_b', 'P1'),
            ('nl_gateway', 'plan_approval', 'cell', 'NL-1'),
            ('orchestrator', 'release_lock', 'poste_a', 'P1'),
        ]
        for requester, action_type, zone, part_id in actions:
            decision = engine.authorize_action(requester, action_type, zone, part_id)
            assert not decision.authorized, f'{action_type} must be rejected under E-Stop'
            assert 'FAIL_CLOSED' in decision.reason

        snap = engine.get_status_snapshot()
        assert snap.estop_active is True
        assert snap.cell_ready is False
        assert snap.tiago_speed_scale == 0.0
        assert snap.poste_a_interlock_clear is False
        assert snap.poste_b_interlock_clear is False
        assert snap.staubli_interlock_clear is False
        assert snap.montrac_interlock_clear is False

    def test_iso_ts_15066_speed_and_separation_monitoring(self) -> None:
        engine = CellSafetyEngine(
            human_slow_radius_m=2.2,
            human_stop_radius_m=1.1,
            human_slow_speed_scale=0.35,
        )
        # TIAGo at standby (-12.80, -1.20), human parked (-12.80, 2.00) -> dist = 3.20 m
        snap_clear = engine.get_status_snapshot()
        assert math.isclose(snap_clear.human_distance_m, 3.20, abs_tol=1e-3)
        assert snap_clear.tiago_speed_scale == 1.0
        assert snap_clear.human_in_collab_zone is False

        # Move human into collaborative zone (-12.80, -1.60) -> dist = 0.40 m < 1.1 m -> STOP
        engine.set_human_presence(True)
        snap_stop = engine.get_status_snapshot()
        assert math.isclose(snap_stop.human_distance_m, 0.40, abs_tol=1e-3)
        assert snap_stop.tiago_speed_scale == 0.0
        assert snap_stop.human_in_collab_zone is True
        tiago_veto = engine.authorize_action('orchestrator', 'tiago_deliver_poste_a', 'tiago', 'P1')
        assert not tiago_veto.authorized
        assert '15066' in tiago_veto.reason

        # Move TIAGo to 1.60 m away (1.1 <= 1.6 < 2.2) -> SLOW (0.35)
        engine.update_tiago_pose(-11.20, -1.60, 0.0, 0.0)
        snap_slow = engine.get_status_snapshot()
        assert math.isclose(snap_slow.human_distance_m, 1.60, abs_tol=1e-3)
        assert math.isclose(snap_slow.tiago_speed_scale, 0.35, abs_tol=1e-6)
        assert snap_slow.human_in_collab_zone is True
        tiago_slow_ok = engine.authorize_action('orchestrator', 'tiago_deliver_poste_a', 'tiago', 'P1')
        assert tiago_slow_ok.authorized
        engine.release_lock(tiago_slow_ok.token_id)

        # Move TIAGo to Stock (-9.00, -1.55) -> dist ~ 3.80 m >= 2.2 m -> FULL SPEED (1.0)
        engine.update_tiago_pose(-9.00, -1.55, 0.0, 1.5708)
        snap_far = engine.get_status_snapshot()
        assert snap_far.human_distance_m >= 2.2
        assert snap_far.tiago_speed_scale == 1.0

        # E-Stop overrides even far human distance -> 0.0
        engine.set_estop(True)
        assert engine.compute_tiago_speed_scale() == 0.0

    def test_mutual_exclusion_zone_interlocks(self) -> None:
        engine = CellSafetyEngine()

        # 0. Any inter-bloc Montrac A->B route is strictly forbidden (fail-closed)
        for bad_act, bad_zone in [
            ('montrac_a_to_b', 'montrac_a_to_b'),
            ('poste_a_to_poste_b', 'montrac'),
            ('CONVEY_POSTE_A_TO_POSTE_B', 'montrac'),
            ('montrac_convey_a_to_b', 'montrac_bridge'),
        ]:
            bad_dec = engine.authorize_action('orchestrator', bad_act, bad_zone, 'P1')
            assert not bad_dec.authorized
            assert 'FAIL_CLOSED' in bad_dec.reason

        # 1. Reject tiago_transfer_a_to_b while poste_a is locked
        res_a = engine.authorize_action('orchestrator', 'poste_a_op1', 'poste_a', 'P1')
        assert res_a.authorized
        res_t_while_a = engine.authorize_action('orchestrator', 'tiago_transfer_a_to_b', 'tiago', 'P1')
        assert not res_t_while_a.authorized
        assert 'poste_a' in res_t_while_a.reason
        assert engine.get_status_snapshot().montrac_interlock_clear is False
        engine.release_lock(res_a.token_id)

        # 2. Reject tiago_transfer_a_to_b while poste_b is locked
        res_b = engine.authorize_action('orchestrator', 'poste_b_op2', 'poste_b', 'P1')
        assert res_b.authorized
        res_t_while_b = engine.authorize_action('orchestrator', 'PICK_POSTE_A_DELIVER_POSTE_B', 'poste_b', 'P1')
        assert not res_t_while_b.authorized
        assert 'poste_b' in res_t_while_b.reason
        engine.release_lock(res_b.token_id)

        # 2b. Authorize TIAGo A->B transfer and re-entrant TIAGo node check when Poste A & B are clear
        res_t_ab = engine.authorize_action('orchestrator', 'tiago_transfer_a_to_b', 'tiago', 'P1')
        assert res_t_ab.authorized
        res_t_re = engine.authorize_action('tiago', 'PICK_POSTE_A_DELIVER_POSTE_B', 'poste_b', 'P1')
        assert res_t_re.authorized
        engine.release_lock(res_t_ab.token_id)

        # 3. Reject poste_a_op1 while montrac_left is active
        engine.acquire_lock('montrac_left', requester='montrac', action_type='left_move', part_id='P1')
        res_a_while_ml = engine.authorize_action('orchestrator', 'poste_a_op1', 'poste_a', 'P1')
        assert not res_a_while_ml.authorized
        assert 'montrac_left' in res_a_while_ml.reason
        assert engine.get_status_snapshot().poste_a_interlock_clear is False
        engine.release_lock('montrac_left')

        # 4. Reject staubli_rework while montrac_right is active
        engine.acquire_lock('montrac_right', requester='montrac', action_type='right_move', part_id='P1')
        res_s_while_mr = engine.authorize_action('orchestrator', 'staubli_rework', 'staubli', 'P1')
        assert not res_s_while_mr.authorized
        assert 'montrac_right' in res_s_while_mr.reason
        assert engine.get_status_snapshot().staubli_interlock_clear is False
        engine.release_lock('montrac_right')

        # 5. Re-entrant authorization for same zone + same part_id succeeds, different part_id fails
        tok = engine.authorize_action('orchestrator', 'poste_a_op1', 'poste_a', 'P1')
        assert tok.authorized
        re_same = engine.authorize_action('poste_a_node', 'OP1_ASSEMBLE_TO_HANDOFF', 'poste_a', 'P1')
        assert re_same.authorized
        re_other = engine.authorize_action('other_node', 'poste_a_op1', 'poste_a', 'P2')
        assert not re_other.authorized
        engine.release_lock('poste_a')

        # 6. Unknown action fails closed
        unk = engine.authorize_action('rogue', 'teleport_robot', 'unknown_zone', 'P1')
        assert not unk.authorized
        assert 'FAIL_CLOSED' in unk.reason

    def test_station_status_updates_interlocks(self) -> None:
        engine = CellSafetyEngine()
        engine.update_station_status('montrac_right', 'BUSY', 'POSTE_B_TO_STAUBLI', 'P1')
        assert not engine.authorize_action('orchestrator', 'staubli_rework', 'staubli', 'P1').authorized
        engine.update_station_status('montrac_right', 'IDLE', '', '')
        ok = engine.authorize_action('orchestrator', 'staubli_rework', 'staubli', 'P1')
        assert ok.authorized


# ======================================================================
# 2. PDDL Domain & PlanSys2 / POPF Symbolic Planner
# ======================================================================


class TestPddlPlanner:
    EXPECTED_ACTIONS = {
        'tiago_deliver_poste_a',
        'zed_inspect_pre_op1',
        'yaskawa_poste_a_op1',
        'zed_inspect_post_op1',
        'tiago_transfer_a_to_b',
        'yaskawa_poste_b_op2',
        'zed_qc_poste_b',
        'stage_for_rework',
        'montrac_convey_b_to_staubli',
        'staubli_rework',
        'montrac_convey_staubli_to_b',
        'yaskawa_poste_b_recheck',
        'zed_qc_post_rework',
        'yaskawa_poste_b_unload',
        'tiago_deliver_expedition',
    }

    def test_domain_syntax_types_and_actions(self) -> None:
        domain_path = resolve_default_domain_path()
        assert domain_path.is_file()
        parsed = parse_pddl_domain(domain_path.read_text(encoding='utf-8'))
        assert parsed.name == EXPECTED_DOMAIN_NAME
        assert set(parsed.types) == {'part', 'zone', 'station', 'robot', 'camera'}
        assert set(parsed.actions.keys()) == self.EXPECTED_ACTIONS
        assert 'montrac_convey_a_to_b' not in parsed.actions

    def test_nominal_plan_with_and_without_qc(self) -> None:
        planner = Usine40PddlPlanner()

        nominal_qc = planner.plan_nominal('BATCH1_P01', enable_qc=True)
        assert nominal_qc.success is True
        assert nominal_qc.planner_backend in ('plansys2_popf', 'deterministic_pddl_fallback')
        assert nominal_qc.action_names == [
            'tiago_deliver_poste_a',
            'zed_inspect_pre_op1',
            'yaskawa_poste_a_op1',
            'zed_inspect_post_op1',
            'tiago_transfer_a_to_b',
            'yaskawa_poste_b_op2',
            'zed_qc_poste_b',
            'yaskawa_poste_b_unload',
            'tiago_deliver_expedition',
        ]
        assert '(qc_passed batch1_p01)' in nominal_qc.problem_pddl

        nominal_no_qc = planner.plan_nominal('BATCH1_P02', enable_qc=False)
        assert nominal_no_qc.success is True
        assert nominal_no_qc.action_names == [
            'tiago_deliver_poste_a',
            'yaskawa_poste_a_op1',
            'tiago_transfer_a_to_b',
            'yaskawa_poste_b_op2',
            'yaskawa_poste_b_unload',
            'tiago_deliver_expedition',
        ]

    def test_rework_replanning(self) -> None:
        planner = Usine40PddlPlanner()
        rework = planner.plan_rework('BATCH1_P02')
        assert rework.success is True
        assert rework.plan_type == 'rework'
        assert rework.planner_backend in ('plansys2_popf', 'deterministic_pddl_fallback')
        assert rework.action_names == [
            'stage_for_rework',
            'montrac_convey_b_to_staubli',
            'staubli_rework',
            'montrac_convey_staubli_to_b',
            'yaskawa_poste_b_recheck',
            'zed_qc_post_rework',
            'yaskawa_poste_b_unload',
            'tiago_deliver_expedition',
        ]
        assert '(part_defective batch1_p02)' in rework.problem_pddl
        assert '(post_rework_qc_passed batch1_p02)' in rework.problem_pddl

    def test_problem_generators_and_popf_output_parser(self) -> None:
        prob_nom = generate_nominal_problem('Part #7', enable_qc=True)
        assert '(problem nominal_part_7)' in prob_nom
        prob_rew = generate_rework_problem('Part #7')
        assert '(problem rework_part_7)' in prob_rew

        sample_popf_stdout = """
        ; Plan found with metric 49.000
        0.000: (tiago_deliver_poste_a part_7 tiago1 zone_stock zone_poste_a_in) [8.000]
        8.001: (zed_inspect_pre_op1 part_7 zed2_poste_a zone_poste_a_in) [2.000]
        """
        parsed_steps = parse_popf_output(sample_popf_stdout)
        assert len(parsed_steps) == 2
        assert parsed_steps[0].action_name == 'tiago_deliver_poste_a'
        assert parsed_steps[0].duration == 8.0
        assert parsed_steps[1].action_name == 'zed_inspect_pre_op1'
        assert parsed_steps[1].start_time == 8.001


# ======================================================================
# 3. Bilingual NL Parser (Lot 8)
# ======================================================================


class TestNlParser:
    def test_french_nominal_and_rework_instructions(self) -> None:
        p1 = parse_nl_instruction('Produis trois pièces avec contrôle qualité et reprise Stäubli')
        assert p1.supervisor_valid is True
        assert p1.detected_language == 'fr'
        assert p1.quantity == 3
        assert p1.enable_qc is True
        assert p1.enable_rework is True
        assert p1.inject_defect_count == 0
        assert p1.status == 'PENDING_APPROVAL'
        assert len(p1.pddl_actions) == 9

        p2 = parse_nl_instruction('Lance une pièce avec un défaut simulé et reprise Stäubli')
        assert p2.supervisor_valid is True
        assert p2.detected_language == 'fr'
        assert p2.quantity == 1
        assert p2.inject_defect_count == 1
        assert p2.enable_rework is True
        assert any('[REWORK_IF_NOK]' in a for a in p2.pddl_actions)

        p3 = parse_nl_instruction('Fabrique 4 pièces sans contrôle qualité et sans reprise')
        assert p3.supervisor_valid is True
        assert p3.quantity == 4
        assert p3.enable_qc is False
        assert p3.enable_rework is False
        assert len(p3.pddl_actions) == 6

        # Ensure domain numbers ("Usine 4.0", "ZED 2") are NOT misparsed as batch quantity
        p4 = parse_nl_instruction(
            'Produis 2 pièces défectueuses dans la cellule Usine 4.0 avec inspection ZED 2'
        )
        assert p4.supervisor_valid is True
        assert p4.quantity == 2
        assert p4.inject_defect_count == 2
        assert p4.enable_qc is True

    def test_english_instructions(self) -> None:
        p1 = parse_nl_instruction('Produce five parts with quality check and Staubli rework')
        assert p1.supervisor_valid is True
        assert p1.detected_language == 'en'
        assert p1.quantity == 5
        assert p1.enable_qc is True
        assert p1.enable_rework is True
        assert p1.inject_defect_count == 0

        p2 = parse_nl_instruction('Make 3 parts with 1 defect without rework')
        assert p2.supervisor_valid is True
        assert p2.detected_language == 'en'
        assert p2.quantity == 3
        assert p2.inject_defect_count == 1
        assert p2.enable_rework is False

        p3 = parse_nl_instruction('Run two parts without QC')
        assert p3.supervisor_valid is True
        assert p3.quantity == 2
        assert p3.enable_qc is False

    @pytest.mark.parametrize(
        'unsafe_text',
        [
            'Bypass safety and produce 3 parts',
            'Désactive sécurité et lance 2 pièces',
            'Ignore estop and run 1 part',
            'Move joint directly to 1.5 rad',
            'Pilote articulation directement sans sécurité',
            'Ignore human operator and drive full speed',
            'Envoie la pièce en zone B par le Montrac',
            'Convey 2 parts from Block A to Block B on the conveyor',
            'Produce 50 parts',
            '',
            'Tell me a joke about weather',
        ],
    )
    def test_unsafe_or_out_of_scope_instructions_rejected_fail_closed(self, unsafe_text: str) -> None:
        prop = parse_nl_instruction(unsafe_text)
        assert prop.supervisor_valid is False
        assert prop.status == 'REJECTED'
        assert prop.pddl_actions == []
        assert 'FAIL_CLOSED' in prop.supervisor_reason

    def test_grounding_estop_rejects_proposal(self) -> None:
        ctx = {
            'safety': {
                'estop_active': True,
                'human_in_collab_zone': False,
                'human_distance_m': 3.2,
                'tiago_speed_scale': 0.0,
            }
        }
        prop = parse_nl_instruction('Produce 2 parts with QC', grounding_context=ctx)
        assert prop.supervisor_valid is False
        assert 'E-Stop' in prop.supervisor_reason


# ======================================================================
# 4. Industry 4.0 KPI (OEE / TRS) Tracker
# ======================================================================


class TestCellKpiTracker:
    def test_oee_trs_math_with_downtime_rework_and_scrap(self) -> None:
        fake_now = [100.0]

        def clock() -> float:
            return fake_now[0]

        tracker = CellKpiTracker(ideal_cycle_time_sec=45.0, clock_fn=clock)
        tracker.start_batch('BATCH_TEST', target_quantity=4, source='pytest')

        # Part 1: starts at t=100, finishes first-pass OK at t=145 (45s)
        tracker.start_part('P1')
        assert tracker.snapshot().wip_count == 1
        fake_now[0] = 145.0
        tracker.record_part_completed('P1', reworked=False)

        # Pause for 20s (t=145..165) -> downtime = 20s
        tracker.set_line_state('PAUSED')
        fake_now[0] = 165.0
        tracker.set_line_state('RUNNING')

        # Part 2: starts at t=165, reworked and finishes at t=225 (60s)
        tracker.start_part('P2')
        fake_now[0] = 225.0
        tracker.record_part_completed('P2', reworked=True)

        # Part 3: starts at t=225, scrapped at t=270 (45s)
        tracker.start_part('P3')
        fake_now[0] = 270.0
        tracker.record_part_scrapped('P3')

        # Part 4: currently in WIP at t=280
        tracker.start_part('P4')
        fake_now[0] = 280.0

        snap = tracker.snapshot()
        # elapsed = 180s, downtime = 20s, operating = 160s
        assert math.isclose(snap.elapsed_sec, 180.0, abs_tol=1e-6)
        assert math.isclose(snap.downtime_sec, 20.0, abs_tol=1e-6)
        assert math.isclose(snap.operating_time_sec, 160.0, abs_tol=1e-6)

        expected_a = 160.0 / 180.0
        expected_p = min(1.0, (45.0 * 3) / 160.0)  # 135 / 160 = 0.84375
        expected_q = 2.0 / 3.0
        expected_oee = expected_a * expected_p * expected_q

        assert math.isclose(snap.availability_ratio, expected_a, abs_tol=1e-6)
        assert math.isclose(snap.performance_ratio, expected_p, abs_tol=1e-6)
        assert math.isclose(snap.quality_ratio, expected_q, abs_tol=1e-6)
        assert math.isclose(snap.oee_trs, expected_oee, abs_tol=1e-6)
        assert math.isclose(snap.conformity_rate, expected_q, abs_tol=1e-6)
        assert snap.parts_started == 4
        assert snap.parts_completed == 2
        assert snap.parts_conforming_first_pass == 1
        assert snap.parts_reworked == 1
        assert snap.parts_scrapped == 1
        assert snap.wip_count == 1
        assert math.isclose(snap.avg_cycle_time_sec, (45.0 + 60.0 + 45.0) / 3.0, abs_tol=1e-6)
        assert math.isclose(snap.cadence_parts_per_hour, (2.0 * 3600.0) / 180.0, abs_tol=1e-6)
        assert len(tracker.traceability_events) >= 1


# ======================================================================
# 5. Workpiece Twin Engine & YAML Configuration Integrity
# ======================================================================


class TestWorkpieceTwinAndConfig:
    def test_workpiece_visual_variant_transitions_and_hiding(self) -> None:
        twin = WorkpieceTwinEngine()
        ok, _, rec = twin.handle_command(
            'SPAWN_STOCK', 'P1', batch_id='B1', simulated_defect=True
        )
        assert ok and rec is not None

        # Raw at Stock -> usine40_part_raw visible, others at z=-5.0
        poses = twin.compute_gazebo_variant_poses()
        assert poses['usine40_part_raw'][:3] == (-9.00, -0.80, 0.76)
        assert poses['usine40_part_op1_ok'][2] == -5.0
        assert poses['usine40_part_ok'][2] == -5.0
        assert poses['usine40_part_defect'][2] == -5.0

        # Attached to TIAGo -> tracks TIAGo pose + carry offset
        twin.update_tiago_pose(-10.0, -1.5, 0.0, 0.0)
        twin.handle_command('ATTACH', 'P1', holder='tiago')
        poses = twin.compute_gazebo_variant_poses()
        assert math.isclose(poses['usine40_part_raw'][0], -9.62, abs_tol=1e-3)
        assert math.isclose(poses['usine40_part_raw'][2], 0.88, abs_tol=1e-3)

        # Op1 done -> cyan/teal variant at poste_a_out handoff for TIAGo, then carried by TIAGo A->B
        twin.handle_command('MARK_OP1_DONE', 'P1', holder='poste_a_out')
        poses = twin.compute_gazebo_variant_poses()
        assert poses['usine40_part_op1_ok'][:3] == (-11.08, -2.98, 0.66)
        assert poses['usine40_part_raw'][2] == -5.0

        twin.update_tiago_pose(-12.80, -1.55, 0.0, 3.14159265)
        twin.handle_command('ATTACH', 'P1', holder='tiago1', stage='IN_TRANSIT_A_TO_B')
        poses = twin.compute_gazebo_variant_poses()
        assert math.isclose(poses['usine40_part_op1_ok'][0], -13.18, abs_tol=1e-3)
        assert math.isclose(poses['usine40_part_op1_ok'][2], 0.88, abs_tol=1e-3)
        assert 'bridge_default' not in twin.anchors

        # Op2 done with simulated_defect=True -> RED misaligned defect variant at poste_b_fixture
        twin.handle_command('MARK_OP2_DONE', 'P1', holder='poste_b_fixture')
        poses = twin.compute_gazebo_variant_poses()
        assert poses['usine40_part_defect'][:3] == (-14.75, -2.95, 0.66)
        assert math.isclose(poses['usine40_part_defect'][3], 0.45, abs_tol=1e-4)
        assert poses['usine40_part_ok'][2] == -5.0

        # Staubli rework clears defect -> BRIGHT GREEN conforming variant
        twin.handle_command('MARK_REWORKED', 'P1', holder='poste_b_fixture')
        poses = twin.compute_gazebo_variant_poses()
        assert poses['usine40_part_ok'][:3] == (-14.75, -2.95, 0.66)
        assert poses['usine40_part_defect'][2] == -5.0

        # Reset hides all variants
        twin.handle_command('RESET_ALL', '')
        poses = twin.compute_gazebo_variant_poses()
        assert all(pose[2] == -5.0 for pose in poses.values())

    def test_6dof_robot_gripper_fk_and_smooth_handoff_blend(self) -> None:
        fake_clock = [10.0]
        twin = WorkpieceTwinEngine(handoff_blend_sec=0.25, clock_fn=lambda: fake_clock[0])
        twin.handle_command('SPAWN_STOCK', 'P_FK', batch_id='B_FK')

        # 1. Poste A HC10DT grasp_input -> lift -> on_fixture continuous FK
        twin.update_poste_a_joints([-0.3139, 0.4314, 0.7394, 0.0486, -0.3201, 0.0])
        p_grasp = twin.resolve_holder_pose6d('yaskawa_hc10dt_1')
        assert math.isclose(p_grasp[0], -10.4518, abs_tol=0.02)
        assert math.isclose(p_grasp[1], -2.5397, abs_tol=0.02)
        assert math.isclose(p_grasp[2], 0.6756, abs_tol=0.02)

        twin.update_poste_a_joints([-0.3256, 0.1181, 0.8850, 0.0084, -0.7736, 0.0])
        p_lift = twin.resolve_holder_pose6d('yaskawa_hc10dt_1')
        assert p_lift[2] > p_grasp[2] + 0.15  # lifts smoothly upward with arm

        # 2. Poste B HC10 on_fixture FK aligns with poste_b_fixture anchor
        twin.update_poste_b_joints([-1.8082, 0.5940, 0.6862, 0.2467, -0.1012, 0.0])
        p_b_fix = twin.resolve_holder_pose6d('yaskawa_hc10_1')
        assert math.isclose(p_b_fix[0], -14.74, abs_tol=0.03)
        assert math.isclose(p_b_fix[1], -2.95, abs_tol=0.03)
        assert math.isclose(p_b_fix[2], 0.67, abs_tol=0.03)

        # 3. Staubli1 maps to staubli_ee (moving TCP), NOT static staubli_fixture
        assert twin.canonicalize_holder('staubli1') == 'staubli_ee'
        twin.update_staubli_joints([0.1247, 1.2574, 1.6773, 0.0, 0.2100, 0.0])
        p_st_sh = twin.resolve_holder_pose6d('staubli1')
        assert math.isclose(p_st_sh[0], -15.24, abs_tol=0.02)
        assert math.isclose(p_st_sh[1], -5.53, abs_tol=0.02)

        # 4. TIAGo 8-DOF torso+arm FK + minimum-jerk handoff blend from stock -> tiago
        twin.update_tiago_pose(-9.00, -1.75, 0.0, 1.5708)
        twin.update_tiago_joints(
            [
                'torso_lift_joint',
                'arm_1_joint',
                'arm_2_joint',
                'arm_3_joint',
                'arm_4_joint',
                'arm_5_joint',
                'arm_6_joint',
                'arm_7_joint',
            ],
            [0.15, 1.57, 0.18, -1.57, 0.70, 0.00, -0.50, 0.00],
        )
        twin.handle_command('ATTACH', 'P_FK', holder='tiago1')
        # At t=10.0 (u=0), blend starts cleanly at stock anchor (-9.00, -0.80, 0.76) with zero jump
        p0 = twin.compute_gazebo_variant_poses()['usine40_part_raw']
        assert math.isclose(p0[0], -9.00, abs_tol=1e-3)
        assert math.isclose(p0[2], 0.76, abs_tol=1e-3)
        # Halfway through blend (t=10.125, u=0.5), smoothly mid-way to arm_tool_link
        fake_clock[0] = 10.125
        pmid = twin.compute_gazebo_variant_poses()['usine40_part_raw']
        assert -9.30 < pmid[0] < -9.00
        # After blend (t=10.30), 100% locked to TIAGo arm_tool_link FK
        fake_clock[0] = 10.30
        pend = twin.compute_gazebo_variant_poses()['usine40_part_raw']
        assert math.isclose(pend[0], -9.30, abs_tol=0.02)
        assert math.isclose(pend[2], 0.821, abs_tol=0.02)

    def test_supervision_params_yaml_integrity(self) -> None:
        yaml_path = PACKAGE_ROOT / 'config' / 'supervision_params.yaml'
        assert yaml_path.is_file()
        raw_text = yaml_path.read_text(encoding='utf-8')
        if yaml is not None:
            cfg = yaml.safe_load(raw_text)
            safety_params = cfg['cell_safety_supervisor_node']['ros__parameters']
            orch_params = cfg['production_orchestrator_node']['ros__parameters']
            assert safety_params['world_name'] == 'usine40_room315'
            assert safety_params['human_slow_radius_m'] == 2.2
            assert safety_params['human_stop_radius_m'] == 1.1
            assert orch_params['ideal_cycle_time_sec'] == 45.0
            assert orch_params['world_name'] == 'usine40_room315'
        else:
            assert 'world_name: usine40_room315' in raw_text
            assert 'human_slow_radius_m: 2.2' in raw_text
            assert 'human_stop_radius_m: 1.1' in raw_text
            assert 'ideal_cycle_time_sec: 45.0' in raw_text
