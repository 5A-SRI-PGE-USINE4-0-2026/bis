"""Unit tests for usine40_montrac intra-bloc route planning, inter-bloc rejection, and safety veto."""

import ast
from pathlib import Path
import math
import re

import pytest

try:
    import yaml
except ImportError:  # pragma: no cover - fallback for isolated pytest venvs
    yaml = None

from usine40_montrac.bridge_kinematics import (
    DEFAULT_SLOTS,
    VALID_ROUTES,
    clamp_speed,
    detect_nearest_slot,
    evaluate_safety_gate,
    format_slot_name,
    is_interbloc_route,
    is_shuttle_at_slot,
    normalize_slot_id,
    plan_montrac_route,
    trapezoidal_profile,
    validate_route,
    yaw_to_quaternion,
)


class TestShuttleProfileHelpers:
    def test_trapezoidal_profile_full_cruise(self) -> None:
        dist = 1.60
        s0, v0, dur = trapezoidal_profile(dist, max_vel=0.45, accel=0.80, t=0.0)
        assert s0 == pytest.approx(0.0)
        assert v0 == pytest.approx(0.0)
        assert dur > dist / 0.45

        s_mid, v_mid, _ = trapezoidal_profile(dist, max_vel=0.45, accel=0.80, t=dur / 2.0)
        assert s_mid == pytest.approx(dist / 2.0, abs=1e-6)
        assert v_mid == pytest.approx(0.45, abs=1e-6)

        s_end, v_end, _ = trapezoidal_profile(dist, max_vel=0.45, accel=0.80, t=dur)
        assert s_end == pytest.approx(dist, abs=1e-9)
        assert v_end == pytest.approx(0.0, abs=1e-9)

    def test_trapezoidal_profile_triangular_short_move(self) -> None:
        dist = 0.20
        _, _, dur = trapezoidal_profile(dist, max_vel=0.60, accel=0.80, t=0.0)
        s_mid, v_mid, _ = trapezoidal_profile(dist, max_vel=0.60, accel=0.80, t=dur / 2.0)
        assert s_mid == pytest.approx(dist / 2.0, abs=1e-6)
        assert v_mid < 0.60
        assert v_mid == pytest.approx(math.sqrt(dist * 0.80), abs=1e-6)

    def test_yaw_to_quaternion_unit_norm(self) -> None:
        for yaw in (-math.pi, -math.pi / 2.0, 0.0, math.pi / 2.0, math.pi):
            qx, qy, qz, qw = yaw_to_quaternion(yaw)
            assert math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) == pytest.approx(1.0)


class TestIntraBlocRoutingAndInterBlocRejection:
    def test_validate_route_accepts_all_intrabloc_routes(self) -> None:
        for route in VALID_ROUTES:
            assert validate_route(route.lower()) == route
            assert validate_route(f'  {route}  ') == route

    @pytest.mark.parametrize(
        'forbidden_route',
        [
            'POSTE_A_TO_POSTE_B',
            'poste_a_to_poste_b',
            'POSTE_B_TO_POSTE_A',
            'BLOC_A_TO_BLOC_B',
            'BLOC_B_TO_BLOC_A',
            'ZONE_A_TO_ZONE_B',
            'ZONE_B_TO_ZONE_A',
            'LEFT_TO_RIGHT',
            'INTER_CELL_BRIDGE',
        ],
    )
    def test_interbloc_a_b_routes_strictly_rejected(self, forbidden_route: str) -> None:
        assert is_interbloc_route(forbidden_route)
        with pytest.raises(ValueError, match='physically separated|TIAGo'):
            validate_route(forbidden_route)
        with pytest.raises(ValueError, match='physically separated|TIAGo'):
            plan_montrac_route(forbidden_route, part_id='PART-001')

    def test_validate_route_rejects_unknown(self) -> None:
        with pytest.raises(ValueError, match='Unsupported Montrac route'):
            validate_route('INVALID_ROUTE')

    def test_no_valid_route_uses_bridge_or_crosses_blocs_with_part(self) -> None:
        assert 'POSTE_A_TO_POSTE_B' not in VALID_ROUTES
        for route in VALID_ROUTES:
            if route.startswith('RETURN_HOME'):
                with pytest.raises(ValueError, match='cannot carry workpiece'):
                    plan_montrac_route(route, part_id='PART-001')
                plan = plan_montrac_route(route, left_current_slot='slot_2', right_current_slot='slot_3')
            else:
                plan = plan_montrac_route(route, part_id='PART-001')
                assert len(plan.required_rails) == 1
                assert plan.required_rails[0] in ('left', 'right')

            for step in plan.steps:
                assert step.step_type == 'shuttle_move'
                assert step.rail in ('left', 'right')
                assert 'bridge' not in step.segment_label.lower()
                assert 'transfer_carriage' not in step.attach_holder

    def test_intra_bloc_b_staubli_rework_and_local_routes(self) -> None:
        to_rework = plan_montrac_route('POSTE_B_TO_STAUBLI', part_id='PART-NOK')
        assert to_rework.required_rails == ('right',)
        assert len(to_rework.steps) == 1
        assert to_rework.steps[0].rail == 'right'
        assert to_rework.steps[0].target_slot == 'slot_3'
        assert to_rework.steps[0].attach_holder == 'right_shuttle_1'
        assert to_rework.steps[0].complete_stage == 'AT_STAUBLI_SLOT'

        from_rework = plan_montrac_route('STAUBLI_TO_POSTE_B', part_id='PART-NOK')
        assert from_rework.required_rails == ('right',)
        assert len(from_rework.steps) == 1
        assert from_rework.steps[0].rail == 'right'
        assert from_rework.steps[0].target_slot == 'slot_1'
        assert from_rework.steps[0].complete_stage == 'AT_POSTE_B_SLOT'

        b_local = plan_montrac_route('ZONE_B_BLUE_TO_GREEN', part_id='PART-B')
        assert b_local.required_rails == ('right',)
        assert b_local.steps[0].target_slot == 'slot_2'

    def test_intra_bloc_a_local_routes(self) -> None:
        to_kuka = plan_montrac_route('POSTE_A_TO_KUKA', part_id='PART-A')
        assert to_kuka.required_rails == ('left',)
        assert len(to_kuka.steps) == 1
        assert to_kuka.steps[0].rail == 'left'
        assert to_kuka.steps[0].target_slot == 'slot_3'
        assert to_kuka.steps[0].attach_holder == 'left_shuttle_1'

        a_j1 = plan_montrac_route('ZONE_A_BLUE_TO_GREEN', part_id='PART-J1')
        assert a_j1.required_rails == ('left',)
        assert a_j1.steps[0].target_slot == 'slot_2'

        a_j1_back = plan_montrac_route('ZONE_A_GREEN_TO_BLUE', part_id='PART-J1')
        assert a_j1_back.required_rails == ('left',)
        assert a_j1_back.steps[0].target_slot == 'slot_1'

    def test_return_home_moves_only_off_home_shuttles_without_bridge(self) -> None:
        plan_both = plan_montrac_route(
            'RETURN_HOME',
            left_current_slot='slot_2',
            right_current_slot='slot_3',
        )
        assert [(s.rail, s.target_slot) for s in plan_both.steps] == [
            ('left', 'slot_1'),
            ('right', 'slot_1'),
        ]

        plan_already_home = plan_montrac_route(
            'RETURN_HOME',
            left_current_slot='slot_1',
            right_current_slot='slot_1',
        )
        assert len(plan_already_home.steps) == 0
        assert plan_already_home.required_rails == ()


class TestSlotsAndSafety:
    def test_slot_normalization_and_arrival_predicate(self) -> None:
        assert normalize_slot_id('slot_1') == '1'
        assert normalize_slot_id('3') == '3'
        assert format_slot_name('2') == 'slot_2'

        assert is_shuttle_at_slot(
            state_x=-15.24,
            state_y=-5.54,
            reached_target_slot='3',
            mode='DISABLED',
            target_slot='slot_3',
            slot_xyz=DEFAULT_SLOTS['right']['slot_3'],
        )
        assert not is_shuttle_at_slot(
            state_x=-15.24,
            state_y=-5.54,
            reached_target_slot='',
            mode='MOVING',
            target_slot='slot_3',
            slot_xyz=DEFAULT_SLOTS['right']['slot_3'],
        )
        assert is_shuttle_at_slot(
            state_x=-14.95,
            state_y=-3.86,
            reached_target_slot='',
            mode='DISABLED',
            target_slot='slot_1',
            slot_xyz=DEFAULT_SLOTS['right']['slot_1'],
        )

    def test_detect_nearest_slot(self) -> None:
        assert detect_nearest_slot(-10.32, -3.86, DEFAULT_SLOTS['left']) == 'slot_1'
        assert detect_nearest_slot(-15.24, -5.54, DEFAULT_SLOTS['right']) == 'slot_3'
        assert detect_nearest_slot(0.0, 0.0, DEFAULT_SLOTS['right']) == ''

    def test_clamp_speed_defaults_and_bounds(self) -> None:
        assert clamp_speed(0.0) == pytest.approx(0.24)
        assert clamp_speed(-1.0) == pytest.approx(0.24)
        assert clamp_speed(0.02) == pytest.approx(0.10)
        assert clamp_speed(5.0) == pytest.approx(0.85)
        assert clamp_speed(0.35) == pytest.approx(0.35)

    def test_safety_veto_fail_closed(self) -> None:
        veto_estop = evaluate_safety_gate(
            estop_active=True,
            montrac_interlock_clear=True,
            authorize_granted=True,
        )
        assert not veto_estop.allowed
        assert 'E-Stop' in veto_estop.reason

        veto_interlock = evaluate_safety_gate(
            estop_active=False,
            montrac_interlock_clear=False,
            authorize_granted=True,
        )
        assert not veto_interlock.allowed
        assert 'interlock' in veto_interlock.reason.lower()

        veto_auth = evaluate_safety_gate(
            estop_active=False,
            montrac_interlock_clear=True,
            authorize_granted=False,
            authorize_reason='Poste A arm inside rail envelope',
        )
        assert not veto_auth.allowed
        assert 'Poste A arm' in veto_auth.reason

        ok = evaluate_safety_gate(
            estop_active=False,
            montrac_interlock_clear=True,
            authorize_granted=True,
        )
        assert ok.allowed

    def test_montrac_routes_yaml_has_no_interbloc_bridge(self) -> None:
        yaml_path = (
            Path(__file__).resolve().parents[1] / 'config' / 'montrac_routes.yaml'
        )
        raw_text = yaml_path.read_text(encoding='utf-8')
        if yaml is not None:
            data = yaml.safe_load(raw_text)
            params = data['montrac_sequencer_node']['ros__parameters']
        else:
            params = _parse_simple_yaml_scalars(raw_text)
        assert params['world_name'] == 'usine40_room315'
        assert params['left_shuttle_name'] == 'room315_left_shuttle_1'
        assert params['right_shuttle_name'] == 'room315_right_shuttle_1'
        assert params['default_shuttle_speed_mps'] == pytest.approx(0.24)

        forbidden_keys = {
            'transfer_carriage_entity',
            'transfer_carriage_holder',
            'bridge_start_xyz',
            'bridge_end_xyz',
            'bridge_yaw',
            'bridge_speed_mps',
            'bridge_accel_mps2',
            'bridge_rate_hz',
        }
        assert forbidden_keys.isdisjoint(params.keys())

    def test_zero_workpiece_set_entity_pose_calls_in_montrac(self) -> None:
        pkg_dir = Path(__file__).resolve().parents[1] / 'usine40_montrac'
        for py_file in pkg_dir.glob('*.py'):
            src = py_file.read_text(encoding='utf-8')
            assert 'SetEntityPose' not in src, f'Forbidden SetEntityPose in {py_file.name}'
            assert '/set_pose' not in src, f'Forbidden /set_pose in {py_file.name}'


def _parse_simple_yaml_scalars(text: str) -> dict[str, object]:
    """Minimal stdlib YAML key-value parser for ROS 2 parameter files."""
    parsed: dict[str, object] = {}
    for line in text.splitlines():
        clean = re.sub(r'#.*$', '', line).strip()
        if not clean or clean.endswith(':'):
            continue
        key, _, value = clean.partition(':')
        key = key.strip()
        val_str = value.strip()
        if not val_str:
            continue
        if val_str.lower() in ('true', 'false'):
            parsed[key] = val_str.lower() == 'true'
        else:
            try:
                parsed[key] = ast.literal_eval(val_str)
            except (ValueError, SyntaxError):
                parsed[key] = val_str.strip('"\'')
    return parsed
