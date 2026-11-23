"""Unit tests for usine40_montrac route planning, bridge kinematics, and safety veto."""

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
    DEFAULT_BRIDGE_END,
    DEFAULT_BRIDGE_START,
    DEFAULT_SLOTS,
    VALID_ROUTES,
    clamp_speed,
    detect_nearest_slot,
    evaluate_safety_gate,
    format_slot_name,
    interpolate_bridge_pose,
    is_shuttle_at_slot,
    normalize_slot_id,
    plan_montrac_route,
    sample_bridge_trajectory,
    trapezoidal_profile,
    validate_route,
    yaw_to_quaternion,
)


class TestBridgeKinematics:
    def test_trapezoidal_profile_full_cruise(self) -> None:
        dist = 1.87  # Distance between -11.85 and -13.72
        s0, v0, dur = trapezoidal_profile(dist, max_vel=0.60, accel=0.80, t=0.0)
        assert s0 == pytest.approx(0.0)
        assert v0 == pytest.approx(0.0)
        assert dur > dist / 0.60

        s_mid, v_mid, _ = trapezoidal_profile(dist, max_vel=0.60, accel=0.80, t=dur / 2.0)
        assert s_mid == pytest.approx(dist / 2.0, abs=1e-6)
        assert v_mid == pytest.approx(0.60, abs=1e-6)

        s_end, v_end, _ = trapezoidal_profile(dist, max_vel=0.60, accel=0.80, t=dur)
        assert s_end == pytest.approx(dist, abs=1e-9)
        assert v_end == pytest.approx(0.0, abs=1e-9)

    def test_trapezoidal_profile_triangular_short_move(self) -> None:
        dist = 0.20  # Too short to hit v_max=0.60 with accel=0.80 (needs 0.45 m)
        _, _, dur = trapezoidal_profile(dist, max_vel=0.60, accel=0.80, t=0.0)
        s_mid, v_mid, _ = trapezoidal_profile(dist, max_vel=0.60, accel=0.80, t=dur / 2.0)
        assert s_mid == pytest.approx(dist / 2.0, abs=1e-6)
        assert v_mid < 0.60
        assert v_mid == pytest.approx(math.sqrt(dist * 0.80), abs=1e-6)

    def test_interpolate_bridge_pose_endpoints_and_midpoint(self) -> None:
        p0 = interpolate_bridge_pose(DEFAULT_BRIDGE_START, DEFAULT_BRIDGE_END, 0.0)
        p_mid = interpolate_bridge_pose(DEFAULT_BRIDGE_START, DEFAULT_BRIDGE_END, 0.5)
        p1 = interpolate_bridge_pose(DEFAULT_BRIDGE_START, DEFAULT_BRIDGE_END, 1.0)

        assert (p0.x, p0.y, p0.z) == pytest.approx(DEFAULT_BRIDGE_START)
        assert (p1.x, p1.y, p1.z) == pytest.approx(DEFAULT_BRIDGE_END)
        assert p_mid.x == pytest.approx((-11.85 + -13.72) / 2.0)
        assert p_mid.y == pytest.approx(-4.515)
        assert p_mid.z == pytest.approx(0.8393)
        assert p_mid.yaw == pytest.approx(math.pi)

    def test_sample_bridge_trajectory_smooth_monotonic(self) -> None:
        samples = sample_bridge_trajectory(
            DEFAULT_BRIDGE_START,
            DEFAULT_BRIDGE_END,
            speed_mps=0.60,
            accel_mps2=0.80,
            rate_hz=20.0,
        )
        assert len(samples) >= 20
        assert samples[0].progress == pytest.approx(0.0)
        assert samples[-1].progress == pytest.approx(1.0)
        assert samples[0].velocity_mps == pytest.approx(0.0)
        assert samples[-1].velocity_mps == pytest.approx(0.0)
        assert samples[0].pose.x == pytest.approx(-11.85)
        assert samples[-1].pose.x == pytest.approx(-13.72)

        for prev, curr in zip(samples, samples[1:]):
            assert curr.time_sec > prev.time_sec
            assert curr.progress >= prev.progress
            assert curr.pose.x <= prev.pose.x + 1e-9
            assert curr.pose.y == pytest.approx(-4.515)
            assert curr.pose.z == pytest.approx(0.8393)
            assert curr.velocity_mps <= 0.60 + 1e-9

    def test_sample_bridge_trajectory_zero_distance(self) -> None:
        samples = sample_bridge_trajectory(DEFAULT_BRIDGE_START, DEFAULT_BRIDGE_START)
        assert len(samples) == 1
        assert samples[0].progress == pytest.approx(1.0)

    def test_yaw_to_quaternion_unit_norm(self) -> None:
        for yaw in (-math.pi, -math.pi / 2.0, 0.0, math.pi / 2.0, math.pi):
            qx, qy, qz, qw = yaw_to_quaternion(yaw)
            assert math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) == pytest.approx(1.0)


class TestRoutePlanning:
    def test_validate_route_accepts_all_contract_routes(self) -> None:
        for route in VALID_ROUTES:
            assert validate_route(route.lower()) == route
            assert validate_route(f'  {route}  ') == route

    def test_validate_route_rejects_unknown(self) -> None:
        with pytest.raises(ValueError, match='Unsupported Montrac route'):
            validate_route('INVALID_ROUTE')

    def test_poste_a_to_poste_b_stages_right_shuttle_and_hands_off_part(self) -> None:
        plan = plan_montrac_route(
            'POSTE_A_TO_POSTE_B',
            left_current_slot='slot_1',
            right_current_slot='slot_1',
            part_id='PART-001',
        )
        assert plan.required_rails == ('left', 'right')
        assert len(plan.steps) == 4

        # Step 1: Left rail slot_1 -> slot_2 carrying part on left_shuttle_1
        assert plan.steps[0].step_type == 'shuttle_move'
        assert plan.steps[0].rail == 'left'
        assert plan.steps[0].target_slot == 'slot_2'
        assert plan.steps[0].attach_holder == 'left_shuttle_1'

        # Step 2: Right shuttle staged from slot_1 -> slot_4 (visible motion!)
        assert plan.steps[1].step_type == 'shuttle_move'
        assert plan.steps[1].rail == 'right'
        assert plan.steps[1].target_slot == 'slot_4'
        assert plan.steps[1].attach_holder == ''

        # Step 3: Transfer bridge glide with workpiece on transfer_carriage
        assert plan.steps[2].step_type == 'bridge_transfer'
        assert plan.steps[2].rail == 'bridge'
        assert plan.steps[2].bridge_reverse is False
        assert plan.steps[2].attach_holder == 'transfer_carriage'

        # Step 4: Right shuttle slot_4 -> slot_1 carrying part on right_shuttle_1
        assert plan.steps[3].step_type == 'shuttle_move'
        assert plan.steps[3].rail == 'right'
        assert plan.steps[3].target_slot == 'slot_1'
        assert plan.steps[3].attach_holder == 'right_shuttle_1'
        assert plan.steps[3].complete_stage == 'AT_POSTE_B_SLOT'

    def test_poste_a_to_poste_b_skips_staging_when_right_already_at_slot_4(self) -> None:
        plan = plan_montrac_route(
            'POSTE_A_TO_POSTE_B',
            left_current_slot='slot_1',
            right_current_slot='slot_4',
            part_id='PART-002',
        )
        assert len(plan.steps) == 3
        assert [s.rail for s in plan.steps] == ['left', 'bridge', 'right']

    def test_poste_b_to_staubli_and_return(self) -> None:
        to_rework = plan_montrac_route('POSTE_B_TO_STAUBLI', part_id='PART-NOK')
        assert to_rework.required_rails == ('right',)
        assert len(to_rework.steps) == 1
        assert to_rework.steps[0].target_slot == 'slot_3'
        assert to_rework.steps[0].attach_holder == 'right_shuttle_1'
        assert to_rework.steps[0].complete_stage == 'AT_STAUBLI_SLOT'

        from_rework = plan_montrac_route('STAUBLI_TO_POSTE_B', part_id='PART-NOK')
        assert from_rework.required_rails == ('right',)
        assert len(from_rework.steps) == 1
        assert from_rework.steps[0].target_slot == 'slot_1'
        assert from_rework.steps[0].complete_stage == 'AT_POSTE_B_SLOT'

    def test_return_home_moves_only_off_home_shuttles(self) -> None:
        plan_both = plan_montrac_route(
            'RETURN_HOME',
            left_current_slot='slot_2',
            right_current_slot='slot_3',
        )
        assert [(s.rail, s.target_slot) for s in plan_both.steps] == [
            ('left', 'slot_1'),
            ('right', 'slot_1'),
            ('bridge', ''),
        ]
        assert plan_both.steps[-1].bridge_reverse is True

        plan_already_home = plan_montrac_route(
            'RETURN_HOME',
            left_current_slot='slot_1',
            right_current_slot='slot_1',
        )
        assert len(plan_already_home.steps) == 1
        assert plan_already_home.steps[0].step_type == 'bridge_transfer'


class TestSlotsAndSafety:
    def test_slot_normalization_and_arrival_predicate(self) -> None:
        assert normalize_slot_id('slot_1') == '1'
        assert normalize_slot_id('3') == '3'
        assert format_slot_name('2') == 'slot_2'

        # Matches real room_315_kinematic_shuttle_node returning reached_target_slot='3'
        assert is_shuttle_at_slot(
            state_x=-15.24,
            state_y=-5.54,
            reached_target_slot='3',
            mode='DISABLED',
            target_slot='slot_3',
            slot_xyz=DEFAULT_SLOTS['right']['slot_3'],
        )
        # Moving shuttle must NOT count as arrived when require_stopped=True
        assert not is_shuttle_at_slot(
            state_x=-15.24,
            state_y=-5.54,
            reached_target_slot='',
            mode='MOVING',
            target_slot='slot_3',
            slot_xyz=DEFAULT_SLOTS['right']['slot_3'],
        )
        # Spatial proximity fallback when stopped cleanly at target slot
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
        assert clamp_speed(0.0) == pytest.approx(0.45)
        assert clamp_speed(-1.0) == pytest.approx(0.45)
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

    def test_montrac_routes_yaml_matches_contract(self) -> None:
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
        assert params['transfer_carriage_entity'] == 'usine40_transfer_carriage'
        assert params['bridge_start_xyz'] == pytest.approx([-11.85, -4.515, 0.8393])
        assert params['bridge_end_xyz'] == pytest.approx([-13.72, -4.515, 0.8393])
        assert params['default_shuttle_speed_mps'] == pytest.approx(0.45)
        assert params['bridge_speed_mps'] == pytest.approx(0.60)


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
