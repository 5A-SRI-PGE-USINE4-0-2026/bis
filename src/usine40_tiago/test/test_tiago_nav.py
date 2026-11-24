"""Unit tests for usine40_tiago SE(2) odometry, Bloc A -> Bloc B routing, smooth postures, and ISO/TS 15066."""

import ast
from pathlib import Path
import math
import re

import pytest

try:
    import yaml
except ImportError:  # pragma: no cover - fallback for isolated pytest venvs
    yaml = None

from usine40_tiago.nav_controller import (
    DEFAULT_CARRY_OFFSET,
    DEFAULT_HANDOFF_ANCHORS,
    DEFAULT_POSTURES,
    DEFAULT_SPAWN_POSE,
    DEFAULT_WAYPOINTS,
    TIAGO_JOINT_LIMITS,
    TIAGO_JOINT_NAMES,
    VALID_MISSIONS,
    DiffDriveParams,
    compute_carried_workpiece_pose,
    compute_corridor_path,
    compute_diff_drive_cmd,
    interpolate_posture_trajectory,
    odom_to_world,
    plan_transport_mission,
    quaternion_to_yaw,
    resolve_waypoint_name,
    validate_mission,
    validate_tiago_posture,
    wrap_angle,
    yaw_to_quaternion,
)


def _simulate_diff_drive(
    start: tuple[float, float, float],
    target: tuple[float, float, float],
    *,
    speed_scale: float = 1.0,
    dt: float = 1.0 / 30.0,
    max_steps: int = 1800,
    params: DiffDriveParams | None = None,
) -> tuple[float, float, float, bool, int]:
    """Run a 2D unicycle integration loop using ``compute_diff_drive_cmd``."""
    x, y, yaw = start
    tx, ty, tyaw = target
    for step in range(1, max_steps + 1):
        v_lin, v_ang, reached = compute_diff_drive_cmd(
            x, y, yaw, tx, ty, tyaw, speed_scale, params
        )
        if reached:
            return (x, y, yaw, True, step)
        x += v_lin * math.cos(yaw) * dt
        y += v_lin * math.sin(yaw) * dt
        yaw = wrap_angle(yaw + v_ang * dt)
    return (x, y, yaw, False, max_steps)


class TestOdomSE2AndWorkpiecePose:
    def test_odom_to_world_at_origin_equals_spawn(self) -> None:
        sx, sy, _sz, syaw = DEFAULT_SPAWN_POSE
        wx, wy, wyaw = odom_to_world(sx, sy, syaw, 0.0, 0.0, 0.0)
        assert wx == pytest.approx(sx)
        assert wy == pytest.approx(sy)
        assert wyaw == pytest.approx(wrap_angle(syaw))

    def test_odom_to_world_forward_south_from_spawn(self) -> None:
        wx, wy, wyaw = odom_to_world(-12.80, -1.20, -math.pi / 2.0, 1.0, 0.0, 0.0)
        assert wx == pytest.approx(-12.80, abs=1e-6)
        assert wy == pytest.approx(-2.20, abs=1e-6)
        assert wyaw == pytest.approx(-math.pi / 2.0, abs=1e-6)

    def test_odom_to_world_lateral_and_rotation_exact_se2(self) -> None:
        wx, wy, wyaw = odom_to_world(-12.80, -1.20, -math.pi / 2.0, 0.0, 2.0, math.pi / 2.0)
        assert wx == pytest.approx(-10.80, abs=1e-6)
        assert wy == pytest.approx(-1.20, abs=1e-6)
        assert wyaw == pytest.approx(0.0, abs=1e-6)

    def test_odom_to_world_arbitrary_angle(self) -> None:
        angle = math.pi / 4.0
        wx, wy, wyaw = odom_to_world(1.0, 2.0, angle, math.sqrt(2.0), 0.0, math.pi / 4.0)
        assert wx == pytest.approx(2.0, abs=1e-6)
        assert wy == pytest.approx(3.0, abs=1e-6)
        assert wyaw == pytest.approx(math.pi / 2.0, abs=1e-6)

    def test_quaternion_yaw_roundtrip(self) -> None:
        for yaw in (-2.5, -math.pi / 2.0, 0.0, 0.75, math.pi / 2.0, 2.9):
            q = yaw_to_quaternion(yaw)
            assert quaternion_to_yaw(*q) == pytest.approx(yaw, abs=1e-6)

    def test_carried_workpiece_gazebo_pose_tracks_tiago_heading(self) -> None:
        px, py, pz, pyaw = compute_carried_workpiece_pose(
            -12.80, -1.55, 0.0, math.pi, DEFAULT_CARRY_OFFSET
        )
        assert px == pytest.approx(-12.80 - DEFAULT_CARRY_OFFSET[0], abs=1e-5)
        assert py == pytest.approx(-1.55, abs=1e-5)
        assert pz == pytest.approx(DEFAULT_CARRY_OFFSET[2], abs=1e-5)
        assert abs(wrap_angle(pyaw - math.pi)) < 1e-5


class TestCorridorPlannerAndZeroRedundantBackAndForths:
    def test_all_default_waypoints_in_north_corridor_bounds(self) -> None:
        for name, (wx, wy, _yaw) in DEFAULT_WAYPOINTS.items():
            assert -17.92 <= wx <= -7.52, f'{name} X={wx} outside Room 315'
            assert -1.95 <= wy <= -1.10, f'{name} Y={wy} outside open north corridor'

    def test_home_to_stock_routes_via_corridor_spine(self) -> None:
        path = compute_corridor_path('home', 'stock', DEFAULT_WAYPOINTS)
        assert path == ['corridor_center', 'corridor_east', 'stock']

    def test_stock_to_poste_a_avoids_direct_table_cut(self) -> None:
        path = compute_corridor_path('stock', 'poste_a', DEFAULT_WAYPOINTS)
        assert path == ['corridor_east', 'poste_a']

    def test_poste_a_to_poste_b_pulls_out_to_corridor_center(self) -> None:
        path = compute_corridor_path('poste_a', 'poste_b', DEFAULT_WAYPOINTS)
        assert path == ['corridor_center', 'poste_b']

        path_aliases = compute_corridor_path('bloc_a_out', 'bloc_b_in', DEFAULT_WAYPOINTS)
        assert path_aliases == ['corridor_center', 'poste_b_in']

    def test_stock_to_expedition_full_corridor_traversal(self) -> None:
        path = compute_corridor_path('stock', 'expedition', DEFAULT_WAYPOINTS)
        assert path == ['corridor_east', 'corridor_center', 'corridor_west', 'expedition']

    def test_poste_b_to_expedition_via_corridor_west(self) -> None:
        path = compute_corridor_path('poste_b', 'expedition', DEFAULT_WAYPOINTS)
        assert path == ['corridor_west', 'expedition']

    def test_coordinate_start_near_waypoint_and_mid_corridor(self) -> None:
        path_near_home = compute_corridor_path((-12.78, -1.22), 'poste_b', DEFAULT_WAYPOINTS)
        assert path_near_home == ['corridor_center', 'poste_b']

        path_mid = compute_corridor_path((-11.20, -1.35), 'expedition', DEFAULT_WAYPOINTS)
        assert path_mid[0] in ('corridor_center', 'corridor_east')
        assert path_mid[-1] == 'expedition'

    def test_same_start_and_goal_returns_goal_immediately(self) -> None:
        assert compute_corridor_path('home', 'home', DEFAULT_WAYPOINTS) == ['home']
        assert compute_corridor_path('poste_a', 'poste_a_out', DEFAULT_WAYPOINTS) == ['poste_a_out']

        # Already parked at poste_a or poste_b -> zero-velocity immediate convergence
        ax, ay, ayaw = DEFAULT_WAYPOINTS['poste_a']
        assert compute_corridor_path((ax, ay), 'poste_a', DEFAULT_WAYPOINTS) == ['poste_a']
        assert compute_diff_drive_cmd(ax, ay, ayaw, ax, ay, ayaw) == (0.0, 0.0, True)

        bx, by, byaw = DEFAULT_WAYPOINTS['poste_b']
        assert compute_corridor_path((bx, by), 'poste_b', DEFAULT_WAYPOINTS) == ['poste_b']
        assert compute_diff_drive_cmd(bx, by, byaw, bx, by, byaw) == (0.0, 0.0, True)

    def test_unknown_waypoint_raises(self) -> None:
        with pytest.raises(ValueError, match='Unknown goal waypoint'):
            compute_corridor_path('home', 'nonexistent', DEFAULT_WAYPOINTS)
        with pytest.raises(ValueError, match='Unknown waypoint'):
            resolve_waypoint_name('nonexistent', DEFAULT_WAYPOINTS)

    def test_missions_finish_stowed_at_destination_with_zero_back_and_forth(self) -> None:
        assert 'PICK_POSTE_A_DELIVER_POSTE_B' in VALID_MISSIONS
        for alias in (
            'pick_poste_a_deliver_poste_b',
            'PICK_BLOC_A_DELIVER_BLOC_B',
            'TRANSFER_POSTE_A_TO_POSTE_B',
            'TIAGO_TRANSIT_A_TO_B',
        ):
            assert validate_mission(alias) == 'PICK_POSTE_A_DELIVER_POSTE_B'

        # 1) Stock -> Poste A finishes stowed at poste_a (NO corridor_center retreat!)
        steps_s_to_a = plan_transport_mission('PICK_STOCK_DELIVER_POSTE_A')
        assert [(s.kind, s.target, s.stage) for s in steps_s_to_a] == [
            ('posture', 'stow', ''),
            ('navigate', 'stock', ''),
            ('posture', 'reach_table', ''),
            ('attach', 'tiago1', 'IN_TRANSIT_A'),
            ('posture', 'carry', ''),
            ('navigate', 'poste_a', ''),
            ('posture', 'reach_table', ''),
            ('attach', 'poste_a_in', 'AT_POSTE_A'),
            ('posture', 'stow', ''),
        ]
        assert [s.target for s in steps_s_to_a if s.kind == 'navigate'] == ['stock', 'poste_a']

        # 2) Poste A -> Poste B finishes stowed at poste_b (NO corridor_center retreat!)
        steps_a_to_b = plan_transport_mission('PICK_POSTE_A_DELIVER_POSTE_B')
        assert [(s.kind, s.target, s.stage) for s in steps_a_to_b] == [
            ('posture', 'stow', ''),
            ('navigate', 'poste_a', ''),
            ('posture', 'reach_table', ''),
            ('attach', 'tiago1', 'IN_TRANSIT_A_TO_B'),
            ('posture', 'carry', ''),
            ('navigate', 'poste_b', ''),
            ('posture', 'reach_table', ''),
            ('attach', 'poste_b_in', 'POSTE_B_IN'),
            ('posture', 'stow', ''),
        ]
        assert [s.target for s in steps_a_to_b if s.kind == 'navigate'] == ['poste_a', 'poste_b']

        # 3) Poste B -> Expedition finishes stowed at expedition (NO trailing home trip!)
        steps_b_to_exp = plan_transport_mission('PICK_POSTE_B_DELIVER_EXPEDITION')
        assert [(s.kind, s.target, s.stage) for s in steps_b_to_exp] == [
            ('posture', 'stow', ''),
            ('navigate', 'poste_b', ''),
            ('posture', 'reach_table', ''),
            ('attach', 'tiago1', 'IN_TRANSIT_EXP'),
            ('posture', 'carry', ''),
            ('navigate', 'expedition', ''),
            ('posture', 'reach_table', ''),
            ('attach', 'world_expedition', 'EXPEDITED'),
            ('posture', 'stow', ''),
        ]
        assert [s.target for s in steps_b_to_exp if s.kind == 'navigate'] == [
            'poste_b',
            'expedition',
        ]

        # 4) Explicit GO_HOME remains intact
        steps_home = plan_transport_mission('GO_HOME')
        assert [(s.kind, s.target) for s in steps_home] == [
            ('posture', 'stow'),
            ('navigate', 'home'),
        ]

        assert DEFAULT_HANDOFF_ANCHORS['poste_a_out'][:3] == pytest.approx((-10.45, -2.55, 0.66))
        assert DEFAULT_HANDOFF_ANCHORS['poste_b_in'][:3] == pytest.approx((-15.10, -2.55, 0.66))


class TestDiffDriveAndSafetyScaling:
    def test_rotate_then_drive_then_align_convergence(self) -> None:
        params = DiffDriveParams()
        start = DEFAULT_WAYPOINTS['home']
        target = DEFAULT_WAYPOINTS['corridor_east']
        x, y, yaw, reached, steps = _simulate_diff_drive(start, target, params=params)
        assert reached, f'Failed to converge in {steps} steps: pos=({x:.2f}, {y:.2f}, {yaw:.2f})'
        assert math.hypot(x - target[0], y - target[1]) <= params.pos_tol
        assert abs(wrap_angle(target[2] - yaw)) <= params.yaw_tol

    def test_bloc_a_to_bloc_b_corridor_mission_converges_collision_free(self) -> None:
        params = DiffDriveParams()
        x, y, yaw = DEFAULT_WAYPOINTS['poste_a']
        path = compute_corridor_path('poste_a', 'poste_b', DEFAULT_WAYPOINTS)
        assert path == ['corridor_center', 'poste_b']

        dt = 1.0 / 30.0
        for idx, wp_name in enumerate(path):
            tx, ty, tyaw = DEFAULT_WAYPOINTS[wp_name]
            is_last = idx == len(path) - 1
            for _ in range(1400):
                v_lin, v_ang, reached = compute_diff_drive_cmd(
                    x, y, yaw, tx, ty, tyaw, 1.0, params, align_final_yaw=is_last
                )
                if reached:
                    break
                x += v_lin * math.cos(yaw) * dt
                y += v_lin * math.sin(yaw) * dt
                yaw = wrap_angle(yaw + v_ang * dt)
                assert -1.95 <= y <= -1.10
            assert reached, f'Did not reach waypoint {wp_name}'

        assert math.hypot(x - DEFAULT_WAYPOINTS['poste_b'][0], y - DEFAULT_WAYPOINTS['poste_b'][1]) <= params.pos_tol
        assert abs(wrap_angle(DEFAULT_WAYPOINTS['poste_b'][2] - yaw)) <= params.yaw_tol

    def test_iso15066_zero_speed_scale_is_immediate_protective_stop(self) -> None:
        v_lin, v_ang, reached = compute_diff_drive_cmd(
            -12.80, -1.45, 0.0, -9.50, -1.45, 0.0, speed_scale=0.0
        )
        assert v_lin == 0.0
        assert v_ang == 0.0
        assert reached is False

        assert compute_diff_drive_cmd(-12.8, -1.45, 0.0, -9.5, -1.45, 0.0, -0.5) == (0.0, 0.0, False)
        assert compute_diff_drive_cmd(-12.8, -1.45, 0.0, -9.5, -1.45, 0.0, float('nan')) == (0.0, 0.0, False)

    def test_iso15066_partial_speed_scale_scales_linearly(self) -> None:
        params = {'max_linear_vel': 0.45, 'max_angular_vel': 0.90, 'pos_tol': 0.08, 'yaw_tol': 0.10}
        v_lin_full, v_ang_full, r_full = compute_diff_drive_cmd(
            -12.80, -1.45, 0.10, -9.50, -1.45, 0.0, speed_scale=1.0, params=params
        )
        v_lin_half, v_ang_half, r_half = compute_diff_drive_cmd(
            -12.80, -1.45, 0.10, -9.50, -1.45, 0.0, speed_scale=0.5, params=params
        )
        assert not r_full and not r_half
        assert v_lin_full > 0.0
        assert v_lin_half == pytest.approx(0.5 * v_lin_full, rel=1e-6)
        assert v_ang_half == pytest.approx(0.5 * v_ang_full, rel=1e-6)

    def test_rotate_in_place_when_facing_away(self) -> None:
        v_lin, v_ang, reached = compute_diff_drive_cmd(
            -12.80, -1.45, math.pi, -9.50, -1.45, 0.0, speed_scale=1.0
        )
        assert v_lin == 0.0
        assert abs(v_ang) > 0.0
        assert not reached


class TestPosturesTrajectoryInterpolationAndConfig:
    def test_all_default_postures_strictly_within_sdf_limits_and_forward_aligned(self) -> None:
        assert len(TIAGO_JOINT_NAMES) == 10
        assert len(TIAGO_JOINT_LIMITS) == 10
        for name, posture in DEFAULT_POSTURES.items():
            validated = validate_tiago_posture(posture)
            assert len(validated) == 10, f'{name} must have 10 joints'

        # reach_table <-> carry stay aligned in TIAGo's forward +X plane (arm_1=1.57, arm_3=-1.57)
        # while carry lifts torso_lift_joint cleanly above reach_table.
        assert DEFAULT_POSTURES['reach_table'][1] == pytest.approx(1.57)
        assert DEFAULT_POSTURES['carry'][1] == pytest.approx(1.57)
        assert DEFAULT_POSTURES['carry'][0] > DEFAULT_POSTURES['reach_table'][0] + 0.10

    def test_multi_point_minimum_jerk_posture_interpolation(self) -> None:
        transitions = (
            (DEFAULT_POSTURES['stow'], DEFAULT_POSTURES['reach_table'], 1.2),
            (DEFAULT_POSTURES['reach_table'], DEFAULT_POSTURES['carry'], 1.0),
            (DEFAULT_POSTURES['carry'], DEFAULT_POSTURES['reach_table'], 1.2),
            (DEFAULT_POSTURES['reach_table'], DEFAULT_POSTURES['stow'], 1.0),
        )
        for q_start, q_end, dur in transitions:
            pts = interpolate_posture_trajectory(q_start, q_end, dur, rate_hz=25.0)
            assert len(pts) >= 25
            prev_t = 0.0
            for pt in pts:
                assert pt.time_from_start_sec > prev_t
                prev_t = pt.time_from_start_sec
                validate_tiago_posture(pt.positions)
            assert pts[-1].time_from_start_sec == pytest.approx(dur)
            assert pts[-1].positions == pytest.approx(q_end)
            assert pts[-1].velocities == pytest.approx((0.0,) * 10)

    def test_posture_validator_rejects_out_of_bounds_joint(self) -> None:
        bad = list(DEFAULT_POSTURES['stow'])
        bad[1] = -0.5  # arm_1_joint lower limit is 0.0
        with pytest.raises(ValueError, match='arm_1_joint'):
            validate_tiago_posture(bad)

    def test_validate_mission(self) -> None:
        for m in VALID_MISSIONS:
            assert validate_mission(m.lower()) == m
        with pytest.raises(ValueError, match='Unsupported TIAGo mission'):
            validate_mission('FLY_TO_MARS')

    def test_tiago_waypoints_yaml_matches_30hz_contract_and_limits(self) -> None:
        yaml_path = (
            Path(__file__).resolve().parents[1] / 'config' / 'tiago_waypoints.yaml'
        )
        raw_text = yaml_path.read_text(encoding='utf-8')
        if yaml is not None:
            data = yaml.safe_load(raw_text)
            params = data['tiago_logistics_node']['ros__parameters']
            ctrl = params['controller']
            wps = params['waypoints']
            postures = params['postures']
        else:
            flat = _parse_simple_yaml_scalars(raw_text)
            params = flat
            ctrl = flat
            wps = flat
            postures = flat

        assert params['spawn_pose'] == pytest.approx([-12.80, -1.20, 0.0, -1.5708])
        assert params['world_pose_rate_hz'] == pytest.approx(30.0)
        assert params['control_rate_hz'] == pytest.approx(30.0)
        assert params['trajectory_rate_hz'] == pytest.approx(25.0)
        assert ctrl['max_linear_vel'] == pytest.approx(0.45)
        assert ctrl['max_angular_vel'] == pytest.approx(0.90)
        assert ctrl['pos_tol'] == pytest.approx(0.08)
        assert ctrl['yaw_tol'] == pytest.approx(0.10)

        for name in DEFAULT_WAYPOINTS:
            assert name in wps
            wx, wy, _yaw = wps[name]
            assert -1.95 <= wy <= -1.10

        for name in ('stow', 'carry', 'reach_table'):
            validate_tiago_posture(postures[name])
            assert tuple(postures[name]) == pytest.approx(DEFAULT_POSTURES[name])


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
