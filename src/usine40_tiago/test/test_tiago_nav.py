"""Unit tests for usine40_tiago physical grasping, precision docking, A->B routing, and ISO/TS 15066."""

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
    GRIPPER_CLOSE_POS,
    GRIPPER_OPEN_POS,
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
    select_expedition_waypoint,
    slew_limit_cmd_vel,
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
    max_steps: int = 2400,
    params: DiffDriveParams | None = None,
    use_slew_limit: bool = True,
) -> tuple[float, float, float, bool, int]:
    """Run a 2D unicycle integration loop using ``compute_diff_drive_cmd`` + ``slew_limit_cmd_vel``."""
    cfg = DiffDriveParams.from_any(params)
    x, y, yaw = start
    tx, ty, tyaw = target
    v_lin_prev = 0.0
    v_ang_prev = 0.0
    for step in range(1, max_steps + 1):
        raw_lin, raw_ang, reached = compute_diff_drive_cmd(
            x, y, yaw, tx, ty, tyaw, speed_scale, cfg
        )
        if reached:
            return (x, y, yaw, True, step)
        if use_slew_limit:
            v_lin, v_ang = slew_limit_cmd_vel(
                raw_lin,
                raw_ang,
                v_lin_prev,
                v_ang_prev,
                dt,
                max_linear_accel=cfg.max_linear_accel,
                max_angular_accel=cfg.max_angular_accel,
            )
            assert abs(v_lin - v_lin_prev) <= cfg.max_linear_accel * dt + 1e-9
            assert abs(v_ang - v_ang_prev) <= cfg.max_angular_accel * dt + 1e-9
            v_lin_prev, v_ang_prev = v_lin, v_ang
        else:
            v_lin, v_ang = raw_lin, raw_ang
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

    def test_carried_workpiece_tcp_pose_tracks_tiago_heading(self) -> None:
        px, py, pz, pyaw = compute_carried_workpiece_pose(
            -12.80, -1.60, 0.0, math.pi, DEFAULT_CARRY_OFFSET
        )
        assert px == pytest.approx(-12.80 - DEFAULT_CARRY_OFFSET[0], abs=1e-5)
        assert py == pytest.approx(-1.60, abs=1e-5)
        assert pz == pytest.approx(DEFAULT_CARRY_OFFSET[2], abs=1e-5)
        assert abs(wrap_angle(pyaw - math.pi)) < 1e-5


class TestCorridorPlannerPhysicalMissionsAndZeroBackAndForth:
    def test_all_default_waypoints_in_north_corridor_bounds_and_exact_reach(self) -> None:
        for name, (wx, wy, _yaw) in DEFAULT_WAYPOINTS.items():
            assert -17.92 <= wx <= -7.52, f'{name} X={wx} outside Room 315'
            assert -2.00 <= wy <= -1.10, f'{name} Y={wy} outside open north corridor'

        # Verify reach_x = +0.580 m straight ahead lands exactly on calibrated station anchors
        reach_x = 0.580
        for wp_key, anchor_key in (
            ('stock', 'stock'),
            ('poste_a', 'poste_a_in'),
            ('poste_b', 'poste_b_in'),
            ('expedition', 'expedition'),
            ('expedition_p2', 'expedition_p2'),
        ):
            wx, wy, wyaw = DEFAULT_WAYPOINTS[wp_key]
            ax, ay, _az, _ayaw = DEFAULT_HANDOFF_ANCHORS[anchor_key]
            assert wx + reach_x * math.cos(wyaw) == pytest.approx(ax, abs=1e-3)
            assert wy + reach_x * math.sin(wyaw) == pytest.approx(ay, abs=1e-3)

    def test_home_to_stock_routes_via_corridor_spine(self) -> None:
        path_from_spawn = compute_corridor_path((-12.80, -1.20), 'stock', DEFAULT_WAYPOINTS)
        assert path_from_spawn == ['corridor_center', 'corridor_east', 'stock']

        path_from_home = compute_corridor_path('home', 'stock', DEFAULT_WAYPOINTS)
        assert path_from_home == ['corridor_center', 'corridor_east', 'stock']

    def test_stock_to_poste_a_orthogonal_dock(self) -> None:
        path = compute_corridor_path('stock', 'poste_a', DEFAULT_WAYPOINTS)
        assert path == ['corridor_east', 'poste_a']

    def test_poste_a_to_poste_b_orthogonal_north_spine_traversal(self) -> None:
        path = compute_corridor_path('poste_a', 'poste_b', DEFAULT_WAYPOINTS)
        assert path == ['corridor_east', 'corridor_center', 'corridor_west', 'poste_b']

        path_aliases = compute_corridor_path('bloc_a_out', 'bloc_b_in', DEFAULT_WAYPOINTS)
        assert path_aliases == ['corridor_east', 'corridor_center', 'corridor_west', 'poste_b_in']

    def test_stock_to_expedition_full_corridor_traversal(self) -> None:
        path = compute_corridor_path('stock', 'expedition', DEFAULT_WAYPOINTS)
        assert path == ['corridor_east', 'corridor_center', 'corridor_west', 'expedition']

    def test_poste_b_to_expedition_slots_via_corridor_west(self) -> None:
        assert compute_corridor_path('poste_b', 'expedition', DEFAULT_WAYPOINTS) == [
            'corridor_west',
            'expedition',
        ]
        assert compute_corridor_path('poste_b', 'expedition_p2', DEFAULT_WAYPOINTS) == [
            'corridor_west',
            'expedition_p2',
        ]

    def test_same_start_and_goal_returns_goal_immediately(self) -> None:
        assert compute_corridor_path('home', 'home', DEFAULT_WAYPOINTS) == ['home']
        assert compute_corridor_path('poste_a', 'poste_a_out', DEFAULT_WAYPOINTS) == ['poste_a_out']

        ax, ay, ayaw = DEFAULT_WAYPOINTS['poste_a']
        assert compute_corridor_path((ax, ay), 'poste_a', DEFAULT_WAYPOINTS) == ['poste_a']
        assert compute_diff_drive_cmd(ax, ay, ayaw, ax, ay, ayaw) == (0.0, 0.0, True)

    def test_unknown_waypoint_raises(self) -> None:
        with pytest.raises(ValueError, match='Unknown goal waypoint'):
            compute_corridor_path('home', 'nonexistent', DEFAULT_WAYPOINTS)
        with pytest.raises(ValueError, match='Unknown waypoint'):
            resolve_waypoint_name('nonexistent', DEFAULT_WAYPOINTS)

    def test_physical_gripper_pick_place_missions_and_side_by_side_expedition(self) -> None:
        assert GRIPPER_OPEN_POS == pytest.approx(0.030)
        assert GRIPPER_CLOSE_POS == pytest.approx(0.000)
        assert select_expedition_waypoint('BATCH-01-P01') == 'expedition'
        assert select_expedition_waypoint('BATCH-01-P02') == 'expedition_p2'
        assert select_expedition_waypoint('PART-002') == 'expedition_p2'

        # 1) Stock -> Poste A physical grasp & place with zero trailing retreat
        steps_s_to_a = plan_transport_mission('PICK_STOCK_DELIVER_POSTE_A', part_id='BATCH-P01')
        assert [(s.kind, s.target, s.stage) for s in steps_s_to_a] == [
            ('posture', 'stow', ''),
            ('gripper', 'open', ''),
            ('navigate', 'stock', ''),
            ('posture', 'reach_high', ''),
            ('posture', 'grasp_stock_exp', ''),
            ('gripper', 'close', ''),
            ('attach', 'tiago1', 'IN_TRANSIT_A'),
            ('posture', 'reach_high', ''),
            ('posture', 'carry', ''),
            ('navigate', 'poste_a', ''),
            ('posture', 'reach_high', ''),
            ('posture', 'place_poste_ab', ''),
            ('gripper', 'open', ''),
            ('attach', 'poste_a_in', 'AT_POSTE_A'),
            ('posture', 'reach_high', ''),
            ('posture', 'stow', ''),
        ]
        assert [s.target for s in steps_s_to_a if s.kind == 'navigate'] == ['stock', 'poste_a']

        # 2) Poste A -> Poste B physical grasp & place with zero trailing retreat
        steps_a_to_b = plan_transport_mission('PICK_POSTE_A_DELIVER_POSTE_B', part_id='BATCH-P01')
        assert [s.target for s in steps_a_to_b if s.kind == 'navigate'] == ['poste_a', 'poste_b']
        assert [s.target for s in steps_a_to_b if s.kind == 'gripper'] == ['open', 'close', 'open']
        assert steps_a_to_b[-1].kind == 'posture' and steps_a_to_b[-1].target == 'stow'

        # 3) Poste B -> Expedition selects expedition for P01 and expedition_p2 for P02
        steps_b_exp_p1 = plan_transport_mission(
            'PICK_POSTE_B_DELIVER_EXPEDITION', part_id='BATCH-P01'
        )
        assert [s.target for s in steps_b_exp_p1 if s.kind == 'navigate'] == [
            'poste_b',
            'expedition',
        ]
        steps_b_exp_p2 = plan_transport_mission(
            'PICK_POSTE_B_DELIVER_EXPEDITION', part_id='BATCH-P02'
        )
        assert [s.target for s in steps_b_exp_p2 if s.kind == 'navigate'] == [
            'poste_b',
            'expedition_p2',
        ]


class TestPrecisionDockingAccelRampAndSafetyScaling:
    def test_precision_docking_with_bounded_acceleration_ramp(self) -> None:
        params = DiffDriveParams()
        start = DEFAULT_SPAWN_POSE[:2] + (DEFAULT_SPAWN_POSE[3],)
        target = DEFAULT_WAYPOINTS['stock']
        x, y, yaw, reached, steps = _simulate_diff_drive(start, target, params=params)
        assert reached, f'Failed to converge in {steps} steps: pos=({x:.3f}, {y:.3f}, {yaw:.3f})'
        pos_err = math.hypot(x - target[0], y - target[1])
        yaw_err = abs(wrap_angle(target[2] - yaw))
        assert pos_err <= params.dock_pos_tol
        assert yaw_err <= params.dock_yaw_tol
        # Verify resulting TCP error at reach_x = +0.580 m is < 20 mm for reliable 84 mm jaw straddle
        tcp_err = math.hypot(pos_err, 0.580 * yaw_err)
        assert tcp_err < 0.020

    def test_bloc_a_to_bloc_b_corridor_mission_converges_collision_free(self) -> None:
        params = DiffDriveParams()
        x, y, yaw = DEFAULT_WAYPOINTS['poste_a']
        path = compute_corridor_path('poste_a', 'poste_b', DEFAULT_WAYPOINTS)
        assert path == ['corridor_east', 'corridor_center', 'corridor_west', 'poste_b']

        dt = 1.0 / 30.0
        v_lin_prev = 0.0
        v_ang_prev = 0.0
        for idx, wp_name in enumerate(path):
            tx, ty, tyaw = DEFAULT_WAYPOINTS[wp_name]
            is_last = idx == len(path) - 1
            reached = False
            for _ in range(1800):
                raw_lin, raw_ang, reached = compute_diff_drive_cmd(
                    x, y, yaw, tx, ty, tyaw, 1.0, params, align_final_yaw=is_last
                )
                if reached:
                    if is_last:
                        v_lin_prev, v_ang_prev = 0.0, 0.0
                    break
                v_lin, v_ang = slew_limit_cmd_vel(
                    raw_lin,
                    raw_ang,
                    v_lin_prev,
                    v_ang_prev,
                    dt,
                    max_linear_accel=params.max_linear_accel,
                    max_angular_accel=params.max_angular_accel,
                )
                v_lin_prev, v_ang_prev = v_lin, v_ang
                x += v_lin * math.cos(yaw) * dt
                y += v_lin * math.sin(yaw) * dt
                yaw = wrap_angle(yaw + v_ang * dt)
                assert -2.02 <= y <= -1.10
            assert reached, f'Did not reach waypoint {wp_name}'

        assert (
            math.hypot(x - DEFAULT_WAYPOINTS['poste_b'][0], y - DEFAULT_WAYPOINTS['poste_b'][1])
            <= params.dock_pos_tol
        )
        assert abs(wrap_angle(DEFAULT_WAYPOINTS['poste_b'][2] - yaw)) <= params.dock_yaw_tol

    def test_iso15066_zero_speed_scale_is_immediate_protective_stop(self) -> None:
        v_lin, v_ang, reached = compute_diff_drive_cmd(
            -12.80, -1.60, 0.0, -9.50, -1.60, 0.0, speed_scale=0.0
        )
        assert v_lin == 0.0
        assert v_ang == 0.0
        assert reached is False

        assert compute_diff_drive_cmd(-12.8, -1.60, 0.0, -9.5, -1.60, 0.0, -0.5) == (
            0.0,
            0.0,
            False,
        )
        assert compute_diff_drive_cmd(-12.8, -1.60, 0.0, -9.5, -1.60, 0.0, float('nan')) == (
            0.0,
            0.0,
            False,
        )

    def test_iso15066_partial_speed_scale_scales_linearly(self) -> None:
        params = {'max_linear_vel': 0.45, 'max_angular_vel': 0.90, 'pos_tol': 0.08, 'yaw_tol': 0.10}
        v_lin_full, v_ang_full, r_full = compute_diff_drive_cmd(
            -12.80, -1.60, 0.10, -9.50, -1.60, 0.0, speed_scale=1.0, params=params
        )
        v_lin_half, v_ang_half, r_half = compute_diff_drive_cmd(
            -12.80, -1.60, 0.10, -9.50, -1.60, 0.0, speed_scale=0.5, params=params
        )
        assert not r_full and not r_half
        assert v_lin_full > 0.0
        assert v_lin_half == pytest.approx(0.5 * v_lin_full, rel=1e-6)
        assert v_ang_half == pytest.approx(0.5 * v_ang_full, rel=1e-6)

    def test_rotate_in_place_when_facing_away(self) -> None:
        v_lin, v_ang, reached = compute_diff_drive_cmd(
            -12.80, -1.60, math.pi, -9.50, -1.60, 0.0, speed_scale=1.0
        )
        assert v_lin == 0.0
        assert abs(v_ang) > 0.0
        assert not reached


class TestPosturesZeroSetEntityPoseAndConfig:
    def test_all_default_postures_within_sdf_limits_and_pure_vertical_torso_grasp(self) -> None:
        assert len(TIAGO_JOINT_NAMES) == 10
        assert len(TIAGO_JOINT_LIMITS) == 10
        required_postures = (
            'stow',
            'reach_high',
            'grasp_stock_exp',
            'place_stock_exp',
            'grasp_poste_ab',
            'place_poste_ab',
            'carry',
        )
        for name in required_postures:
            assert name in DEFAULT_POSTURES
            validated = validate_tiago_posture(DEFAULT_POSTURES[name])
            assert len(validated) == 10

        # Verify arm_1..arm_7 are identical across reach_high, grasp_*, and place_* so descent
        # and lift are 100% vertical along +-Z via torso_lift_joint!
        arm_joints_high = DEFAULT_POSTURES['reach_high'][1:8]
        for vertical_posture in (
            'grasp_stock_exp',
            'place_stock_exp',
            'grasp_poste_ab',
            'place_poste_ab',
        ):
            assert DEFAULT_POSTURES[vertical_posture][1:8] == pytest.approx(arm_joints_high)
            assert DEFAULT_POSTURES['reach_high'][0] > DEFAULT_POSTURES[vertical_posture][0] + 0.12

        # Release postures sit 3.9-4.0 mm above grasp postures for smooth DART gravity settle
        assert DEFAULT_POSTURES['place_stock_exp'][0] - DEFAULT_POSTURES['grasp_stock_exp'][
            0
        ] == pytest.approx(0.0039, abs=5e-4)
        assert DEFAULT_POSTURES['place_poste_ab'][0] - DEFAULT_POSTURES['grasp_poste_ab'][
            0
        ] == pytest.approx(0.0040, abs=5e-4)

    def test_multi_point_minimum_jerk_posture_interpolation(self) -> None:
        transitions = (
            (DEFAULT_POSTURES['stow'], DEFAULT_POSTURES['reach_high'], 1.0),
            (DEFAULT_POSTURES['reach_high'], DEFAULT_POSTURES['grasp_stock_exp'], 0.9),
            (DEFAULT_POSTURES['reach_high'], DEFAULT_POSTURES['carry'], 1.0),
            (DEFAULT_POSTURES['carry'], DEFAULT_POSTURES['reach_high'], 1.0),
            (DEFAULT_POSTURES['reach_high'], DEFAULT_POSTURES['place_poste_ab'], 0.9),
            (DEFAULT_POSTURES['reach_high'], DEFAULT_POSTURES['stow'], 1.0),
        )
        for q_start, q_end, dur in transitions:
            pts = interpolate_posture_trajectory(q_start, q_end, dur, rate_hz=25.0)
            assert len(pts) >= 22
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

    def test_zero_workpiece_set_entity_pose_calls_in_tiago_package(self) -> None:
        pkg_dir = Path(__file__).resolve().parents[1] / 'usine40_tiago'
        for py_file in pkg_dir.glob('*.py'):
            src = py_file.read_text(encoding='utf-8')
            tree = ast.parse(src, filename=str(py_file))
            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom) and node.module:
                    assert 'ros_gz_interfaces' not in node.module, (
                        f'Forbidden ros_gz_interfaces import in {py_file.name}'
                    )
            assert '_dispatch_gazebo_fallback_pose' not in src
            assert '/set_pose' not in src, f'Forbidden /set_pose in {py_file.name}'

    def test_tiago_waypoints_yaml_matches_physics_contract(self) -> None:
        yaml_path = Path(__file__).resolve().parents[1] / 'config' / 'tiago_waypoints.yaml'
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
        assert params['gripper_topic'] == '/tiago1/gripper/position_command'
        assert params['gripper_open_pos'] == pytest.approx(0.030)
        assert params['gripper_close_pos'] == pytest.approx(0.000)
        assert params['world_pose_rate_hz'] == pytest.approx(30.0)
        assert params['control_rate_hz'] == pytest.approx(30.0)
        assert params['trajectory_rate_hz'] == pytest.approx(25.0)
        assert ctrl['max_linear_vel'] <= 0.55
        assert ctrl['dock_pos_tol'] == pytest.approx(0.015)
        assert ctrl['dock_yaw_tol'] == pytest.approx(0.018)

        for name in DEFAULT_WAYPOINTS:
            assert name in wps
            _wx, wy, _yaw = wps[name]
            assert -2.00 <= wy <= -1.10

        for name, expected_q in DEFAULT_POSTURES.items():
            validate_tiago_posture(postures[name])
            assert tuple(postures[name]) == pytest.approx(expected_q)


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
