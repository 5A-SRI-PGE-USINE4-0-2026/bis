"""Unit tests for usine40_tiago 3D wall clearance, central-bay docking, closed-loop joints, and ROS 2 control."""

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
    ROOM315_WALL_BOXES,
    TIAGO_JOINT_LIMITS,
    TIAGO_JOINT_NAMES,
    VALID_MISSIONS,
    DiffDriveParams,
    compute_carried_workpiece_pose,
    compute_corridor_path,
    compute_diff_drive_cmd,
    compute_min_tiago_clearance_m,
    compute_tiago_arm_fk_world,
    evaluate_posture_convergence,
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
    in_yaw_align = False
    for step in range(1, max_steps + 1):
        dist = math.hypot(tx - x, ty - y)
        if dist <= cfg.dock_pos_tol:
            in_yaw_align = True
        elif dist > max(3.0 * cfg.dock_pos_tol, 0.014):
            in_yaw_align = False

        raw_lin, raw_ang, reached = compute_diff_drive_cmd(
            x,
            y,
            yaw,
            tx,
            ty,
            tyaw,
            speed_scale,
            cfg,
            align_final_yaw=True,
            in_final_yaw_align=in_yaw_align,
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

    def test_quaternion_yaw_roundtrip(self) -> None:
        for yaw in (-2.5, -math.pi / 2.0, 0.0, 0.75, math.pi / 2.0, 2.9):
            q = yaw_to_quaternion(yaw)
            assert quaternion_to_yaw(*q) == pytest.approx(yaw, abs=1e-6)

    def test_carried_workpiece_tcp_pose_tracks_tiago_heading(self) -> None:
        px, py, pz, pyaw = compute_carried_workpiece_pose(
            -12.80, -1.55, 0.0, math.pi, DEFAULT_CARRY_OFFSET
        )
        assert px == pytest.approx(-12.80 - DEFAULT_CARRY_OFFSET[0], abs=1e-5)
        assert py == pytest.approx(-1.55, abs=1e-5)
        assert pz == pytest.approx(DEFAULT_CARRY_OFFSET[2], abs=1e-5)
        assert abs(wrap_angle(pyaw - math.pi)) < 1e-5


class TestCentralBayCorridorPlannerAndMissions:
    def test_all_waypoints_within_interior_bounds_and_exact_se3_fk_handoffs(self) -> None:
        for name, (wx, wy, _yaw) in DEFAULT_WAYPOINTS.items():
            assert -17.92 <= wx <= -7.52, f'{name} X={wx} outside Room 315'
            assert -3.40 <= wy <= -1.10, f'{name} Y={wy} outside corridor/central bay'

        # Verify exact 3D SE(3) forward kinematics gripper_tcp matches calibrated station anchors!
        station_checks = (
            ('stock', 'stock', 'grasp_stock_exp', 0.7200 + 0.0484),
            ('poste_a', 'poste_a_in', 'grasp_poste_ab', 0.6324 + 0.0484),
            ('poste_b', 'poste_b_in', 'grasp_poste_ab', 0.6324 + 0.0484),
            ('expedition', 'expedition', 'grasp_stock_exp', 0.7200 + 0.0484),
            ('expedition_p2', 'expedition_p2', 'grasp_stock_exp', 0.7200 + 0.0484),
        )
        for wp_key, anchor_key, posture_key, expected_tcp_z in station_checks:
            wx, wy, wyaw = DEFAULT_WAYPOINTS[wp_key]
            ax, ay, _az, _ayaw = DEFAULT_HANDOFF_ANCHORS[anchor_key]
            fk = compute_tiago_arm_fk_world(wx, wy, wyaw, DEFAULT_POSTURES[posture_key])
            tx, ty, tz = fk['gripper_tcp']
            assert tx == pytest.approx(ax, abs=2e-3), f'{wp_key} TCP X={tx} != {ax}'
            assert ty == pytest.approx(ay, abs=2e-3), f'{wp_key} TCP Y={ty} != {ay}'
            assert tz == pytest.approx(expected_tcp_z, abs=4e-3), f'{wp_key} TCP Z={tz}'

    def test_corridor_and_central_bay_paths(self) -> None:
        assert compute_corridor_path((-12.80, -1.20), 'stock', DEFAULT_WAYPOINTS) == [
            'corridor_center',
            'corridor_east',
            'stock',
        ]
        assert compute_corridor_path('stock', 'poste_a', DEFAULT_WAYPOINTS) == [
            'corridor_east',
            'corridor_center',
            'bay_center',
            'poste_a',
        ]
        assert compute_corridor_path('poste_a', 'poste_b', DEFAULT_WAYPOINTS) == [
            'bay_center',
            'poste_b',
        ]
        assert compute_corridor_path('bloc_a_out', 'bloc_b_in', DEFAULT_WAYPOINTS) == [
            'bay_center',
            'poste_b_in',
        ]
        assert compute_corridor_path('poste_b', 'expedition', DEFAULT_WAYPOINTS) == [
            'bay_center',
            'corridor_center',
            'corridor_west',
            'expedition',
        ]
        assert compute_corridor_path('poste_b', 'expedition_p2', DEFAULT_WAYPOINTS) == [
            'bay_center',
            'corridor_center',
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
        assert GRIPPER_OPEN_POS == pytest.approx(0.064)
        assert GRIPPER_CLOSE_POS == pytest.approx(0.000)
        assert select_expedition_waypoint('BATCH-01-P01') == 'expedition'
        assert select_expedition_waypoint('BATCH-01-P02') == 'expedition_p2'

        steps_s_to_a = plan_transport_mission('PICK_STOCK_DELIVER_POSTE_A', part_id='BATCH-P01')
        assert [s.target for s in steps_s_to_a if s.kind == 'navigate'] == ['stock', 'poste_a']
        assert [s.target for s in steps_s_to_a if s.kind == 'gripper'] == ['open', 'close', 'open']
        assert steps_s_to_a[-1].kind == 'posture' and steps_s_to_a[-1].target == 'stow'

        steps_a_to_b = plan_transport_mission('PICK_POSTE_A_DELIVER_POSTE_B', part_id='BATCH-P01')
        assert [s.target for s in steps_a_to_b if s.kind == 'navigate'] == ['poste_a', 'poste_b']
        assert steps_a_to_b[-1].kind == 'posture' and steps_a_to_b[-1].target == 'stow'

        steps_b_exp_p2 = plan_transport_mission(
            'PICK_POSTE_B_DELIVER_EXPEDITION', part_id='BATCH-P02'
        )
        assert [s.target for s in steps_b_exp_p2 if s.kind == 'navigate'] == [
            'poste_b',
            'expedition_p2',
        ]


class TestSweptVolume3DWallClearance:
    """Verify >= 5 cm (actual >= 15 cm) 3D clearance from all carters, walls & Yaskawa bases."""

    def test_360_degree_rotation_clearance_at_all_waypoints(self) -> None:
        headings = [wrap_angle(k * (2.0 * math.pi / 36.0)) for k in range(36)]
        for wp_name, (wx, wy, _wyaw) in DEFAULT_WAYPOINTS.items():
            for p_name in ('stow', 'carry'):
                posture = DEFAULT_POSTURES[p_name]
                for yaw in headings:
                    clearance, link_name, obs_name = compute_min_tiago_clearance_m(
                        wx, wy, yaw, posture
                    )
                    assert clearance >= 0.15, (
                        f'Clearance violation at {wp_name} yaw={yaw:.2f} ({p_name}): '
                        f'{link_name} <-> {obs_name} = {clearance:.3f} m (< 0.15 m)'
                    )

    def test_interpolated_pick_and_place_swept_trajectories_clear_all_walls(self) -> None:
        dock_stations = ('stock', 'poste_a', 'poste_b', 'expedition', 'expedition_p2')
        arm_sequence = (
            ('stow', 'reach_high', 1.0),
            ('reach_high', 'grasp_stock_exp', 0.9),
            ('reach_high', 'grasp_poste_ab', 0.9),
            ('reach_high', 'carry', 0.8),
            ('carry', 'reach_high', 0.8),
            ('reach_high', 'place_poste_ab', 0.9),
            ('reach_high', 'place_stock_exp', 0.9),
            ('reach_high', 'stow', 0.9),
        )
        for wp_name in dock_stations:
            wx, wy, wyaw = DEFAULT_WAYPOINTS[wp_name]
            for src_p, dst_p, dur in arm_sequence:
                pts = interpolate_posture_trajectory(
                    DEFAULT_POSTURES[src_p], DEFAULT_POSTURES[dst_p], dur, rate_hz=25.0
                )
                for pt in pts:
                    clearance, link_name, obs_name = compute_min_tiago_clearance_m(
                        wx, wy, wyaw, pt.positions
                    )
                    assert clearance >= 0.18, (
                        f'Arm trajectory {src_p}->{dst_p} at {wp_name} too close to wall: '
                        f'{link_name} <-> {obs_name} = {clearance:.3f} m'
                    )


class TestPrecisionDockingAndContinuousDrivingClearance:
    def test_4mm_precision_docking_with_bounded_acceleration_ramp(self) -> None:
        params = DiffDriveParams()
        start = DEFAULT_WAYPOINTS['bay_center']
        target = DEFAULT_WAYPOINTS['poste_a']
        x, y, yaw, reached, steps = _simulate_diff_drive(start, target, params=params)
        assert reached, f'Failed to converge in {steps} steps: pos=({x:.4f}, {y:.4f}, {yaw:.4f})'
        pos_err = math.hypot(x - target[0], y - target[1])
        yaw_err = abs(wrap_angle(target[2] - yaw))
        assert pos_err <= 0.014
        assert yaw_err <= params.dock_yaw_tol

    def test_full_continuous_driving_legs_maintain_3d_wall_clearance(self) -> None:
        params = DiffDriveParams()
        dt = 1.0 / 30.0
        legs = (
            ('stock', 'poste_a', DEFAULT_POSTURES['carry']),
            ('poste_a', 'poste_b', DEFAULT_POSTURES['carry']),
            ('poste_b', 'expedition_p2', DEFAULT_POSTURES['carry']),
        )
        for src_wp, dst_wp, carry_posture in legs:
            x, y, yaw = DEFAULT_WAYPOINTS[src_wp]
            path = compute_corridor_path(src_wp, dst_wp, DEFAULT_WAYPOINTS)
            v_lin_prev = 0.0
            v_ang_prev = 0.0
            for idx, wp_name in enumerate(path):
                tx, ty, tyaw = DEFAULT_WAYPOINTS[wp_name]
                is_last = idx == len(path) - 1
                in_yaw_align = False
                reached = False
                for step_i in range(2200):
                    dist = math.hypot(tx - x, ty - y)
                    if is_last:
                        if dist <= params.dock_pos_tol:
                            in_yaw_align = True
                        elif dist > max(3.0 * params.dock_pos_tol, 0.014):
                            in_yaw_align = False

                    raw_lin, raw_ang, reached = compute_diff_drive_cmd(
                        x,
                        y,
                        yaw,
                        tx,
                        ty,
                        tyaw,
                        1.0,
                        params,
                        align_final_yaw=is_last,
                        in_final_yaw_align=in_yaw_align,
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
                    if step_i % 4 == 0:
                        cl, lk, ob = compute_min_tiago_clearance_m(x, y, yaw, carry_posture)
                        assert cl >= 0.08, (
                            f'Driving {src_wp}->{dst_wp} ({wp_name}) clearance={cl:.3f}m ({lk}<->{ob})'
                        )
                assert reached, f'Did not reach {wp_name} on leg {src_wp}->{dst_wp}'

    def test_iso15066_zero_and_partial_speed_scaling(self) -> None:
        assert compute_diff_drive_cmd(
            -12.80, -1.55, 0.0, -9.50, -1.55, 0.0, speed_scale=0.0
        ) == (0.0, 0.0, False)
        v1, w1, _ = compute_diff_drive_cmd(
            -12.80, -1.55, 0.10, -9.50, -1.55, 0.0, speed_scale=1.0
        )
        vh, wh, _ = compute_diff_drive_cmd(
            -12.80, -1.55, 0.10, -9.50, -1.55, 0.0, speed_scale=0.5
        )
        assert vh == pytest.approx(0.5 * v1, rel=1e-6)
        assert wh == pytest.approx(0.5 * w1, rel=1e-6)


class TestClosedLoopJointConvergenceAndROS2ControlContract:
    def test_closed_loop_joint_state_convergence_predicate(self) -> None:
        target = DEFAULT_POSTURES['grasp_poste_ab']
        near = list(target)
        near[0] += 0.008  # within 12 mm prismatic tol
        near[3] -= 0.020  # within 0.035 rad revolute tol
        ok, err, _ = evaluate_posture_convergence(near, target)
        assert ok is True
        assert err == pytest.approx(0.020, abs=1e-6)

        stalled = list(target)
        stalled[2] -= 0.12  # stalled against obstacle (> 0.035 rad)
        ok_stall, err_stall, worst_j = evaluate_posture_convergence(stalled, target)
        assert ok_stall is False
        assert worst_j == 'arm_2_joint'
        assert err_stall == pytest.approx(0.12, abs=1e-6)

    def test_all_postures_within_sdf_limits_and_sagittal_aligned(self) -> None:
        for name, posture in DEFAULT_POSTURES.items():
            validated = validate_tiago_posture(posture)
            assert len(validated) == 10, f'{name} must have 10 joints'
            # Every posture keeps arm_1_joint = 0.7696 so the shoulder never swings sideways!
            assert validated[1] == pytest.approx(0.7696)

    def test_pure_ros2_cmd_vel_joint_trajectory_and_zero_set_entity_pose(self) -> None:
        pkg_dir = Path(__file__).resolve().parents[1] / 'usine40_tiago'
        node_src = (pkg_dir / 'tiago_logistics_node.py').read_text(encoding='utf-8')
        assert 'Twist' in node_src and '/tiago1/cmd_vel' in node_src
        assert 'JointTrajectory' in node_src and '/tiago1/joint_trajectory' in node_src
        assert 'JointState' in node_src and '/tiago1/joint_states' in node_src
        assert 'evaluate_posture_convergence' in node_src
        assert '/tiago1/gripper/position_command' in node_src

        for py_file in pkg_dir.glob('*.py'):
            src = py_file.read_text(encoding='utf-8')
            tree = ast.parse(src, filename=str(py_file))
            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom) and node.module:
                    assert 'ros_gz_interfaces' not in node.module
            assert '_dispatch_gazebo_fallback_pose' not in src
            assert '/set_pose' not in src

    def test_tiago_waypoints_yaml_matches_wall_and_tiago_spec(self) -> None:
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
        assert params['carry_offset'] == pytest.approx([0.580, 0.0, 0.920])
        assert params['gripper_open_pos'] == pytest.approx(0.064)
        assert params['gripper_close_pos'] == pytest.approx(0.000)
        assert params['joint_prismatic_tol_m'] == pytest.approx(0.012)
        assert params['joint_revolute_tol_rad'] == pytest.approx(0.035)
        assert ctrl['dock_pos_tol'] == pytest.approx(0.004)
        assert ctrl['dock_yaw_tol'] == pytest.approx(0.005)

        for name, expected_wp in DEFAULT_WAYPOINTS.items():
            assert tuple(wps[name]) == pytest.approx(expected_wp)

        for name, expected_q in DEFAULT_POSTURES.items():
            validate_tiago_posture(postures[name])
            assert tuple(postures[name]) == pytest.approx(expected_q)


def _parse_simple_yaml_scalars(text: str) -> dict[str, object]:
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
