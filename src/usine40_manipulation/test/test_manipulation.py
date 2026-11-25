"""Comprehensive pure-Python pytest suite for usine40_manipulation (Lot 3)."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from usine40_manipulation.trajectory_utils import (
    MIN_JERK_PEAK_VELOCITY_FACTOR,
    STAUBLI_JOINTS,
    STAUBLI_JOINT_LIMITS,
    YASKAWA_HC10_VELOCITY_LIMITS,
    YASKAWA_JOINTS,
    YASKAWA_JOINT_LIMITS,
    TrajectoryPoint,
    generate_min_jerk_trajectory,
    load_station_trajectories,
    min_duration_for_velocity_limits,
    reorder_joint_vector,
    seconds_to_sec_nanosec,
    validate_joint_positions,
    validate_station_config,
    validate_trajectory_limits,
)
from usine40_manipulation.yaskawa_bridge_core import (
    YaskawaMotoRosChannel,
    load_ros1_bridge_mapping,
)

PKG_ROOT = Path(__file__).resolve().parents[1]
TRAJECTORIES_YAML = PKG_ROOT / 'config' / 'station_trajectories.yaml'
BRIDGE_MAPPING_YAML = PKG_ROOT / 'config' / 'ros1_bridge_mapping.yaml'


# ---------------------------------------------------------------------------
# Minimal Pure-Python Forward Kinematics (URDF verification against contract)
# ---------------------------------------------------------------------------
def _matmul4(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [
        [sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
        for i in range(4)
    ]


def _rot_axis(axis: tuple[float, float, float], theta: float) -> list[list[float]]:
    x, y, z = axis
    norm = math.sqrt(x * x + y * y + z * z)
    x, y, z = x / norm, y / norm, z / norm
    c, s = math.cos(theta), math.sin(theta)
    t = 1.0 - c
    return [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0.0],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0.0],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _trans(x: float, y: float, z: float) -> list[list[float]]:
    return [
        [1.0, 0.0, 0.0, x],
        [0.0, 1.0, 0.0, y],
        [0.0, 0.0, 1.0, z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _fk_yaskawa_tcp(
    base_xyzyaw: tuple[float, float, float, float],
    q: tuple[float, ...],
    tool_z: float,
) -> tuple[float, float, float]:
    bx, by, bz, byaw = base_xyzyaw
    t = _matmul4(_trans(bx, by, bz), _rot_axis((0.0, 0.0, 1.0), byaw))
    t = _matmul4(t, _matmul4(_trans(0.0, 0.0, 0.275), _rot_axis((0.0, 0.0, 1.0), q[0])))
    t = _matmul4(t, _rot_axis((0.0, 1.0, 0.0), q[1]))
    t = _matmul4(t, _matmul4(_trans(0.0, 0.0, 0.700), _rot_axis((0.0, -1.0, 0.0), q[2])))
    t = _matmul4(t, _matmul4(_trans(0.0, 0.0, -0.500), _rot_axis((0.0, 0.0, 1.0), q[3])))
    t = _matmul4(t, _matmul4(_trans(0.0, 0.162, 0.0), _rot_axis((0.0, -1.0, 0.0), q[4])))
    t = _matmul4(t, _rot_axis((0.0, 0.0, 1.0), q[5]))
    t = _matmul4(t, _matmul4(_trans(0.0, 0.0, -tool_z), _rot_axis((1.0, 0.0, 0.0), math.pi)))
    return (t[0][3], t[1][3], t[2][3])


def _fk_staubli_tcp(
    base_xyzyaw: tuple[float, float, float, float],
    q: tuple[float, ...],
) -> tuple[float, float, float]:
    bx, by, bz, byaw = base_xyzyaw
    t = _matmul4(_trans(bx, by, bz), _rot_axis((0.0, 0.0, 1.0), byaw))
    t = _matmul4(t, _matmul4(_trans(0.0, 0.0, 0.375), _rot_axis((0.0, 0.0, 1.0), q[0])))
    t = _matmul4(t, _rot_axis((0.0, 1.0, 0.0), q[1]))
    t = _matmul4(t, _matmul4(_trans(0.0, 0.02, 0.40), _rot_axis((0.0, 1.0, 0.0), q[2])))
    t = _matmul4(t, _rot_axis((0.0, 0.0, 1.0), q[3]))
    t = _matmul4(t, _matmul4(_trans(0.0, 0.0, 0.45), _rot_axis((0.0, 1.0, 0.0), q[4])))
    t = _matmul4(t, _matmul4(_trans(0.0, 0.0, 0.07), _rot_axis((0.0, 0.0, 1.0), q[5])))
    t = _matmul4(t, _trans(0.0, 0.0, 0.0647))
    return (t[0][3], t[1][3], t[2][3])


# ---------------------------------------------------------------------------
# 1. Station Trajectories YAML & SDF Limit Verification
# ---------------------------------------------------------------------------
class TestStationTrajectoriesYaml:
    def test_all_three_stations_loaded_and_valid(self) -> None:
        stations = load_station_trajectories(TRAJECTORIES_YAML)
        assert set(stations.keys()) == {'poste_a', 'poste_b', 'staubli'}

        for sid, station in stations.items():
            errors = validate_station_config(station, rate_hz=50.0)
            assert errors == [], f'Validation errors for {sid}: {errors}'

    def test_exact_robot_names_joints_limits_and_grippers(self) -> None:
        stations = load_station_trajectories(TRAJECTORIES_YAML)

        poste_a = stations['poste_a']
        assert poste_a.robot_name == 'yaskawa_hc10dt_1'
        assert poste_a.joint_names == YASKAWA_JOINTS
        assert poste_a.joint_limits == YASKAWA_JOINT_LIMITS
        assert poste_a.gripper.open_position_m == pytest.approx(0.030)
        assert poste_a.gripper.close_position_m == pytest.approx(0.0)
        assert poste_a.waypoints['home'] == (0.0, 0.0, 1.57, 0.0, -1.57, 0.0)

        poste_b = stations['poste_b']
        assert poste_b.robot_name == 'yaskawa_hc10_1'
        assert poste_b.joint_names == YASKAWA_JOINTS
        assert poste_b.joint_limits == YASKAWA_JOINT_LIMITS
        assert poste_b.gripper.open_position_m == pytest.approx(0.030)
        assert poste_b.gripper.close_position_m == pytest.approx(0.0)
        assert poste_b.waypoints['home'] == (0.0, 0.0, 1.57, 0.0, -1.57, 0.0)

        staubli = stations['staubli']
        assert staubli.robot_name == 'staubli1'
        assert staubli.joint_names == STAUBLI_JOINTS
        assert staubli.joint_limits == STAUBLI_JOINT_LIMITS
        assert staubli.gripper.open_position_m == pytest.approx(0.030)
        assert staubli.gripper.close_position_m == pytest.approx(0.0)
        assert staubli.waypoints['home'] == (0.0, 0.0, 1.57, 0.0, 0.0, 0.0)

    def test_every_waypoint_strictly_inside_sdf_limits(self) -> None:
        stations = load_station_trajectories(TRAJECTORIES_YAML)
        safety_margin_rad = 0.04
        for sid, station in stations.items():
            for wp_name, coords in station.waypoints.items():
                res = validate_joint_positions(
                    coords,
                    station.joint_limits,
                    joint_names=station.joint_names,
                    tolerance=0.0,
                )
                assert res.valid, f'{sid}.{wp_name}: {res.reason}'
                for jname, val, (lo, hi) in zip(
                    station.joint_names, coords, station.joint_limits, strict=True
                ):
                    assert lo + safety_margin_rad < val < hi - safety_margin_rad, (
                        f'{sid}.{wp_name}.{jname}={val} too close to SDF limit [{lo}, {hi}]'
                    )

    def test_required_operations_and_workpiece_handoff_hooks(self) -> None:
        stations = load_station_trajectories(TRAJECTORIES_YAML)

        assert {'OP1_ASSEMBLE_TO_HANDOFF', 'OP1_ASSEMBLE_TO_SHUTTLE', 'HOME'} <= set(
            stations['poste_a'].operations.keys()
        )
        assert {
            'OP2_CONDITION_AND_STAGE',
            'OP2_RESTAGE_FROM_SHUTTLE',
            'OP2_STAGE_FOR_REWORK',
            'OP2_FINAL_UNLOAD',
            'HOME',
        } <= set(stations['poste_b'].operations.keys())
        assert {'REWORK_PART', 'HOME'} <= set(stations['staubli'].operations.keys())

        # Poste A OP1_ASSEMBLE_TO_HANDOFF hooks: grasp -> fixture OP1_DONE -> poste_a_out for TIAGo
        op1_handoff_wp = [
            s.workpiece for s in stations['poste_a'].operations['OP1_ASSEMBLE_TO_HANDOFF'] if s.workpiece
        ]
        assert any(w.command == 'ATTACH' and w.holder == 'yaskawa_hc10dt_1' for w in op1_handoff_wp)
        assert any(w.holder == 'poste_a_fixture' and w.stage == 'OP1_DONE' for w in op1_handoff_wp)
        assert any(w.holder == 'poste_a_out' and w.stage == 'OP1_DONE' for w in op1_handoff_wp)

        # Intra-Bloc-A Poste A OP1_ASSEMBLE_TO_SHUTTLE hooks preserved for local Zone A rail
        op1_wp = [s.workpiece for s in stations['poste_a'].operations['OP1_ASSEMBLE_TO_SHUTTLE'] if s.workpiece]
        assert any(w.holder == 'left_shuttle_1' and w.stage == 'OP1_DONE' for w in op1_wp)

        # Poste B OP2 hooks: picks from TIAGo input handoff -> fixture OP2_DONE + retract clear_camera
        op2_steps = stations['poste_b'].operations['OP2_CONDITION_AND_STAGE']
        assert any(s.waypoint == 'on_input' for s in op2_steps)
        assert op2_steps[-1].waypoint == 'clear_camera'
        assert any(
            s.workpiece and s.workpiece.holder == 'poste_b_fixture' and s.workpiece.stage == 'OP2_DONE'
            for s in op2_steps
        )
        restage_steps = stations['poste_b'].operations['OP2_RESTAGE_FROM_SHUTTLE']
        assert any(s.waypoint == 'on_shuttle' for s in restage_steps)
        assert restage_steps[-1].waypoint == 'clear_camera'

        # Poste B rework routing & final unload hooks
        rework_route_wp = [s.workpiece for s in stations['poste_b'].operations['OP2_STAGE_FOR_REWORK'] if s.workpiece]
        assert any(w.holder == 'right_shuttle_1' for w in rework_route_wp)
        unload_wp = [s.workpiece for s in stations['poste_b'].operations['OP2_FINAL_UNLOAD'] if s.workpiece]
        assert any(w.holder == 'poste_b_out' and w.stage == 'READY_EXPEDITION' for w in unload_wp)

        # Staubli rework hooks: CLEAR_DEFECT + REWORK_DONE + REWORKED_CONFORMING + back to right_shuttle_1
        rework_steps = stations['staubli'].operations['REWORK_PART']
        rework_wp = [s.workpiece for s in rework_steps if s.workpiece]
        assert any(
            w.command == 'CLEAR_DEFECT'
            and w.stage == 'REWORK_DONE'
            and w.quality_status == 'REWORKED_CONFORMING'
            and w.simulated_defect is False
            for w in rework_wp
        )
        assert any(w.holder == 'right_shuttle_1' and w.stage == 'REWORK_DONE' for w in rework_wp)

    def test_forward_kinematics_matches_interface_contract_zones(self) -> None:
        stations = load_station_trajectories(TRAJECTORIES_YAML)

        # Poste A (yaskawa_hc10dt_1): tool_z = 0.170 + 0.1515 = 0.3215
        base_a = (-10.4366, -3.00, 0.62, 1.57)
        pa_in = _fk_yaskawa_tcp(base_a, stations['poste_a'].waypoints['grasp_input'], 0.3215)
        assert math.hypot(pa_in[0] - (-11.08), pa_in[1] - (-2.98)) < 0.03
        pa_fix = _fk_yaskawa_tcp(base_a, stations['poste_a'].waypoints['on_fixture'], 0.3215)
        assert math.hypot(pa_fix[0] - (-10.85), pa_fix[1] - (-2.95)) < 0.03
        pa_sh = _fk_yaskawa_tcp(base_a, stations['poste_a'].waypoints['on_shuttle'], 0.3215)
        assert math.hypot(pa_sh[0] - (-10.3201), pa_sh[1] - (-3.8648)) < 0.03

        # Poste B (yaskawa_hc10_1): tool_z = 0.130 + 0.1182 = 0.2482
        base_b = (-15.1622, -3.00, 0.62, 1.57)
        pb_sh = _fk_yaskawa_tcp(base_b, stations['poste_b'].waypoints['on_shuttle'], 0.2482)
        assert math.hypot(pb_sh[0] - (-14.9498), pb_sh[1] - (-3.8561)) < 0.03
        pb_fix = _fk_yaskawa_tcp(base_b, stations['poste_b'].waypoints['on_fixture'], 0.2482)
        assert math.hypot(pb_fix[0] - (-14.75), pb_fix[1] - (-2.95)) < 0.03
        pb_out = _fk_yaskawa_tcp(base_b, stations['poste_b'].waypoints['on_output'], 0.2482)
        assert math.hypot(pb_out[0] - (-14.54), pb_out[1] - (-3.18)) < 0.03
        # clear_camera must stay clear of ZED 2 Poste B (-14.85, -2.95) AND carter_droit west wall (X=-15.59)
        pb_clr = _fk_yaskawa_tcp(base_b, stations['poste_b'].waypoints['clear_camera'], 0.2482)
        assert math.hypot(pb_clr[0] - (-14.85), pb_clr[1] - (-2.95)) > 0.60
        assert pb_clr[0] > -15.40

        # Staubli (staubli1)
        base_s = (-15.1622, -6.00, 1.00, 1.57)
        ps_sh = _fk_staubli_tcp(base_s, stations['staubli'].waypoints['on_shuttle'])
        assert math.hypot(ps_sh[0] - (-15.2399), ps_sh[1] - (-5.5358)) < 0.03
        ps_p2 = _fk_staubli_tcp(base_s, stations['staubli'].waypoints['rework_fixture_p2'])
        assert math.hypot(ps_p2[0] - (-14.85), ps_p2[1] - (-5.90)) < 0.03


# ---------------------------------------------------------------------------
# 2. Minimum-Jerk 5th-Order Polynomial Trajectory Generator Tests
# ---------------------------------------------------------------------------
class TestMinimumJerkTrajectory:
    def test_boundary_conditions_and_strictly_increasing_time(self) -> None:
        q0 = (0.0, 0.0, 1.57, 0.0, -1.57, 0.0)
        q1 = (1.0, 0.4, 0.8, 0.1, -0.3, 0.2)
        duration = 2.0
        traj = generate_min_jerk_trajectory(q0, q1, duration_sec=duration, rate_hz=50.0)

        assert len(traj) == 101  # 2.0s * 50Hz + 1

        # Tuple unpacking (t, positions, velocities, accelerations)
        t0, p0, v0, a0 = traj[0]
        t_end, p_end, v_end, a_end = traj[-1]

        assert t0 == 0.0
        assert t_end == pytest.approx(duration)
        assert p0 == q0
        assert p_end == q1
        assert v0 == (0.0,) * 6
        assert v_end == (0.0,) * 6
        assert a0 == (0.0,) * 6
        assert a_end == (0.0,) * 6

        # Strictly increasing timestamps
        for prev, curr in zip(traj[:-1], traj[1:], strict=True):
            assert curr.time_from_start > prev.time_from_start

        # Midpoint properties of quintic minimum-jerk polynomial:
        # s(0.5) = 0.5, s'(0.5) = 1.875 / T, s''(0.5) = 0.0
        mid = traj[len(traj) // 2]
        assert mid.time_from_start == pytest.approx(duration * 0.5)
        for i in range(6):
            expected_pos = 0.5 * (q0[i] + q1[i])
            expected_vel = MIN_JERK_PEAK_VELOCITY_FACTOR * (q1[i] - q0[i]) / duration
            assert mid.positions[i] == pytest.approx(expected_pos, abs=1e-9)
            assert mid.velocities[i] == pytest.approx(expected_vel, abs=1e-9)
            assert mid.accelerations[i] == pytest.approx(0.0, abs=1e-9)

    def test_zero_displacement_hold_trajectory(self) -> None:
        q = (0.1, -0.2, 1.5, 0.0, -1.2, 0.0)
        traj = generate_min_jerk_trajectory(q, q, duration_sec=0.2, rate_hz=50.0)
        assert len(traj) == 11
        for pt in traj:
            assert pt.positions == q
            assert pt.velocities == (0.0,) * 6
            assert pt.accelerations == (0.0,) * 6

    def test_min_duration_guarantees_velocity_limit_compliance(self) -> None:
        q0 = (-1.8, 0.2, 0.8, 0.0, -0.6, 0.0)
        q1 = (1.5, -0.1, 1.3, 0.0, -1.4, 0.0)
        min_dur = min_duration_for_velocity_limits(
            q0, q1, YASKAWA_HC10_VELOCITY_LIMITS, safety_factor=0.90
        )
        traj = generate_min_jerk_trajectory(q0, q1, duration_sec=min_dur, rate_hz=50.0)
        res = validate_trajectory_limits(
            traj,
            YASKAWA_JOINT_LIMITS,
            YASKAWA_HC10_VELOCITY_LIMITS,
            joint_names=YASKAWA_JOINTS,
        )
        assert res.valid, res.reason

    def test_invalid_inputs_raise_value_error(self) -> None:
        with pytest.raises(ValueError):
            generate_min_jerk_trajectory([0.0], [0.0, 1.0], duration_sec=1.0)
        with pytest.raises(ValueError):
            generate_min_jerk_trajectory([0.0], [1.0], duration_sec=0.0)
        with pytest.raises(ValueError):
            generate_min_jerk_trajectory([0.0], [1.0], duration_sec=-1.0)
        with pytest.raises(ValueError):
            generate_min_jerk_trajectory([math.nan], [1.0], duration_sec=1.0)
        with pytest.raises(ValueError):
            generate_min_jerk_trajectory([0.0], [1.0], duration_sec=1.0, rate_hz=0.0)

    def test_seconds_to_sec_nanosec_rounding(self) -> None:
        assert seconds_to_sec_nanosec(0.0) == (0, 0)
        assert seconds_to_sec_nanosec(1.25) == (1, 250_000_000)
        assert seconds_to_sec_nanosec(1.9999999999) == (2, 0)


# ---------------------------------------------------------------------------
# 3. MotoROS Trajectory Validation & ROS 1 Bridge Parity Tests
# ---------------------------------------------------------------------------
class TestMotoRosValidationAndBridgeAdapter:
    def _make_channel(self, initial_enabled: bool = False) -> YaskawaMotoRosChannel:
        cfg = load_ros1_bridge_mapping(BRIDGE_MAPPING_YAML)
        return YaskawaMotoRosChannel(
            mapping=cfg.robots['yaskawa_LEFT'],
            joint_names=cfg.joint_names,
            joint_limits=cfg.joint_limits,
            velocity_limits=cfg.velocity_limits,
            start_position_tolerance_rad=0.05,
            joint_state_stale_sec=2.0,
            initial_enabled=initial_enabled,
        )

    def test_ros1_bridge_mapping_yaml_completeness_and_no_hardcoded_ips(self) -> None:
        cfg = load_ros1_bridge_mapping(BRIDGE_MAPPING_YAML)
        assert set(cfg.robots.keys()) == {'yaskawa_LEFT', 'yaskawa_RIGHT'}

        left = cfg.robots['yaskawa_LEFT']
        right = cfg.robots['yaskawa_RIGHT']
        assert left.gz_robot_name == 'yaskawa_hc10dt_1'
        assert left.robot_ip == '10.100.12.134'
        assert right.gz_robot_name == 'yaskawa_hc10_1'
        assert right.robot_ip == '10.100.12.133'

        topic_names = {entry['topic'] for entry in cfg.topics}
        assert {
            '/yaskawa_LEFT/joint_states',
            '/yaskawa_LEFT/joint_path_command',
            '/yaskawa_RIGHT/joint_states',
            '/yaskawa_RIGHT/joint_path_command',
        } <= topic_names

        service_names = {entry['service'] for entry in cfg.services_2_to_1}
        assert {
            '/yaskawa_LEFT/robot_enable',
            '/yaskawa_LEFT/robot_disable',
            '/yaskawa_LEFT/stop_motion',
            '/yaskawa_RIGHT/robot_enable',
            '/yaskawa_RIGHT/robot_disable',
            '/yaskawa_RIGHT/stop_motion',
        } <= service_names

        action_names = {entry['action'] for entry in cfg.actions}
        assert {
            '/yaskawa_LEFT/joint_trajectory_action',
            '/yaskawa_RIGHT/joint_trajectory_action',
        } <= action_names

        # Verify zero hardcoded controller IPs inside Python source modules
        py_dir = PKG_ROOT / 'usine40_manipulation'
        for py_file in py_dir.glob('*.py'):
            src = py_file.read_text(encoding='utf-8')
            assert '10.100.12.134' not in src, f'Hardcoded IP in {py_file.name}'
            assert '10.100.12.133' not in src, f'Hardcoded IP in {py_file.name}'

    def test_robot_enable_disable_gate(self) -> None:
        ch = self._make_channel(initial_enabled=False)
        q0 = (0.0, 0.0, 1.57, 0.0, -1.57, 0.0)
        q1 = (0.2, 0.1, 1.40, 0.0, -1.40, 0.0)
        ch.update_joint_state(YASKAWA_JOINTS, q0, timestamp_sec=10.0)
        traj = generate_min_jerk_trajectory(q0, q1, duration_sec=1.0, rate_hz=50.0)

        # Must reject before robot_enable
        d_disabled = ch.validate_and_prepare_command(YASKAWA_JOINTS, traj, now_sec=10.1)
        assert not d_disabled.accepted
        assert d_disabled.action == 'REJECT'
        assert 'robot_enable' in d_disabled.reason

        # Enable -> accept
        ok, _ = ch.enable()
        assert ok
        d_enabled = ch.validate_and_prepare_command(YASKAWA_JOINTS, traj, now_sec=10.2)
        assert d_enabled.accepted
        assert d_enabled.action == 'EXECUTE'
        assert d_enabled.duration_sec == pytest.approx(1.0)
        assert ch.in_motion is True

        # Disable -> stops motion and rejects further commands
        ok, _ = ch.disable()
        assert ok
        assert ch.enabled is False
        assert ch.in_motion is False
        d_after_disable = ch.validate_and_prepare_command(YASKAWA_JOINTS, traj, now_sec=10.3)
        assert not d_after_disable.accepted

    def test_empty_points_trajectory_is_immediate_stop_command(self) -> None:
        ch = self._make_channel(initial_enabled=True)
        q0 = (0.0, 0.0, 1.57, 0.0, -1.57, 0.0)
        q1 = (0.3, 0.1, 1.40, 0.0, -1.40, 0.0)
        ch.update_joint_state(YASKAWA_JOINTS, q0, timestamp_sec=1.0)
        traj = generate_min_jerk_trajectory(q0, q1, duration_sec=1.0, rate_hz=50.0)

        # Start motion
        d1 = ch.validate_and_prepare_command(YASKAWA_JOINTS, traj, now_sec=1.1)
        assert d1.accepted and ch.in_motion

        # Empty points stops motion cleanly
        d_stop = ch.validate_and_prepare_command(YASKAWA_JOINTS, [], now_sec=1.2)
        assert d_stop.accepted
        assert d_stop.action == 'STOP'
        assert ch.in_motion is False

        # Pure validator also flags empty trajectory as stop command
        val = validate_trajectory_limits([], YASKAWA_JOINT_LIMITS, YASKAWA_HC10_VELOCITY_LIMITS)
        assert val.valid and val.is_stop_command

    def test_velocity_overflow_rejected(self) -> None:
        ch = self._make_channel(initial_enabled=True)
        q0 = (0.0, 0.0, 1.57, 0.0, -1.57, 0.0)
        q1 = (2.5, 0.0, 1.57, 0.0, -1.57, 0.0)  # 2.5 rad in 0.5s -> peak vel 9.375 > 2.2689 rad/s
        ch.update_joint_state(YASKAWA_JOINTS, q0, timestamp_sec=5.0)
        too_fast = generate_min_jerk_trajectory(q0, q1, duration_sec=0.5, rate_hz=50.0)

        decision = ch.validate_and_prepare_command(YASKAWA_JOINTS, too_fast, now_sec=5.1)
        assert not decision.accepted
        assert 'velocity limit exceeded' in decision.reason

        # Also reject disguised fast move where explicit velocities are forged to 0
        forged_pts = [
            TrajectoryPoint(0.0, q0, (0.0,) * 6, (0.0,) * 6),
            TrajectoryPoint(0.2, q1, (0.0,) * 6, (0.0,) * 6),
        ]
        decision_forged = ch.validate_and_prepare_command(
            YASKAWA_JOINTS, forged_pts, now_sec=5.1
        )
        assert not decision_forged.accepted
        assert 'segment average velocity exceeded' in decision_forged.reason

    def test_missing_velocities_and_non_monotonic_time_rejected(self) -> None:
        q0 = (0.0, 0.0, 1.57, 0.0, -1.57, 0.0)
        q1 = (0.1, 0.0, 1.57, 0.0, -1.57, 0.0)

        # Missing explicit velocities (MotoROS parity)
        no_vel_pts = [
            {'time_from_start': 0.0, 'positions': q0, 'velocities': ()},
            {'time_from_start': 1.0, 'positions': q1, 'velocities': ()},
        ]
        res_no_vel = validate_trajectory_limits(
            no_vel_pts, YASKAWA_JOINT_LIMITS, YASKAWA_HC10_VELOCITY_LIMITS
        )
        assert not res_no_vel.valid
        assert 'explicit velocities required' in res_no_vel.reason

        # Non-strictly increasing timestamps
        bad_time_pts = [
            TrajectoryPoint(0.0, q0, (0.0,) * 6, (0.0,) * 6),
            TrajectoryPoint(0.5, q1, (0.0,) * 6, (0.0,) * 6),
            TrajectoryPoint(0.5, q1, (0.0,) * 6, (0.0,) * 6),
        ]
        res_bad_time = validate_trajectory_limits(
            bad_time_pts, YASKAWA_JOINT_LIMITS, YASKAWA_HC10_VELOCITY_LIMITS
        )
        assert not res_bad_time.valid
        assert 'strictly increasing' in res_bad_time.reason

    def test_position_limit_violation_rejected(self) -> None:
        q0 = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        q_bad = (0.0, 0.0, -0.25, 0.0, 0.0, 0.0)  # joint_3_u lower limit is -0.087266
        traj = generate_min_jerk_trajectory(q0, q_bad, duration_sec=1.0, rate_hz=50.0)
        res = validate_trajectory_limits(
            traj,
            YASKAWA_JOINT_LIMITS,
            YASKAWA_HC10_VELOCITY_LIMITS,
            joint_names=YASKAWA_JOINTS,
        )
        assert not res.valid
        assert 'joint_3_u' in res.reason

    def test_start_pose_proximity_and_joint_reordering(self) -> None:
        ch = self._make_channel(initial_enabled=True)
        q_cur = (0.0, 0.0, 1.57, 0.0, -1.57, 0.0)
        ch.update_joint_state(YASKAWA_JOINTS, q_cur, timestamp_sec=20.0)

        # Far start pose rejected
        q_far = (0.5, 0.0, 1.57, 0.0, -1.57, 0.0)
        traj_far = generate_min_jerk_trajectory(q_far, (0.6, 0.0, 1.57, 0.0, -1.57, 0.0), 1.0)
        d_far = ch.validate_and_prepare_command(YASKAWA_JOINTS, traj_far, now_sec=20.1)
        assert not d_far.accepted
        assert 'start-pose proximity' in d_far.reason

        # Permuted joint names reordered cleanly into canonical order
        permuted_names = tuple(reversed(YASKAWA_JOINTS))
        q_cur_rev = tuple(reversed(q_cur))
        q_end_rev = tuple(reversed((0.15, 0.1, 1.45, 0.0, -1.45, 0.0)))
        traj_rev = generate_min_jerk_trajectory(q_cur_rev, q_end_rev, 1.0, rate_hz=20.0)
        d_perm = ch.validate_and_prepare_command(permuted_names, traj_rev, now_sec=20.2)
        assert d_perm.accepted
        assert d_perm.normalized_points[0].positions == pytest.approx(q_cur)
        assert d_perm.normalized_points[-1].positions == pytest.approx(
            (0.15, 0.1, 1.45, 0.0, -1.45, 0.0)
        )

        # Invalid joint names rejected with INVALID_JOINTS
        d_bad_names = ch.validate_and_prepare_command(
            ('joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'),
            traj_rev,
            now_sec=20.2,
        )
        assert not d_bad_names.accepted
        assert d_bad_names.error_code_name == 'INVALID_JOINTS'

    def test_estop_blocks_enable_and_halts_channel(self) -> None:
        ch = self._make_channel(initial_enabled=True)
        q0 = (0.0, 0.0, 1.57, 0.0, -1.57, 0.0)
        ch.update_joint_state(YASKAWA_JOINTS, q0, timestamp_sec=1.0)
        must_stop = ch.set_estop(True)
        assert must_stop is True
        assert ch.enabled is False

        ok, msg = ch.enable()
        assert not ok
        assert 'E-Stop' in msg

        traj = generate_min_jerk_trajectory(q0, (0.1, 0.0, 1.57, 0.0, -1.57, 0.0), 1.0)
        dec = ch.validate_and_prepare_command(YASKAWA_JOINTS, traj, now_sec=1.1)
        assert not dec.accepted
        assert 'E-Stop' in dec.reason

        # Clearing E-Stop allows re-enabling
        ch.set_estop(False)
        ok_after, _ = ch.enable()
        assert ok_after is True

    def test_stale_joint_state_and_hold_trajectory(self) -> None:
        ch = self._make_channel(initial_enabled=True)
        q0 = (0.0, 0.0, 1.57, 0.0, -1.57, 0.0)
        ch.update_joint_state(YASKAWA_JOINTS, q0, timestamp_sec=1.0)
        traj = generate_min_jerk_trajectory(q0, (0.1, 0.0, 1.57, 0.0, -1.57, 0.0), 1.0)

        # Stale joint state (> 2.0s old) rejected
        dec_stale = ch.validate_and_prepare_command(YASKAWA_JOINTS, traj, now_sec=5.0)
        assert not dec_stale.accepted
        assert 'stale' in dec_stale.reason

        # Hold trajectory preserves current pose with zero velocities
        hold = ch.build_hold_trajectory(duration_sec=0.1, rate_hz=50.0)
        assert len(hold) >= 2
        assert all(pt.positions == q0 and pt.velocities == (0.0,) * 6 for pt in hold)

    def test_reorder_joint_vector_edge_cases(self) -> None:
        reordered = reorder_joint_vector(
            ['b', 'c', 'a'], [2.0, 3.0, 1.0], ['a', 'b', 'c']
        )
        assert reordered == [1.0, 2.0, 3.0]
        with pytest.raises(ValueError, match='missing'):
            reorder_joint_vector(['a', 'b'], [1.0, 2.0], ['a', 'b', 'c'])
        with pytest.raises(ValueError, match='duplicate'):
            reorder_joint_vector(['a', 'a'], [1.0, 2.0], ['a'])
