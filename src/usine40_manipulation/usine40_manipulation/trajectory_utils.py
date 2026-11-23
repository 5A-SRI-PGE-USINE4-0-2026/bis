"""Pure-Python trajectory generation, limit validation, and station config loading.

This module intentionally has ZERO ROS 2 (`rclpy`) dependencies so that unit tests
and offline trajectory verification run deterministically without a ROS graph or
Gazebo simulation server.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any, NamedTuple, Sequence

import yaml

# Exact joint names and SDF limits matching mfja_3rd_floor_gz/robot_joint_command.py
YASKAWA_JOINTS: tuple[str, ...] = (
    'joint_1_s',
    'joint_2_l',
    'joint_3_u',
    'joint_4_r',
    'joint_5_b',
    'joint_6_t',
)

STAUBLI_JOINTS: tuple[str, ...] = (
    'joint_1',
    'joint_2',
    'joint_3',
    'joint_4',
    'joint_5',
    'joint_6',
)

YASKAWA_JOINT_LIMITS: tuple[tuple[float, float], ...] = (
    (-3.14159265359, 3.14159265359),
    (-3.14159265359, 3.14159265359),
    (-0.08726646260, 6.19591884458),
    (-3.14159265359, 3.14159265359),
    (-3.14159265359, 3.14159265359),
    (-3.14159265359, 3.14159265359),
)

STAUBLI_JOINT_LIMITS: tuple[tuple[float, float], ...] = (
    (-3.14159265359, 3.14159265359),
    (-2.22529479629, 2.22529479629),
    (-2.66162710929, 2.66162710929),
    (-4.71238898038, 4.71238898038),
    (-2.11184839491, 2.31256125889),
    (-4.71238898038, 4.71238898038),
)

# MotoROS / URDF velocity limits (rad/s)
YASKAWA_HC10_VELOCITY_LIMITS: tuple[float, ...] = (
    2.26892802759,
    2.26892802759,
    3.14159265359,
    3.14159265359,
    4.36332312999,
    4.36332312999,
)

STAUBLI_TX2_60L_VELOCITY_LIMITS: tuple[float, ...] = (
    7.59218224618,
    6.71951762018,
    8.72664625997,
    17.3664683405,
    18.5875365032,
    25.2201963626,
)

# Peak velocity factor of a 5th-order minimum-jerk polynomial: max(s'(tau)) = 15/8
MIN_JERK_PEAK_VELOCITY_FACTOR: float = 1.875


class TrajectoryPoint(NamedTuple):
    """One sampled trajectory point unpackable as (t, positions, velocities, accelerations)."""

    time_from_start: float
    positions: tuple[float, ...]
    velocities: tuple[float, ...]
    accelerations: tuple[float, ...]


@dataclass(frozen=True)
class ValidationResult:
    """Outcome of a joint or trajectory validation check."""

    valid: bool
    reason: str = ''
    is_stop_command: bool = False


@dataclass(frozen=True)
class GripperConfig:
    """Gripper prismatic endpoints (m) for one manipulation station."""

    open_position_m: float
    close_position_m: float
    actuation_wait_sec: float = 0.4


@dataclass(frozen=True)
class WorkpieceAction:
    """Workpiece twin update triggered at an operation step."""

    command: str
    holder: str = ''
    stage: str = ''
    quality_status: str = ''
    simulated_defect: bool = False
    defect_type: str = ''


@dataclass(frozen=True)
class OperationStep:
    """One atomic step inside a named station manipulation operation."""

    phase: str
    waypoint: str | None = None
    duration_sec: float = 0.0
    gripper: str | None = None
    workpiece: WorkpieceAction | None = None


@dataclass(frozen=True)
class StationConfig:
    """Complete manipulation profile for one robot station."""

    station_id: str
    robot_name: str
    model_name: str
    interlock_field: str
    joint_names: tuple[str, ...]
    joint_limits: tuple[tuple[float, float], ...]
    velocity_limits: tuple[float, ...]
    gripper: GripperConfig
    waypoints: dict[str, tuple[float, ...]]
    operations: dict[str, tuple[OperationStep, ...]]


def resolve_default_config_path(filename: str) -> Path:
    """Locate a YAML configuration file in source tree or installed share directory."""
    source_candidate = Path(__file__).resolve().parents[1] / 'config' / filename
    if source_candidate.is_file():
        return source_candidate

    try:
        from ament_index_python.packages import get_package_share_directory

        share_dir = Path(get_package_share_directory('usine40_manipulation'))
        share_candidate = share_dir / 'config' / filename
        if share_candidate.is_file():
            return share_candidate
    except Exception:
        pass

    raise FileNotFoundError(
        f'Unable to locate configuration file "{filename}" in source or package share directory'
    )


def seconds_to_sec_nanosec(value_sec: float) -> tuple[int, int]:
    """Convert a non-negative float duration in seconds to (sec, nanosec)."""
    if not math.isfinite(value_sec) or value_sec < 0.0:
        raise ValueError(f'duration must be finite and non-negative, got {value_sec!r}')
    sec = int(math.floor(value_sec))
    nanosec = int(round((value_sec - sec) * 1_000_000_000))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    return sec, nanosec


def generate_min_jerk_trajectory(
    q_start: Sequence[float],
    q_end: Sequence[float],
    duration_sec: float,
    rate_hz: float = 50.0,
) -> list[TrajectoryPoint]:
    """Generate a smooth 5th-order minimum-jerk polynomial joint trajectory.

    Boundary conditions:
        q(0) = q_start,   q(T) = q_end
        q'(0) = 0,        q'(T) = 0
        q''(0) = 0,       q''(T) = 0

    Returns a list of `TrajectoryPoint(t, positions, velocities, accelerations)`
    with strictly increasing timestamps from 0.0 to `duration_sec`.
    """
    if len(q_start) != len(q_end):
        raise ValueError(
            f'q_start ({len(q_start)}) and q_end ({len(q_end)}) must have equal length'
        )
    if len(q_start) == 0:
        raise ValueError('trajectory must have at least one joint')
    if not math.isfinite(duration_sec) or duration_sec <= 0.0:
        raise ValueError(f'duration_sec must be finite and > 0, got {duration_sec!r}')
    if not math.isfinite(rate_hz) or rate_hz <= 0.0:
        raise ValueError(f'rate_hz must be finite and > 0, got {rate_hz!r}')

    start = tuple(float(v) for v in q_start)
    end = tuple(float(v) for v in q_end)
    if not all(math.isfinite(v) for v in start + end):
        raise ValueError('q_start and q_end must contain only finite values')

    dof = len(start)
    deltas = tuple(end[i] - start[i] for i in range(dof))
    zeros = (0.0,) * dof

    intervals = max(1, int(round(duration_sec * rate_hz)))
    inv_t = 1.0 / duration_sec
    inv_t2 = inv_t * inv_t

    samples: list[TrajectoryPoint] = []
    for idx in range(intervals + 1):
        if idx == 0:
            samples.append(
                TrajectoryPoint(
                    time_from_start=0.0,
                    positions=start,
                    velocities=zeros,
                    accelerations=zeros,
                )
            )
            continue
        if idx == intervals:
            samples.append(
                TrajectoryPoint(
                    time_from_start=float(duration_sec),
                    positions=end,
                    velocities=zeros,
                    accelerations=zeros,
                )
            )
            continue

        tau = idx / intervals
        tau2 = tau * tau
        tau3 = tau2 * tau
        tau4 = tau3 * tau
        tau5 = tau4 * tau

        s = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5
        ds_dt = (30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4) * inv_t
        d2s_dt2 = (60.0 * tau - 180.0 * tau2 + 120.0 * tau3) * inv_t2

        pos = tuple(start[i] + deltas[i] * s for i in range(dof))
        vel = tuple(deltas[i] * ds_dt for i in range(dof))
        acc = tuple(deltas[i] * d2s_dt2 for i in range(dof))
        samples.append(
            TrajectoryPoint(
                time_from_start=duration_sec * tau,
                positions=pos,
                velocities=vel,
                accelerations=acc,
            )
        )

    return samples


def min_duration_for_velocity_limits(
    q_start: Sequence[float],
    q_end: Sequence[float],
    velocity_limits: Sequence[float],
    *,
    safety_factor: float = 0.90,
    min_duration_sec: float = 0.1,
) -> float:
    """Compute the minimum duration (s) so a quintic segment stays inside velocity limits."""
    if not (len(q_start) == len(q_end) == len(velocity_limits)):
        raise ValueError('q_start, q_end, and velocity_limits must have equal length')
    if not math.isfinite(safety_factor) or not (0.0 < safety_factor <= 1.0):
        raise ValueError('safety_factor must be in (0, 1]')

    required = float(min_duration_sec)
    for qs, qe, vmax in zip(q_start, q_end, velocity_limits, strict=True):
        if not math.isfinite(vmax) or vmax <= 0.0:
            raise ValueError(f'velocity limit must be finite and > 0, got {vmax!r}')
        dq = abs(float(qe) - float(qs))
        if dq > 0.0:
            t_joint = (MIN_JERK_PEAK_VELOCITY_FACTOR * dq) / (safety_factor * float(vmax))
            if t_joint > required:
                required = t_joint
    return required


def reorder_joint_vector(
    source_names: Sequence[str],
    source_values: Sequence[float],
    target_names: Sequence[str],
) -> list[float]:
    """Reorder a joint value vector from `source_names` into `target_names` order."""
    if len(source_names) != len(source_values):
        raise ValueError(
            f'joint names ({len(source_names)}) and values ({len(source_values)}) length mismatch'
        )

    by_name: dict[str, float] = {}
    for name, val in zip(source_names, source_values, strict=True):
        if name in by_name:
            raise ValueError(f'duplicate joint name in message: "{name}"')
        fval = float(val)
        if not math.isfinite(fval):
            raise ValueError(f'non-finite value for joint "{name}": {val!r}')
        by_name[name] = fval

    missing = [name for name in target_names if name not in by_name]
    if missing:
        raise ValueError(f'missing required joint(s): {missing}')

    return [by_name[name] for name in target_names]


def validate_joint_positions(
    positions: Sequence[float],
    joint_limits: Sequence[tuple[float, float]],
    *,
    joint_names: Sequence[str] | None = None,
    tolerance: float = 0.0,
) -> ValidationResult:
    """Validate that a joint vector matches DOF, is finite, and stays within limits."""
    dof = len(joint_limits)
    if len(positions) != dof:
        return ValidationResult(
            valid=False,
            reason=f'expected {dof} joint positions, got {len(positions)}',
        )
    names = (
        tuple(joint_names)
        if joint_names is not None
        else tuple(f'joint_{i}' for i in range(dof))
    )
    for idx, (val, (lo, hi)) in enumerate(zip(positions, joint_limits, strict=True)):
        fval = float(val)
        if not math.isfinite(fval):
            return ValidationResult(
                valid=False,
                reason=f'non-finite position for {names[idx]}: {val!r}',
            )
        if fval < lo - tolerance or fval > hi + tolerance:
            return ValidationResult(
                valid=False,
                reason=(
                    f'position limit violated on {names[idx]}: '
                    f'{fval:.6f} rad outside [{lo:.6f}, {hi:.6f}]'
                ),
            )
    return ValidationResult(valid=True)


def _extract_point(point: Any) -> tuple[float, Sequence[float], Sequence[float]]:
    """Extract (time_from_start_sec, positions, velocities) from TrajectoryPoint or ROS msg."""
    if isinstance(point, TrajectoryPoint):
        return point.time_from_start, point.positions, point.velocities
    if isinstance(point, dict):
        return (
            float(point['time_from_start']),
            point.get('positions', ()),
            point.get('velocities', ()),
        )
    # Supports trajectory_msgs/JointTrajectoryPoint duck typing
    t_raw = getattr(point, 'time_from_start')
    if hasattr(t_raw, 'sec') and hasattr(t_raw, 'nanosec'):
        t_sec = float(t_raw.sec) + float(t_raw.nanosec) * 1e-9
    else:
        t_sec = float(t_raw)
    return t_sec, getattr(point, 'positions', ()), getattr(point, 'velocities', ())


def validate_trajectory_limits(
    points: Sequence[Any],
    joint_limits: Sequence[tuple[float, float]] = YASKAWA_JOINT_LIMITS,
    velocity_limits: Sequence[float] = YASKAWA_HC10_VELOCITY_LIMITS,
    *,
    joint_names: Sequence[str] | None = None,
    require_velocities: bool = True,
    require_strictly_increasing_time: bool = True,
    check_segment_velocities: bool = True,
    current_positions: Sequence[float] | None = None,
    start_position_tolerance: float | None = None,
    position_tolerance: float = 1e-6,
    velocity_tolerance: float = 1e-6,
) -> ValidationResult:
    """Validate a joint trajectory against SDF position limits and MotoROS parity rules.

    MotoROS parity rules enforced:
      - Empty `points` is recognized as a valid immediate STOP command (`is_stop_command=True`).
      - Every point must provide explicit `velocities` when `require_velocities=True`.
      - Timestamps `time_from_start` must be non-negative and strictly increasing.
      - Every joint position must stay inside `[lower, upper]`.
      - Every joint velocity (explicit and implied finite-difference) must stay inside
        `[-velocity_limit, +velocity_limit]`.
      - When `current_positions` and `start_position_tolerance` are supplied, the first
        waypoint must be within `start_position_tolerance` of `current_positions`.
    """
    dof = len(joint_limits)
    if len(velocity_limits) != dof:
        return ValidationResult(
            valid=False,
            reason=(
                f'velocity_limits length ({len(velocity_limits)}) does not match '
                f'joint_limits length ({dof})'
            ),
        )

    if len(points) == 0:
        return ValidationResult(
            valid=True,
            reason='empty trajectory received (MotoROS stop command)',
            is_stop_command=True,
        )

    names = (
        tuple(joint_names)
        if joint_names is not None
        else tuple(f'joint_{i}' for i in range(dof))
    )

    prev_time: float | None = None
    prev_pos: tuple[float, ...] | None = None

    for idx, raw_pt in enumerate(points):
        t_sec, positions, velocities = _extract_point(raw_pt)

        if not math.isfinite(t_sec) or t_sec < 0.0:
            return ValidationResult(
                valid=False,
                reason=f'point[{idx}] has invalid time_from_start={t_sec!r}',
            )

        if require_strictly_increasing_time and prev_time is not None:
            if t_sec <= prev_time:
                return ValidationResult(
                    valid=False,
                    reason=(
                        f'time_from_start is not strictly increasing at point[{idx}]: '
                        f'{t_sec:.6f} <= {prev_time:.6f}'
                    ),
                )

        pos_check = validate_joint_positions(
            positions,
            joint_limits,
            joint_names=names,
            tolerance=position_tolerance,
        )
        if not pos_check.valid:
            return ValidationResult(
                valid=False,
                reason=f'point[{idx}]: {pos_check.reason}',
            )

        cur_pos = tuple(float(v) for v in positions)

        if idx == 0 and current_positions is not None and start_position_tolerance is not None:
            if len(current_positions) != dof:
                return ValidationResult(
                    valid=False,
                    reason=(
                        f'current_positions length ({len(current_positions)}) != dof ({dof})'
                    ),
                )
            for j in range(dof):
                diff = abs(cur_pos[j] - float(current_positions[j]))
                if diff > start_position_tolerance:
                    return ValidationResult(
                        valid=False,
                        reason=(
                            f'start-pose proximity violated on {names[j]}: '
                            f'|{cur_pos[j]:.5f} - {float(current_positions[j]):.5f}| = '
                            f'{diff:.5f} rad > tolerance {start_position_tolerance:.5f} rad'
                        ),
                    )

        if require_velocities:
            if len(velocities) != dof:
                return ValidationResult(
                    valid=False,
                    reason=(
                        f'MotoROS parity violation at point[{idx}]: explicit velocities '
                        f'required for all {dof} joints, got {len(velocities)}'
                    ),
                )
        elif len(velocities) not in (0, dof):
            return ValidationResult(
                valid=False,
                reason=f'point[{idx}] velocities length {len(velocities)} != dof {dof}',
            )

        if len(velocities) == dof:
            for j, (vel, vmax) in enumerate(zip(velocities, velocity_limits, strict=True)):
                fvel = float(vel)
                if not math.isfinite(fvel):
                    return ValidationResult(
                        valid=False,
                        reason=f'point[{idx}] non-finite velocity on {names[j]}: {vel!r}',
                    )
                if abs(fvel) > float(vmax) + velocity_tolerance:
                    return ValidationResult(
                        valid=False,
                        reason=(
                            f'velocity limit exceeded at point[{idx}] on {names[j]}: '
                            f'|{fvel:.5f}| > {float(vmax):.5f} rad/s'
                        ),
                    )

        if check_segment_velocities and prev_pos is not None and prev_time is not None:
            dt = t_sec - prev_time
            if dt > 0.0:
                for j, vmax in enumerate(velocity_limits):
                    avg_vel = abs(cur_pos[j] - prev_pos[j]) / dt
                    if avg_vel > float(vmax) + velocity_tolerance:
                        return ValidationResult(
                            valid=False,
                            reason=(
                                f'segment average velocity exceeded between point[{idx - 1}] '
                                f'and point[{idx}] on {names[j]}: '
                                f'{avg_vel:.5f} > {float(vmax):.5f} rad/s'
                            ),
                        )

        prev_time = t_sec
        prev_pos = cur_pos

    return ValidationResult(valid=True)


def load_station_trajectories(yaml_path: str | Path | None = None) -> dict[str, StationConfig]:
    """Load and parse `config/station_trajectories.yaml` into typed StationConfig objects."""
    path = (
        Path(yaml_path).expanduser()
        if yaml_path is not None and str(yaml_path).strip() != ''
        else resolve_default_config_path('station_trajectories.yaml')
    )
    raw = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(raw, dict) or 'stations' not in raw or not isinstance(raw['stations'], dict):
        raise ValueError(f'{path} must contain a top-level "stations" mapping')

    stations: dict[str, StationConfig] = {}
    for station_id, cfg in raw['stations'].items():
        joint_names = tuple(str(j) for j in cfg['joint_names'])
        joint_limits = tuple((float(lo), float(hi)) for lo, hi in cfg['joint_limits'])
        velocity_limits = tuple(float(v) for v in cfg['velocity_limits'])
        gripper_raw = cfg['gripper']
        gripper = GripperConfig(
            open_position_m=float(gripper_raw['open_position_m']),
            close_position_m=float(gripper_raw['close_position_m']),
            actuation_wait_sec=float(gripper_raw.get('actuation_wait_sec', 0.4)),
        )
        waypoints = {
            str(wp_name): tuple(float(v) for v in coords)
            for wp_name, coords in cfg['waypoints'].items()
        }

        operations: dict[str, tuple[OperationStep, ...]] = {}
        for op_name, step_list in cfg['operations'].items():
            parsed_steps: list[OperationStep] = []
            for step in step_list:
                wp_action = None
                if 'workpiece' in step and step['workpiece'] is not None:
                    w = step['workpiece']
                    wp_action = WorkpieceAction(
                        command=str(w['command']),
                        holder=str(w.get('holder', '')),
                        stage=str(w.get('stage', '')),
                        quality_status=str(w.get('quality_status', '')),
                        simulated_defect=bool(w.get('simulated_defect', False)),
                        defect_type=str(w.get('defect_type', '')),
                    )
                parsed_steps.append(
                    OperationStep(
                        phase=str(step['phase']),
                        waypoint=str(step['waypoint']) if step.get('waypoint') else None,
                        duration_sec=float(step.get('duration_sec', 0.0)),
                        gripper=str(step['gripper']) if step.get('gripper') else None,
                        workpiece=wp_action,
                    )
                )
            operations[str(op_name)] = tuple(parsed_steps)

        stations[str(station_id)] = StationConfig(
            station_id=str(station_id),
            robot_name=str(cfg['robot_name']),
            model_name=str(cfg['model_name']),
            interlock_field=str(cfg.get('interlock_field', '')),
            joint_names=joint_names,
            joint_limits=joint_limits,
            velocity_limits=velocity_limits,
            gripper=gripper,
            waypoints=waypoints,
            operations=operations,
        )

    return stations


def validate_station_config(
    station: StationConfig,
    *,
    rate_hz: float = 50.0,
) -> list[str]:
    """Validate all waypoints and operation transitions for a station.

    Returns a list of error strings (empty list means 100% valid).
    """
    errors: list[str] = []
    dof = len(station.joint_names)
    if len(station.joint_limits) != dof or len(station.velocity_limits) != dof:
        errors.append(f'{station.station_id}: joint metadata length mismatch')
        return errors

    if 'home' not in station.waypoints:
        errors.append(f'{station.station_id}: missing mandatory "home" waypoint')

    for wp_name, coords in station.waypoints.items():
        res = validate_joint_positions(
            coords,
            station.joint_limits,
            joint_names=station.joint_names,
            tolerance=0.0,
        )
        if not res.valid:
            errors.append(f'{station.station_id}.waypoints.{wp_name}: {res.reason}')

    for op_name, steps in station.operations.items():
        if not steps:
            errors.append(f'{station.station_id}.operations.{op_name}: empty step sequence')
            continue

        # Track starting pose for velocity verification across consecutive operation moves.
        if op_name in ('OP2_STAGE_FOR_REWORK', 'OP2_FINAL_UNLOAD') and (
            'clear_camera' in station.waypoints
        ):
            prev_q = station.waypoints['clear_camera']
        else:
            prev_q = station.waypoints.get('home')

        for idx, step in enumerate(steps):
            if step.gripper is not None and step.gripper not in ('open', 'close'):
                errors.append(
                    f'{station.station_id}.{op_name}[{idx}]: invalid gripper action "{step.gripper}"'
                )
            if step.waypoint is not None:
                if step.waypoint not in station.waypoints:
                    errors.append(
                        f'{station.station_id}.{op_name}[{idx}]: unknown waypoint "{step.waypoint}"'
                    )
                    continue
                target_q = station.waypoints[step.waypoint]
                if step.duration_sec <= 0.0:
                    errors.append(
                        f'{station.station_id}.{op_name}[{idx}]: duration_sec must be > 0'
                    )
                    continue
                if prev_q is not None:
                    traj = generate_min_jerk_trajectory(
                        prev_q, target_q, step.duration_sec, rate_hz=rate_hz
                    )
                    check = validate_trajectory_limits(
                        traj,
                        station.joint_limits,
                        station.velocity_limits,
                        joint_names=station.joint_names,
                        require_velocities=True,
                        require_strictly_increasing_time=True,
                    )
                    if not check.valid:
                        errors.append(
                            f'{station.station_id}.{op_name}[{idx}] ({step.phase}): {check.reason}'
                        )
                prev_q = target_q

    return errors
