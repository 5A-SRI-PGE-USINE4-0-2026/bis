"""Pure-Python MotoROS / ros_yaskawa_hc10 parity state machine and config loader.

Separates all MotoROS validation rules (`robot_enable`, `robot_disable`,
`stop_motion`, empty-trajectory cancellation, start-pose proximity, velocity/position
limits, joint reordering, and E-Stop gating) from the ROS 2 node wrapper so every
edge case is unit-tested cleanly with pytest.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Sequence

import yaml

from usine40_manipulation.trajectory_utils import (
    YASKAWA_HC10_VELOCITY_LIMITS,
    YASKAWA_JOINTS,
    YASKAWA_JOINT_LIMITS,
    TrajectoryPoint,
    generate_min_jerk_trajectory,
    reorder_joint_vector,
    resolve_default_config_path,
    validate_trajectory_limits,
)


@dataclass(frozen=True)
class YaskawaRobotMapping:
    """Mapping between a ROS 1 `ros_yaskawa_hc10` namespace and a Gazebo robot."""

    namespace: str
    station_id: str
    model: str
    gz_robot_name: str
    robot_ip: str
    controller: str
    left_robot: bool


@dataclass(frozen=True)
class Ros1BridgeConfig:
    """Loaded configuration from `config/ros1_bridge_mapping.yaml`."""

    auto_enable: bool
    start_position_tolerance_rad: float
    joint_state_stale_sec: float
    trajectory_rate_hz: float
    goal_tolerance_rad: float
    joint_names: tuple[str, ...]
    joint_limits: tuple[tuple[float, float], ...]
    velocity_limits: tuple[float, ...]
    robots: dict[str, YaskawaRobotMapping]
    topics: tuple[dict[str, Any], ...]
    services_2_to_1: tuple[dict[str, Any], ...]
    actions: tuple[dict[str, Any], ...]


@dataclass(frozen=True)
class CommandDecision:
    """Decision returned by `YaskawaMotoRosChannel.validate_and_prepare_command`."""

    accepted: bool
    action: str  # "EXECUTE", "STOP", or "REJECT"
    reason: str
    error_code_name: str = 'SUCCESSFUL'
    normalized_points: tuple[TrajectoryPoint, ...] = ()
    duration_sec: float = 0.0


def load_ros1_bridge_mapping(yaml_path: str | Path | None = None) -> Ros1BridgeConfig:
    """Load `config/ros1_bridge_mapping.yaml` without hardcoding any IPs in code."""
    path = (
        Path(yaml_path).expanduser()
        if yaml_path is not None and str(yaml_path).strip() != ''
        else resolve_default_config_path('ros1_bridge_mapping.yaml')
    )
    raw = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(raw, dict):
        raise ValueError(f'{path} must contain a top-level YAML mapping')

    defaults = raw.get('adapter_defaults', {})
    joint_names = tuple(str(j) for j in defaults.get('joint_names', YASKAWA_JOINTS))
    joint_limits = tuple(
        (float(lo), float(hi))
        for lo, hi in defaults.get('joint_limits', YASKAWA_JOINT_LIMITS)
    )
    velocity_limits = tuple(
        float(v) for v in defaults.get('velocity_limits', YASKAWA_HC10_VELOCITY_LIMITS)
    )

    robots: dict[str, YaskawaRobotMapping] = {}
    for key, rcfg in raw.get('robots', {}).items():
        hw = rcfg.get('real_hardware', {})
        ns = str(rcfg.get('ros1_namespace', f'/{key}')).strip('/')
        robots[ns] = YaskawaRobotMapping(
            namespace=ns,
            station_id=str(rcfg.get('station_id', '')),
            model=str(rcfg.get('model', 'yaskawa_hc10')),
            gz_robot_name=str(rcfg['gz_robot_name']),
            robot_ip=str(hw.get('robot_ip', '')),
            controller=str(hw.get('controller', 'yrc1000')),
            left_robot=bool(hw.get('left_robot', False)),
        )

    return Ros1BridgeConfig(
        auto_enable=bool(defaults.get('auto_enable', False)),
        start_position_tolerance_rad=float(
            defaults.get('start_position_tolerance_rad', 0.05)
        ),
        joint_state_stale_sec=float(defaults.get('joint_state_stale_sec', 2.0)),
        trajectory_rate_hz=float(defaults.get('trajectory_rate_hz', 50.0)),
        goal_tolerance_rad=float(defaults.get('goal_tolerance_rad', 0.03)),
        joint_names=joint_names,
        joint_limits=joint_limits,
        velocity_limits=velocity_limits,
        robots=robots,
        topics=tuple(raw.get('topics', ())),
        services_2_to_1=tuple(raw.get('services_2_to_1', ())),
        actions=tuple(raw.get('actions', ())),
    )


class YaskawaMotoRosChannel:
    """Pure-Python MotoROS parity controller state for one Yaskawa namespace."""

    def __init__(
        self,
        mapping: YaskawaRobotMapping,
        *,
        joint_names: Sequence[str] = YASKAWA_JOINTS,
        joint_limits: Sequence[tuple[float, float]] = YASKAWA_JOINT_LIMITS,
        velocity_limits: Sequence[float] = YASKAWA_HC10_VELOCITY_LIMITS,
        start_position_tolerance_rad: float = 0.05,
        joint_state_stale_sec: float = 2.0,
        initial_enabled: bool = False,
    ) -> None:
        self.mapping = mapping
        self.joint_names = tuple(joint_names)
        self.joint_limits = tuple(joint_limits)
        self.velocity_limits = tuple(velocity_limits)
        self.start_position_tolerance_rad = float(start_position_tolerance_rad)
        self.joint_state_stale_sec = float(joint_state_stale_sec)

        self.enabled: bool = bool(initial_enabled)
        self.in_motion: bool = False
        self.estop_active: bool = False
        self.latest_positions: tuple[float, ...] | None = None
        self.last_joint_state_time: float | None = None
        self.last_motion_stop_count: int = 0

    @property
    def namespace(self) -> str:
        return self.mapping.namespace

    @property
    def gz_robot_name(self) -> str:
        return self.mapping.gz_robot_name

    def set_estop(self, active: bool) -> bool:
        """Update E-Stop latch. Returns True if an active motion must be stopped."""
        self.estop_active = bool(active)
        if self.estop_active:
            was_active = self.enabled or self.in_motion
            self.enabled = False
            self.in_motion = False
            if was_active:
                self.last_motion_stop_count += 1
            return was_active
        return False

    def enable(self) -> tuple[bool, str]:
        """Mirror `/{ns}/robot_enable` (std_srvs/Trigger)."""
        if self.estop_active:
            return (
                False,
                f'/{self.namespace}: cannot enable MotoROS trajectory mode while E-Stop is active.',
            )
        self.enabled = True
        return (
            True,
            f'/{self.namespace}: MotoROS trajectory mode enabled '
            f'(backed by /{self.gz_robot_name}).',
        )

    def disable(self) -> tuple[bool, str]:
        """Mirror `/{ns}/robot_disable` (std_srvs/Trigger)."""
        self.enabled = False
        self.in_motion = False
        self.last_motion_stop_count += 1
        return (
            True,
            f'/{self.namespace}: robot disabled and will NOT accept motion commands.',
        )

    def stop_motion(self) -> tuple[bool, str]:
        """Mirror `/{ns}/stop_motion` (std_srvs/Trigger)."""
        self.in_motion = False
        self.last_motion_stop_count += 1
        return (
            True,
            f'/{self.namespace}: motion stop commanded.',
        )

    def update_joint_state(
        self,
        joint_names: Sequence[str],
        positions: Sequence[float],
        timestamp_sec: float | None = None,
    ) -> tuple[float, ...] | None:
        """Extract canonical 6-DOF Yaskawa arm positions from a JointState message."""
        try:
            ordered = reorder_joint_vector(joint_names, positions, self.joint_names)
        except ValueError:
            return None
        self.latest_positions = tuple(ordered)
        self.last_joint_state_time = timestamp_sec
        return self.latest_positions

    def build_hold_trajectory(
        self,
        duration_sec: float = 0.10,
        rate_hz: float = 50.0,
    ) -> list[TrajectoryPoint]:
        """Build a zero-velocity hold trajectory at the latest known joint pose."""
        if self.latest_positions is None:
            return []
        return generate_min_jerk_trajectory(
            self.latest_positions,
            self.latest_positions,
            duration_sec=duration_sec,
            rate_hz=rate_hz,
        )

    def validate_and_prepare_command(
        self,
        joint_names: Sequence[str],
        points: Sequence[Any],
        *,
        now_sec: float | None = None,
        require_start_pose_match: bool = True,
    ) -> CommandDecision:
        """Validate an incoming `joint_path_command` or `FollowJointTrajectory` goal.

        Enforces MotoROS parity rules:
          1. Empty points -> immediate STOP command (accepted even if disabled).
          2. E-Stop active -> rejected.
          3. `robot_enable` required -> rejected if disabled.
          4. Exact joint set present (reordered to canonical `joint_1_s..joint_6_t`).
          5. Explicit velocities, strictly increasing timestamps, position limits,
             and velocity limits.
          6. Start-pose proximity check against latest `joint_states` (when available).
        """
        if len(points) == 0:
            self.in_motion = False
            self.last_motion_stop_count += 1
            return CommandDecision(
                accepted=True,
                action='STOP',
                reason=f'/{self.namespace}: empty trajectory received, stopping motion.',
                error_code_name='SUCCESSFUL',
            )

        if self.estop_active:
            return CommandDecision(
                accepted=False,
                action='REJECT',
                reason=f'/{self.namespace}: rejected trajectory because E-Stop is active.',
                error_code_name='INVALID_GOAL',
            )

        if not self.enabled:
            return CommandDecision(
                accepted=False,
                action='REJECT',
                reason=(
                    f'/{self.namespace}: MotoROS trajectory mode is disabled. '
                    f'Call /{self.namespace}/robot_enable first.'
                ),
                error_code_name='INVALID_GOAL',
            )

        # Normalize and reorder every trajectory point into canonical Yaskawa joint order.
        dof = len(self.joint_names)
        if len(joint_names) != dof or set(joint_names) != set(self.joint_names):
            return CommandDecision(
                accepted=False,
                action='REJECT',
                reason=(
                    f'/{self.namespace}: invalid joint_names {list(joint_names)}; '
                    f'expected permutation of {list(self.joint_names)}.'
                ),
                error_code_name='INVALID_JOINTS',
            )

        normalized: list[TrajectoryPoint] = []
        for idx, pt in enumerate(points):
            if isinstance(pt, TrajectoryPoint):
                t_sec = pt.time_from_start
                raw_pos = pt.positions
                raw_vel = pt.velocities
                raw_acc = pt.accelerations
            elif isinstance(pt, dict):
                t_sec = float(pt['time_from_start'])
                raw_pos = pt.get('positions', ())
                raw_vel = pt.get('velocities', ())
                raw_acc = pt.get('accelerations', ())
            else:
                t_raw = getattr(pt, 'time_from_start')
                if hasattr(t_raw, 'sec') and hasattr(t_raw, 'nanosec'):
                    t_sec = float(t_raw.sec) + float(t_raw.nanosec) * 1e-9
                else:
                    t_sec = float(t_raw)
                raw_pos = getattr(pt, 'positions', ())
                raw_vel = getattr(pt, 'velocities', ())
                raw_acc = getattr(pt, 'accelerations', ())

            try:
                pos = tuple(reorder_joint_vector(joint_names, raw_pos, self.joint_names))
            except ValueError as exc:
                return CommandDecision(
                    accepted=False,
                    action='REJECT',
                    reason=f'/{self.namespace}: point[{idx}] invalid positions: {exc}',
                    error_code_name='INVALID_GOAL',
                )

            if len(raw_vel) == dof:
                try:
                    vel = tuple(reorder_joint_vector(joint_names, raw_vel, self.joint_names))
                except ValueError as exc:
                    return CommandDecision(
                        accepted=False,
                        action='REJECT',
                        reason=f'/{self.namespace}: point[{idx}] invalid velocities: {exc}',
                        error_code_name='INVALID_GOAL',
                    )
            else:
                vel = tuple(float(v) for v in raw_vel)

            if len(raw_acc) == dof:
                try:
                    acc = tuple(reorder_joint_vector(joint_names, raw_acc, self.joint_names))
                except ValueError:
                    acc = (0.0,) * dof
            else:
                acc = (0.0,) * dof

            normalized.append(
                TrajectoryPoint(
                    time_from_start=t_sec,
                    positions=pos,
                    velocities=vel,
                    accelerations=acc,
                )
            )

        # Check joint state staleness if timestamps are provided.
        current_for_check: tuple[float, ...] | None = None
        if require_start_pose_match and self.latest_positions is not None:
            if (
                now_sec is not None
                and self.last_joint_state_time is not None
                and (now_sec - self.last_joint_state_time) > self.joint_state_stale_sec
            ):
                return CommandDecision(
                    accepted=False,
                    action='REJECT',
                    reason=(
                        f'/{self.namespace}: joint_states stale '
                        f'({now_sec - self.last_joint_state_time:.2f}s > '
                        f'{self.joint_state_stale_sec:.2f}s).'
                    ),
                    error_code_name='INVALID_GOAL',
                )
            current_for_check = self.latest_positions

        validation = validate_trajectory_limits(
            normalized,
            joint_limits=self.joint_limits,
            velocity_limits=self.velocity_limits,
            joint_names=self.joint_names,
            require_velocities=True,
            require_strictly_increasing_time=True,
            check_segment_velocities=True,
            current_positions=current_for_check,
            start_position_tolerance=(
                self.start_position_tolerance_rad if current_for_check is not None else None
            ),
        )
        if not validation.valid:
            return CommandDecision(
                accepted=False,
                action='REJECT',
                reason=f'/{self.namespace}: {validation.reason}',
                error_code_name='INVALID_GOAL',
            )

        self.in_motion = True
        return CommandDecision(
            accepted=True,
            action='EXECUTE',
            reason=f'/{self.namespace}: trajectory validated ({len(normalized)} points).',
            error_code_name='SUCCESSFUL',
            normalized_points=tuple(normalized),
            duration_sec=normalized[-1].time_from_start,
        )
