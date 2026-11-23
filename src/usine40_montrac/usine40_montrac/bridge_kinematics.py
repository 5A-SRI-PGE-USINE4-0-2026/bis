"""Pure-Python kinematics, route planning, and safety gating for Montrac intralogistics.

Zero ROS 2 runtime dependencies so all geometry, trajectory interpolation,
route state-machine transitions, and fail-closed safety vetoes can be unit-tested
offline with pytest.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import re
from typing import Mapping, Sequence


VALID_ROUTES: tuple[str, ...] = (
    'POSTE_A_TO_POSTE_B',
    'POSTE_B_TO_STAUBLI',
    'STAUBLI_TO_POSTE_B',
    'RETURN_HOME',
)

DEFAULT_BRIDGE_START: tuple[float, float, float] = (-11.85, -4.515, 0.8393)
DEFAULT_BRIDGE_END: tuple[float, float, float] = (-13.72, -4.515, 0.8393)

# Calibrated slot coordinates (x, y, z) from INTERFACE_CONTRACT.md and
# mfja_3rd_floor_gz rail_devices_{left,right}.yaml.
DEFAULT_SLOTS: dict[str, dict[str, tuple[float, float, float]]] = {
    'left': {
        'slot_1': (-10.3201, -3.8648, 0.8393),
        'slot_2': (-10.8000, -3.8648, 0.8393),
        'slot_3': (-10.6102, -5.5426, 0.8393),
        'slot_4': (-10.1400, -5.5426, 0.8393),
    },
    'right': {
        'slot_1': (-14.9498, -3.8561, 0.8393),
        'slot_2': (-15.4300, -3.8561, 0.8393),
        'slot_3': (-15.2399, -5.5358, 0.8393),
        'slot_4': (-14.7700, -5.5358, 0.8393),
    },
}

_SLOT_PREFIX_RE = re.compile(r'^(?:slot|start|start_slot)[_-]?')


@dataclass(frozen=True)
class Pose3D:
    """3D position with planar yaw orientation in the world frame."""

    x: float
    y: float
    z: float
    yaw: float = 0.0


@dataclass(frozen=True)
class BridgeTrajectorySample:
    """One time-stamped sample along the inter-cell transfer bridge."""

    time_sec: float
    progress: float
    pose: Pose3D
    velocity_mps: float


@dataclass(frozen=True)
class RouteStep:
    """Single atomic step in a Montrac conveyance route plan.

    Attributes:
        step_type: One of ``'shuttle_move'`` or ``'bridge_transfer'``.
        rail: ``'left'``, ``'right'``, or ``'bridge'``.
        target_slot: Target slot name (e.g., ``'slot_2'``) for ``shuttle_move``,
            empty string for ``bridge_transfer``.
        segment_label: Human-readable segment label published in action feedback.
        attach_holder: Workpiece holder to ATTACH before starting the step
            (empty string skips workpiece attachment).
        attach_stage: Workpiece lifecycle stage to set on pre-step ATTACH.
        complete_holder: Optional holder to update on step completion.
        complete_stage: Optional workpiece stage to set on step completion.
        bridge_reverse: If True, move bridge from ``end`` back to ``start``.
    """

    step_type: str
    rail: str
    target_slot: str
    segment_label: str
    attach_holder: str = ''
    attach_stage: str = ''
    complete_holder: str = ''
    complete_stage: str = ''
    bridge_reverse: bool = False


@dataclass(frozen=True)
class RoutePlan:
    """Validated multi-step plan for one ConveyPart route."""

    route: str
    steps: tuple[RouteStep, ...]
    required_rails: tuple[str, ...]


@dataclass(frozen=True)
class SafetyVetoDecision:
    """Fail-closed authorization decision for starting or continuing motion."""

    allowed: bool
    reason: str


def normalize_slot_id(slot: str) -> str:
    """Normalize slot labels such as ``'slot_1'``, ``'SLOT-1'``, or ``'1'`` to ``'1'``."""
    raw = str(slot or '').strip().lower()
    if not raw:
        return ''
    normalized = _SLOT_PREFIX_RE.sub('', raw)
    if normalized not in {'1', '2', '3', '4'}:
        raise ValueError(
            f'Invalid Montrac slot identifier {slot!r}; expected slot_1..slot_4 or 1..4.'
        )
    return normalized


def format_slot_name(slot: str) -> str:
    """Format any valid slot identifier into canonical ``'slot_N'`` form."""
    slot_id = normalize_slot_id(slot)
    if not slot_id:
        raise ValueError('Slot identifier cannot be empty.')
    return f'slot_{slot_id}'


def clamp_speed(
    requested_mps: float,
    *,
    default_mps: float = 0.45,
    min_mps: float = 0.10,
    max_mps: float = 0.85,
) -> float:
    """Resolve and clamp a requested shuttle speed in m/s."""
    if min_mps <= 0.0 or max_mps < min_mps:
        raise ValueError(
            f'Invalid speed bounds [{min_mps}, {max_mps}]; require 0 < min <= max.'
        )
    val = float(requested_mps)
    if not math.isfinite(val) or val <= 0.0:
        val = float(default_mps)
    return max(min_mps, min(max_mps, val))


def yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    """Convert planar yaw angle (rad) into an ``(x, y, z, w)`` quaternion."""
    half = 0.5 * float(yaw)
    return (0.0, 0.0, math.sin(half), math.cos(half))


def trapezoidal_profile(
    distance: float,
    max_vel: float,
    accel: float,
    t: float,
) -> tuple[float, float, float]:
    """Evaluate a symmetric trapezoidal (or triangular) 1D motion profile.

    Args:
        distance: Total non-negative travel distance (m).
        max_vel: Maximum cruise velocity (m/s, > 0).
        accel: Symmetric acceleration/deceleration magnitude (m/s^2, > 0).
        t: Evaluation time in seconds.

    Returns:
        Tuple ``(position_m, velocity_mps, total_duration_sec)``.
    """
    if not math.isfinite(distance) or distance < 0.0:
        raise ValueError(f'distance must be finite and >= 0, got {distance!r}')
    if not math.isfinite(max_vel) or max_vel <= 0.0:
        raise ValueError(f'max_vel must be finite and > 0, got {max_vel!r}')
    if not math.isfinite(accel) or accel <= 0.0:
        raise ValueError(f'accel must be finite and > 0, got {accel!r}')
    if not math.isfinite(t):
        raise ValueError(f't must be finite, got {t!r}')

    if distance <= 1e-12:
        return (0.0, 0.0, 0.0)

    # Check whether the distance supports a full cruise phase or is triangular.
    d_accel_full = (max_vel * max_vel) / accel
    if distance >= d_accel_full:
        t_accel = max_vel / accel
        v_peak = max_vel
        d_cruise = distance - d_accel_full
        t_cruise = d_cruise / max_vel
    else:
        t_accel = math.sqrt(distance / accel)
        v_peak = accel * t_accel
        t_cruise = 0.0

    total_duration = 2.0 * t_accel + t_cruise

    if t <= 0.0:
        return (0.0, 0.0, total_duration)
    if t >= total_duration:
        return (distance, 0.0, total_duration)

    if t < t_accel:
        pos = 0.5 * accel * t * t
        vel = accel * t
    elif t <= t_accel + t_cruise:
        d_acc = 0.5 * accel * t_accel * t_accel
        pos = d_acc + v_peak * (t - t_accel)
        vel = v_peak
    else:
        t_rem = total_duration - t
        pos = distance - 0.5 * accel * t_rem * t_rem
        vel = accel * t_rem

    return (max(0.0, min(distance, pos)), max(0.0, vel), total_duration)


def interpolate_bridge_pose(
    start: Sequence[float],
    end: Sequence[float],
    progress: float,
    *,
    yaw: float | None = None,
) -> Pose3D:
    """Linearly interpolate the transfer carriage pose between ``start`` and ``end``.

    Args:
        start: 3-element ``(x, y, z)`` start coordinates in meters.
        end: 3-element ``(x, y, z)`` end coordinates in meters.
        progress: Normalized interpolation factor clamped to ``[0.0, 1.0]``.
        yaw: Optional fixed yaw in radians; if omitted, uses travel heading.

    Returns:
        Interpolated ``Pose3D`` in world coordinates.
    """
    if len(start) != 3 or len(end) != 3:
        raise ValueError('start and end must be 3-element (x, y, z) sequences.')
    sx, sy, sz = (float(start[0]), float(start[1]), float(start[2]))
    ex, ey, ez = (float(end[0]), float(end[1]), float(end[2]))
    if not all(math.isfinite(v) for v in (sx, sy, sz, ex, ey, ez, progress)):
        raise ValueError('bridge coordinates and progress must be finite.')

    u = max(0.0, min(1.0, float(progress)))
    dx = ex - sx
    dy = ey - sy
    dz = ez - sz
    heading = float(yaw) if yaw is not None else math.atan2(dy, dx)
    return Pose3D(
        x=sx + u * dx,
        y=sy + u * dy,
        z=sz + u * dz,
        yaw=heading,
    )


def sample_bridge_trajectory(
    start: Sequence[float] = DEFAULT_BRIDGE_START,
    end: Sequence[float] = DEFAULT_BRIDGE_END,
    *,
    speed_mps: float = 0.60,
    accel_mps2: float = 0.80,
    rate_hz: float = 20.0,
    yaw: float | None = None,
) -> list[BridgeTrajectorySample]:
    """Generate smooth trapezoidal time-stamped poses for the transfer bridge."""
    if not math.isfinite(rate_hz) or rate_hz <= 0.0:
        raise ValueError(f'rate_hz must be finite and > 0, got {rate_hz!r}')
    if len(start) != 3 or len(end) != 3:
        raise ValueError('start and end must be 3-element (x, y, z) sequences.')

    sx, sy, sz = (float(start[0]), float(start[1]), float(start[2]))
    ex, ey, ez = (float(end[0]), float(end[1]), float(end[2]))
    distance = math.sqrt((ex - sx) ** 2 + (ey - sy) ** 2 + (ez - sz) ** 2)
    heading = float(yaw) if yaw is not None else math.atan2(ey - sy, ex - sx)

    if distance <= 1e-9:
        pose = Pose3D(x=ex, y=ey, z=ez, yaw=heading)
        return [BridgeTrajectorySample(time_sec=0.0, progress=1.0, pose=pose, velocity_mps=0.0)]

    _, _, total_duration = trapezoidal_profile(distance, speed_mps, accel_mps2, 0.0)
    steps = max(2, int(math.ceil(total_duration * rate_hz)))
    samples: list[BridgeTrajectorySample] = []
    for index in range(steps + 1):
        t = total_duration * index / steps
        s_m, vel, _ = trapezoidal_profile(distance, speed_mps, accel_mps2, t)
        progress = 1.0 if index == steps else max(0.0, min(1.0, s_m / distance))
        pose = interpolate_bridge_pose(
            (sx, sy, sz),
            (ex, ey, ez),
            progress,
            yaw=heading,
        )
        samples.append(
            BridgeTrajectorySample(
                time_sec=t,
                progress=progress,
                pose=pose,
                velocity_mps=vel,
            )
        )
    return samples


def validate_route(route: str) -> str:
    """Validate and normalize a Montrac route identifier."""
    normalized = str(route or '').strip().upper()
    if normalized not in VALID_ROUTES:
        raise ValueError(
            f'Unsupported Montrac route {route!r}. '
            f'Valid routes: {", ".join(VALID_ROUTES)}.'
        )
    return normalized


def plan_montrac_route(
    route: str,
    *,
    left_current_slot: str = '',
    right_current_slot: str = '',
    part_id: str = '',
    left_shuttle_holder: str = 'left_shuttle_1',
    transfer_carriage_holder: str = 'transfer_carriage',
    right_shuttle_holder: str = 'right_shuttle_1',
) -> RoutePlan:
    """Build the validated sequence of rail and transfer-bridge steps for a route.

    Args:
        route: One of ``VALID_ROUTES``.
        left_current_slot: Current detected slot of the left shuttle (optional).
        right_current_slot: Current detected slot of the right shuttle (optional).
        part_id: Workpiece ID being conveyed (empty for empty-shuttle homing).
        left_shuttle_holder: Workpiece twin holder ID for the left shuttle.
        transfer_carriage_holder: Workpiece twin holder ID for the transfer bridge.
        right_shuttle_holder: Workpiece twin holder ID for the right shuttle.

    Returns:
        Immutable ``RoutePlan`` containing ordered ``RouteStep`` actions.
    """
    canonical_route = validate_route(route)
    has_part = bool(str(part_id or '').strip())
    left_slot_id = normalize_slot_id(left_current_slot) if left_current_slot else ''
    right_slot_id = normalize_slot_id(right_current_slot) if right_current_slot else ''

    steps: list[RouteStep] = []

    if canonical_route == 'POSTE_A_TO_POSTE_B':
        # 1. Left shuttle moves from Poste A (slot_1) to Left bridge dock (slot_2).
        steps.append(
            RouteStep(
                step_type='shuttle_move',
                rail='left',
                target_slot='slot_2',
                segment_label='LEFT_POSTE_A_TO_BRIDGE_DOCK',
                attach_holder=left_shuttle_holder if has_part else '',
                attach_stage='CONVEYING_LEFT' if has_part else '',
            )
        )
        # 2. Ensure Right shuttle stages to slot_4 (bridge transfer dock) when
        # currently at slot_1 (or unknown), guaranteeing visible Right-rail motion
        # before carrying the part closed-loop to Poste B (slot_1).
        if right_slot_id != '4':
            steps.append(
                RouteStep(
                    step_type='shuttle_move',
                    rail='right',
                    target_slot='slot_4',
                    segment_label='RIGHT_STAGE_TO_BRIDGE_DOCK',
                )
            )
        # 3. Hand part onto transfer carriage and smoothly traverse the inter-cell bridge.
        steps.append(
            RouteStep(
                step_type='bridge_transfer',
                rail='bridge',
                target_slot='',
                segment_label='INTER_CELL_TRANSFER_BRIDGE',
                attach_holder=transfer_carriage_holder if has_part else '',
                attach_stage='CONVEYING_BRIDGE' if has_part else '',
                bridge_reverse=False,
            )
        )
        # 4. Hand part to Right shuttle and carry closed-loop to Poste B (slot_1).
        steps.append(
            RouteStep(
                step_type='shuttle_move',
                rail='right',
                target_slot='slot_1',
                segment_label='RIGHT_BRIDGE_DOCK_TO_POSTE_B',
                attach_holder=right_shuttle_holder if has_part else '',
                attach_stage='CONVEYING_RIGHT' if has_part else '',
                complete_holder=right_shuttle_holder if has_part else '',
                complete_stage='AT_POSTE_B_SLOT' if has_part else '',
            )
        )
        return RoutePlan(
            route=canonical_route,
            steps=tuple(steps),
            required_rails=('left', 'right'),
        )

    if canonical_route == 'POSTE_B_TO_STAUBLI':
        steps.append(
            RouteStep(
                step_type='shuttle_move',
                rail='right',
                target_slot='slot_3',
                segment_label='RIGHT_POSTE_B_TO_STAUBLI',
                attach_holder=right_shuttle_holder if has_part else '',
                attach_stage='CONVEYING_TO_REWORK' if has_part else '',
                complete_holder=right_shuttle_holder if has_part else '',
                complete_stage='AT_STAUBLI_SLOT' if has_part else '',
            )
        )
        return RoutePlan(
            route=canonical_route,
            steps=tuple(steps),
            required_rails=('right',),
        )

    if canonical_route == 'STAUBLI_TO_POSTE_B':
        steps.append(
            RouteStep(
                step_type='shuttle_move',
                rail='right',
                target_slot='slot_1',
                segment_label='RIGHT_STAUBLI_TO_POSTE_B',
                attach_holder=right_shuttle_holder if has_part else '',
                attach_stage='CONVEYING_FROM_REWORK' if has_part else '',
                complete_holder=right_shuttle_holder if has_part else '',
                complete_stage='AT_POSTE_B_SLOT' if has_part else '',
            )
        )
        return RoutePlan(
            route=canonical_route,
            steps=tuple(steps),
            required_rails=('right',),
        )

    # RETURN_HOME: return both shuttles to slot_1 and park transfer carriage at start.
    if left_slot_id != '1':
        steps.append(
            RouteStep(
                step_type='shuttle_move',
                rail='left',
                target_slot='slot_1',
                segment_label='LEFT_RETURN_HOME',
            )
        )
    if right_slot_id != '1':
        steps.append(
            RouteStep(
                step_type='shuttle_move',
                rail='right',
                target_slot='slot_1',
                segment_label='RIGHT_RETURN_HOME',
            )
        )
    steps.append(
        RouteStep(
            step_type='bridge_transfer',
            rail='bridge',
            target_slot='',
            segment_label='BRIDGE_RETURN_HOME',
            bridge_reverse=True,
        )
    )
    return RoutePlan(
        route=canonical_route,
        steps=tuple(steps),
        required_rails=('left', 'right'),
    )


def evaluate_safety_gate(
    *,
    estop_active: bool,
    montrac_interlock_clear: bool,
    authorize_granted: bool,
    authorize_reason: str = '',
) -> SafetyVetoDecision:
    """Fail-closed safety gate evaluation for Montrac motion."""
    if estop_active:
        return SafetyVetoDecision(
            allowed=False,
            reason='VETO: Global E-Stop is active.',
        )
    if not montrac_interlock_clear:
        return SafetyVetoDecision(
            allowed=False,
            reason='VETO: Montrac safety interlock is not clear.',
        )
    if not authorize_granted:
        detail = str(authorize_reason or 'Authorization denied by safety supervisor').strip()
        return SafetyVetoDecision(
            allowed=False,
            reason=f'VETO: {detail}',
        )
    return SafetyVetoDecision(allowed=True, reason='Authorized')


def detect_nearest_slot(
    x: float,
    y: float,
    slots: Mapping[str, Sequence[float]],
    *,
    radius_m: float = 0.16,
) -> str:
    """Return canonical slot name (e.g. ``'slot_1'``) if ``(x, y)`` is within ``radius_m``."""
    best_slot = ''
    best_dist = float('inf')
    for slot_name, coords in slots.items():
        if len(coords) < 2:
            continue
        dist = math.hypot(float(x) - float(coords[0]), float(y) - float(coords[1]))
        if dist < best_dist:
            best_dist = dist
            best_slot = slot_name
    if best_slot and best_dist <= radius_m:
        return format_slot_name(best_slot)
    return ''


def is_shuttle_at_slot(
    *,
    state_x: float,
    state_y: float,
    reached_target_slot: str,
    mode: str,
    target_slot: str,
    slot_xyz: Sequence[float] | None = None,
    radius_m: float = 0.14,
    require_stopped: bool = True,
) -> bool:
    """Closed-loop arrival predicate combining controller setpoint and spatial proximity.

    Note: ``room_315_kinematic_shuttle_node`` normalizes ``slot_1`` to ``'1'`` in
    ``ShuttleState.reached_target_slot``; both representations are normalized here.
    """
    target_id = normalize_slot_id(target_slot)
    mode_norm = str(mode or '').strip().upper()
    stopped = mode_norm in {'DISABLED', 'OFF'}

    if require_stopped and not stopped:
        return False

    reached_raw = str(reached_target_slot or '').strip()
    if reached_raw:
        try:
            if normalize_slot_id(reached_raw) == target_id:
                return True
        except ValueError:
            pass

    if slot_xyz is not None and len(slot_xyz) >= 2:
        dist = math.hypot(
            float(state_x) - float(slot_xyz[0]),
            float(state_y) - float(slot_xyz[1]),
        )
        if dist <= radius_m and (stopped or not require_stopped):
            return True

    return False
