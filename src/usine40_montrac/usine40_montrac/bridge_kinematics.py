"""Pure-Python intra-bloc shuttle kinematics, route planning, and safety gating for Montrac.

Bloc A (Left rail) and Bloc B (Right rail) are physically disconnected loops in Room 315:
Montrac NEVER transports workpieces between Bloc A and Bloc B (TIAGo is the exclusive
inter-bloc transporter). Zero ROS 2 runtime dependencies so all slot geometry, intra-bloc
route planning, inter-bloc rejection, and fail-closed safety vetoes can be unit-tested
offline with pytest.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import re
from typing import Mapping, Sequence


VALID_ROUTES: tuple[str, ...] = (
    'POSTE_A_TO_KUKA',
    'KUKA_TO_POSTE_A',
    'ZONE_A_BLUE_TO_GREEN',
    'ZONE_A_GREEN_TO_BLUE',
    'POSTE_B_TO_STAUBLI',
    'STAUBLI_TO_POSTE_B',
    'ZONE_B_BLUE_TO_GREEN',
    'ZONE_B_GREEN_TO_BLUE',
    'RETURN_HOME_LEFT',
    'RETURN_HOME_RIGHT',
    'RETURN_HOME',
)

FORBIDDEN_INTERBLOC_PATTERNS: tuple[re.Pattern[str], ...] = (
    re.compile(r'(?:POSTE|BLOC|BLOCK|ZONE|RAIL|LEFT)_?A.*(?:POSTE|BLOC|BLOCK|ZONE|RAIL|RIGHT)_?B'),
    re.compile(r'(?:POSTE|BLOC|BLOCK|ZONE|RAIL|RIGHT)_?B.*(?:POSTE|BLOC|BLOCK|ZONE|RAIL|LEFT)_?A'),
    re.compile(r'LEFT.*TO.*RIGHT|RIGHT.*TO.*LEFT|BRIDGE|INTER_?CELL|INTER_?BLOC|INTER_?ZONE'),
)

# Calibrated intra-bloc slot coordinates (x, y, z) from mfja_3rd_floor_gz rail_devices_{left,right}.yaml.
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
class RouteStep:
    """Single atomic intra-bloc shuttle move in a Montrac conveyance route plan.

    Attributes:
        step_type: Always ``'shuttle_move'`` (no inter-bloc bridge exists).
        rail: Strictly ``'left'`` (Bloc A) or ``'right'`` (Bloc B).
        target_slot: Target slot name (``'slot_1'``..``'slot_4'``).
        segment_label: Human-readable segment label published in action feedback.
        attach_holder: Workpiece holder to ATTACH before starting the step
            (empty string skips workpiece attachment).
        attach_stage: Workpiece lifecycle stage to set on pre-step ATTACH.
        complete_holder: Optional holder to update on step completion.
        complete_stage: Optional workpiece stage to set on step completion.
    """

    step_type: str
    rail: str
    target_slot: str
    segment_label: str
    attach_holder: str = ''
    attach_stage: str = ''
    complete_holder: str = ''
    complete_stage: str = ''


@dataclass(frozen=True)
class RoutePlan:
    """Validated intra-bloc plan for one ConveyPart route."""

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
    """Evaluate a symmetric trapezoidal (or triangular) 1D motion profile."""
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


def is_interbloc_route(route: str) -> bool:
    """Return True if ``route`` attempts forbidden inter-bloc A <-> B conveyance."""
    normalized = str(route or '').strip().upper()
    if not normalized:
        return False
    return any(pat.search(normalized) for pat in FORBIDDEN_INTERBLOC_PATTERNS)


def validate_route(route: str) -> str:
    """Validate and normalize an intra-bloc Montrac route identifier."""
    normalized = str(route or '').strip().upper()
    if is_interbloc_route(normalized):
        raise ValueError(
            f'Forbidden inter-bloc Montrac route {route!r}: Bloc A and Bloc B Montrac '
            f'loops are physically separated; TIAGo must connect Bloc A and Bloc B.'
        )
    if normalized not in VALID_ROUTES:
        raise ValueError(
            f'Unsupported Montrac route {route!r}. '
            f'Valid intra-bloc routes: {", ".join(VALID_ROUTES)}.'
        )
    return normalized


def plan_montrac_route(
    route: str,
    *,
    left_current_slot: str = '',
    right_current_slot: str = '',
    part_id: str = '',
    left_shuttle_holder: str = 'left_shuttle_1',
    right_shuttle_holder: str = 'right_shuttle_1',
) -> RoutePlan:
    """Build the validated intra-bloc sequence of shuttle steps for ``route``.

    Montrac routes are strictly local to either Bloc A (``'left'`` rail) or
    Bloc B (``'right'`` rail). No route may transfer a workpiece between Bloc A
    and Bloc B.
    """
    canonical_route = validate_route(route)
    has_part = bool(str(part_id or '').strip())
    left_slot_id = normalize_slot_id(left_current_slot) if left_current_slot else ''
    right_slot_id = normalize_slot_id(right_current_slot) if right_current_slot else ''

    # Intra-Bloc A (Left rail only)
    if canonical_route == 'POSTE_A_TO_KUKA':
        return RoutePlan(
            route=canonical_route,
            steps=(
                RouteStep(
                    step_type='shuttle_move',
                    rail='left',
                    target_slot='slot_3',
                    segment_label='LEFT_POSTE_A_TO_KUKA',
                    attach_holder=left_shuttle_holder if has_part else '',
                    attach_stage='CONVEYING_LEFT' if has_part else '',
                    complete_holder=left_shuttle_holder if has_part else '',
                    complete_stage='AT_KUKA_SLOT' if has_part else '',
                ),
            ),
            required_rails=('left',),
        )

    if canonical_route == 'KUKA_TO_POSTE_A':
        return RoutePlan(
            route=canonical_route,
            steps=(
                RouteStep(
                    step_type='shuttle_move',
                    rail='left',
                    target_slot='slot_1',
                    segment_label='LEFT_KUKA_TO_POSTE_A',
                    attach_holder=left_shuttle_holder if has_part else '',
                    attach_stage='CONVEYING_LEFT' if has_part else '',
                    complete_holder=left_shuttle_holder if has_part else '',
                    complete_stage='AT_POSTE_A_SLOT' if has_part else '',
                ),
            ),
            required_rails=('left',),
        )

    if canonical_route == 'ZONE_A_BLUE_TO_GREEN':
        return RoutePlan(
            route=canonical_route,
            steps=(
                RouteStep(
                    step_type='shuttle_move',
                    rail='left',
                    target_slot='slot_2',
                    segment_label='LEFT_ZONE_A_BLUE_TO_GREEN',
                    attach_holder=left_shuttle_holder if has_part else '',
                    attach_stage='CONVEYING_LEFT' if has_part else '',
                    complete_holder=left_shuttle_holder if has_part else '',
                    complete_stage='AT_ZONE_A_GREEN_SLOT' if has_part else '',
                ),
            ),
            required_rails=('left',),
        )

    if canonical_route == 'ZONE_A_GREEN_TO_BLUE':
        return RoutePlan(
            route=canonical_route,
            steps=(
                RouteStep(
                    step_type='shuttle_move',
                    rail='left',
                    target_slot='slot_1',
                    segment_label='LEFT_ZONE_A_GREEN_TO_BLUE',
                    attach_holder=left_shuttle_holder if has_part else '',
                    attach_stage='CONVEYING_LEFT' if has_part else '',
                    complete_holder=left_shuttle_holder if has_part else '',
                    complete_stage='AT_POSTE_A_SLOT' if has_part else '',
                ),
            ),
            required_rails=('left',),
        )

    # Intra-Bloc B (Right rail only)
    if canonical_route == 'POSTE_B_TO_STAUBLI':
        return RoutePlan(
            route=canonical_route,
            steps=(
                RouteStep(
                    step_type='shuttle_move',
                    rail='right',
                    target_slot='slot_3',
                    segment_label='RIGHT_POSTE_B_TO_STAUBLI',
                    attach_holder=right_shuttle_holder if has_part else '',
                    attach_stage='CONVEYING_TO_REWORK' if has_part else '',
                    complete_holder=right_shuttle_holder if has_part else '',
                    complete_stage='AT_STAUBLI_SLOT' if has_part else '',
                ),
            ),
            required_rails=('right',),
        )

    if canonical_route == 'STAUBLI_TO_POSTE_B':
        return RoutePlan(
            route=canonical_route,
            steps=(
                RouteStep(
                    step_type='shuttle_move',
                    rail='right',
                    target_slot='slot_1',
                    segment_label='RIGHT_STAUBLI_TO_POSTE_B',
                    attach_holder=right_shuttle_holder if has_part else '',
                    attach_stage='CONVEYING_FROM_REWORK' if has_part else '',
                    complete_holder=right_shuttle_holder if has_part else '',
                    complete_stage='AT_POSTE_B_SLOT' if has_part else '',
                ),
            ),
            required_rails=('right',),
        )

    if canonical_route == 'ZONE_B_BLUE_TO_GREEN':
        return RoutePlan(
            route=canonical_route,
            steps=(
                RouteStep(
                    step_type='shuttle_move',
                    rail='right',
                    target_slot='slot_2',
                    segment_label='RIGHT_ZONE_B_BLUE_TO_GREEN',
                    attach_holder=right_shuttle_holder if has_part else '',
                    attach_stage='CONVEYING_RIGHT' if has_part else '',
                    complete_holder=right_shuttle_holder if has_part else '',
                    complete_stage='AT_ZONE_B_GREEN_SLOT' if has_part else '',
                ),
            ),
            required_rails=('right',),
        )

    if canonical_route == 'ZONE_B_GREEN_TO_BLUE':
        return RoutePlan(
            route=canonical_route,
            steps=(
                RouteStep(
                    step_type='shuttle_move',
                    rail='right',
                    target_slot='slot_1',
                    segment_label='RIGHT_ZONE_B_GREEN_TO_BLUE',
                    attach_holder=right_shuttle_holder if has_part else '',
                    attach_stage='CONVEYING_RIGHT' if has_part else '',
                    complete_holder=right_shuttle_holder if has_part else '',
                    complete_stage='AT_POSTE_B_SLOT' if has_part else '',
                ),
            ),
            required_rails=('right',),
        )

    # Empty-shuttle homing routes (never carry workpieces)
    if has_part:
        raise ValueError(
            f'Homing route {canonical_route!r} cannot carry workpiece {part_id!r}; '
            f'use an explicit intra-bloc route or TIAGo for inter-bloc transport.'
        )

    if canonical_route == 'RETURN_HOME_LEFT':
        steps_left: list[RouteStep] = []
        if left_slot_id != '1':
            steps_left.append(
                RouteStep(
                    step_type='shuttle_move',
                    rail='left',
                    target_slot='slot_1',
                    segment_label='LEFT_RETURN_HOME',
                )
            )
        return RoutePlan(
            route=canonical_route,
            steps=tuple(steps_left),
            required_rails=('left',) if steps_left else (),
        )

    if canonical_route == 'RETURN_HOME_RIGHT':
        steps_right: list[RouteStep] = []
        if right_slot_id != '1':
            steps_right.append(
                RouteStep(
                    step_type='shuttle_move',
                    rail='right',
                    target_slot='slot_1',
                    segment_label='RIGHT_RETURN_HOME',
                )
            )
        return RoutePlan(
            route=canonical_route,
            steps=tuple(steps_right),
            required_rails=('right',) if steps_right else (),
        )

    # RETURN_HOME: independently home off-slot shuttles on their own local loops (zero bridge).
    steps: list[RouteStep] = []
    rails: list[str] = []
    if left_slot_id != '1':
        steps.append(
            RouteStep(
                step_type='shuttle_move',
                rail='left',
                target_slot='slot_1',
                segment_label='LEFT_RETURN_HOME',
            )
        )
        rails.append('left')
    if right_slot_id != '1':
        steps.append(
            RouteStep(
                step_type='shuttle_move',
                rail='right',
                target_slot='slot_1',
                segment_label='RIGHT_RETURN_HOME',
            )
        )
        rails.append('right')
    return RoutePlan(
        route=canonical_route,
        steps=tuple(steps),
        required_rails=tuple(rails),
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
