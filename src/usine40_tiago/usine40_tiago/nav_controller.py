"""Pure-Python navigation, SE(2) odometry transform, corridor planner, and posture validator.

Zero ROS 2 runtime dependencies so SE(2) transforms, collision-free corridor
routing, differential-drive convergence, ISO/TS 15066 speed scaling, and TIAGo
joint-limit safety checks can be unit-tested offline with pytest.
"""

from __future__ import annotations

from dataclasses import dataclass
import heapq
import math
from typing import Any, Mapping, Sequence


DEFAULT_SPAWN_POSE: tuple[float, float, float, float] = (-12.80, -1.20, 0.0, -1.5708)

VALID_MISSIONS: tuple[str, ...] = (
    'PICK_STOCK_DELIVER_POSTE_A',
    'PICK_POSTE_B_DELIVER_EXPEDITION',
    'GO_HOME',
    'GO_WAYPOINT',
)

# Strictly in the collision-free north logistics corridor Y in [-1.95, -1.10].
DEFAULT_WAYPOINTS: dict[str, tuple[float, float, float]] = {
    'home': (-12.80, -1.20, -1.5708),
    'corridor_east': (-9.50, -1.45, 0.0),
    'stock': (-9.00, -1.55, 1.5708),
    'poste_a': (-10.45, -1.85, -1.5708),
    'corridor_center': (-12.80, -1.45, 3.1416),
    'poste_b': (-15.10, -1.85, -1.5708),
    'corridor_west': (-16.10, -1.45, 3.1416),
    'expedition': (-16.60, -1.55, 1.5708),
}

# Undirected collision-free corridor connectivity graph.
# All longitudinal travel flows along the open Y = -1.45 spine so TIAGo never
# cuts diagonally across Stock, Expedition, Poste A, or Poste B tables.
CORRIDOR_SPINE: tuple[str, ...] = (
    'corridor_east',
    'corridor_center',
    'corridor_west',
)

CORRIDOR_GRAPH: dict[str, tuple[str, ...]] = {
    'home': ('corridor_center',),
    'stock': ('corridor_east',),
    'poste_a': ('corridor_east', 'corridor_center'),
    'poste_b': ('corridor_center', 'corridor_west'),
    'expedition': ('corridor_west',),
    'corridor_east': ('stock', 'poste_a', 'corridor_center'),
    'corridor_center': ('home', 'poste_a', 'poste_b', 'corridor_east', 'corridor_west'),
    'corridor_west': ('poste_b', 'expedition', 'corridor_center'),
}

# Mirrors TIAGO_WITH_ARM_JOINTS and TIAGO_WITH_ARM_JOINT_LIMITS from
# mfja_robot_control_config/scripts/robot_joint_command.py.
TIAGO_JOINT_NAMES: tuple[str, ...] = (
    'torso_lift_joint',
    'arm_1_joint',
    'arm_2_joint',
    'arm_3_joint',
    'arm_4_joint',
    'arm_5_joint',
    'arm_6_joint',
    'arm_7_joint',
    'head_1_joint',
    'head_2_joint',
)

TIAGO_JOINT_LIMITS: tuple[tuple[float, float], ...] = (
    (0.0, 0.35),
    (0.0, 2.74889357189),
    (-1.57079632679, 1.0908307825),
    (-3.53429173529, 1.57079632679),
    (-0.3926990817, 2.35619449019),
    (-2.09439510239, 2.09439510239),
    (-1.41371669412, 1.41371669412),
    (-2.09439510239, 2.09439510239),
    (-1.30899693899, 1.30899693899),
    (-1.0471975512, 0.7853981634),
)

DEFAULT_POSTURES: dict[str, tuple[float, ...]] = {
    'stow': (0.08, 0.20, -1.30, -0.20, 1.90, -1.50, 1.30, 0.00, 0.00, -0.15),
    'carry': (0.18, 1.35, -0.45, -1.20, 1.65, -0.60, 0.50, 0.00, 0.00, -0.25),
    'reach_table': (0.24, 1.55, 0.25, -1.50, 0.75, -0.40, 0.35, 0.00, 0.00, -0.55),
}


@dataclass(frozen=True)
class DiffDriveParams:
    """Gains and tolerances for TIAGo differential-drive waypoint tracking."""

    max_linear_vel: float = 0.45
    max_angular_vel: float = 0.90
    min_linear_vel: float = 0.06
    min_angular_vel: float = 0.10
    k_linear: float = 0.85
    k_angular: float = 1.80
    k_yaw: float = 1.60
    pos_tol: float = 0.08
    yaw_tol: float = 0.10
    heading_align_threshold_rad: float = 0.40

    @classmethod
    def from_any(cls, params: DiffDriveParams | Mapping[str, Any] | None) -> DiffDriveParams:
        """Normalize a dataclass, dict, or None into ``DiffDriveParams``."""
        if params is None:
            return cls()
        if isinstance(params, cls):
            return params
        if isinstance(params, Mapping):
            defaults = cls()
            return cls(
                max_linear_vel=float(params.get('max_linear_vel', defaults.max_linear_vel)),
                max_angular_vel=float(params.get('max_angular_vel', defaults.max_angular_vel)),
                min_linear_vel=float(params.get('min_linear_vel', defaults.min_linear_vel)),
                min_angular_vel=float(params.get('min_angular_vel', defaults.min_angular_vel)),
                k_linear=float(params.get('k_linear', defaults.k_linear)),
                k_angular=float(params.get('k_angular', defaults.k_angular)),
                k_yaw=float(params.get('k_yaw', defaults.k_yaw)),
                pos_tol=float(params.get('pos_tol', defaults.pos_tol)),
                yaw_tol=float(params.get('yaw_tol', defaults.yaw_tol)),
                heading_align_threshold_rad=float(
                    params.get(
                        'heading_align_threshold_rad',
                        defaults.heading_align_threshold_rad,
                    )
                ),
            )
        raise TypeError(f'Unsupported params type: {type(params).__name__}')


def wrap_angle(angle: float) -> float:
    """Wrap an angle in radians to ``[-pi, pi)``."""
    wrapped = (float(angle) + math.pi) % (2.0 * math.pi) - math.pi
    return wrapped


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw (rad) from an ``(x, y, z, w)`` quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return wrap_angle(math.atan2(siny_cosp, cosy_cosp))


def yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    """Convert planar yaw (rad) into an ``(x, y, z, w)`` quaternion."""
    half = 0.5 * float(yaw)
    return (0.0, 0.0, math.sin(half), math.cos(half))


def odom_to_world(
    spawn_x: float,
    spawn_y: float,
    spawn_yaw: float,
    odom_x: float,
    odom_y: float,
    odom_yaw: float,
) -> tuple[float, float, float]:
    """Exact 2D SE(2) rigid transform from TIAGo odometry frame to world frame.

    ``T_world_robot = T_world_spawn * T_spawn_robot``
    """
    c = math.cos(float(spawn_yaw))
    s = math.sin(float(spawn_yaw))
    ox = float(odom_x)
    oy = float(odom_y)
    wx = float(spawn_x) + c * ox - s * oy
    wy = float(spawn_y) + s * ox + c * oy
    wyaw = wrap_angle(float(spawn_yaw) + float(odom_yaw))
    return (wx, wy, wyaw)


def find_nearest_waypoint(
    x: float,
    y: float,
    waypoints: Mapping[str, Sequence[float]],
    *,
    candidates: Sequence[str] | None = None,
) -> tuple[str, float]:
    """Return ``(waypoint_name, distance_m)`` closest to ``(x, y)``."""
    names = list(candidates) if candidates is not None else list(waypoints.keys())
    if not names:
        raise ValueError('waypoints mapping cannot be empty.')
    best_name = ''
    best_dist = float('inf')
    for name in names:
        if name not in waypoints:
            continue
        wp = waypoints[name]
        dist = math.hypot(float(x) - float(wp[0]), float(y) - float(wp[1]))
        if dist < best_dist:
            best_dist = dist
            best_name = name
    if not best_name:
        raise ValueError('No matching candidate waypoints found.')
    return (best_name, best_dist)


def _build_corridor_adjacency(
    waypoints: Mapping[str, Sequence[float]],
) -> dict[str, set[str]]:
    """Build undirected adjacency map restricted to available waypoints."""
    adj: dict[str, set[str]] = {name: set() for name in waypoints}
    for src, neighbors in CORRIDOR_GRAPH.items():
        if src not in adj:
            continue
        for dst in neighbors:
            if dst in adj:
                adj[src].add(dst)
                adj[dst].add(src)

    # Connect any extra custom waypoints safely to the nearest corridor spine node.
    available_spine = [s for s in CORRIDOR_SPINE if s in adj]
    for name, coords in waypoints.items():
        if not adj[name] and available_spine:
            nearest_spine, _ = find_nearest_waypoint(
                coords[0], coords[1], waypoints, candidates=available_spine
            )
            adj[name].add(nearest_spine)
            adj[nearest_spine].add(name)
    return adj


def compute_corridor_path(
    start_wp: str | Sequence[float],
    goal_wp: str,
    waypoints: Mapping[str, Sequence[float]] = DEFAULT_WAYPOINTS,
) -> list[str]:
    """Compute a collision-free north-corridor waypoint sequence from start to goal.

    Args:
        start_wp: Starting named waypoint (e.g. ``'home'``) or current world
            ``(x, y)`` coordinates.
        goal_wp: Destination named waypoint in ``waypoints``.
        waypoints: Mapping of waypoint name to ``(x, y, yaw)``.

    Returns:
        Ordered list of waypoint names ending at ``goal_wp``. Intermediate
        nodes ensure TIAGo travels along the open north corridor spine without
        cutting diagonally across tables.
    """
    goal_name = str(goal_wp or '').strip()
    if goal_name not in waypoints:
        raise ValueError(
            f'Unknown goal waypoint {goal_wp!r}. Available: {sorted(waypoints.keys())}.'
        )

    include_start = False
    if isinstance(start_wp, str):
        start_name = start_wp.strip()
        if start_name not in waypoints:
            raise ValueError(
                f'Unknown start waypoint {start_wp!r}. Available: {sorted(waypoints.keys())}.'
            )
    else:
        if len(start_wp) < 2:
            raise ValueError('Coordinate start_wp must have at least (x, y).')
        sx, sy = float(start_wp[0]), float(start_wp[1])
        nearest_name, nearest_dist = find_nearest_waypoint(sx, sy, waypoints)
        if nearest_dist <= 0.30:
            start_name = nearest_name
            include_start = False
        else:
            available_spine = [s for s in CORRIDOR_SPINE if s in waypoints]
            if available_spine:
                start_name, _ = find_nearest_waypoint(
                    sx, sy, waypoints, candidates=available_spine
                )
            else:
                start_name = nearest_name
            include_start = True

    if start_name == goal_name:
        return [goal_name]

    adj = _build_corridor_adjacency(waypoints)

    # Dijkstra weighted by Euclidean distance between corridor nodes.
    dist_map: dict[str, float] = {start_name: 0.0}
    prev_map: dict[str, str] = {}
    heap: list[tuple[float, str]] = [(0.0, start_name)]

    while heap:
        cur_cost, node = heapq.heappop(heap)
        if node == goal_name:
            break
        if cur_cost > dist_map.get(node, float('inf')):
            continue
        nx, ny = float(waypoints[node][0]), float(waypoints[node][1])
        for nxt in sorted(adj.get(node, ())):
            wx, wy = float(waypoints[nxt][0]), float(waypoints[nxt][1])
            step_cost = math.hypot(wx - nx, wy - ny)
            cand = cur_cost + step_cost
            if cand < dist_map.get(nxt, float('inf')):
                dist_map[nxt] = cand
                prev_map[nxt] = node
                heapq.heappush(heap, (cand, nxt))

    if goal_name not in prev_map:
        raise ValueError(
            f'No collision-free corridor path found from {start_name!r} to {goal_name!r}.'
        )

    path: list[str] = []
    cur = goal_name
    while cur != start_name:
        path.append(cur)
        cur = prev_map[cur]
    if include_start:
        path.append(start_name)
    path.reverse()
    return path


def compute_diff_drive_cmd(
    cur_x: float,
    cur_y: float,
    cur_yaw: float,
    target_x: float,
    target_y: float,
    target_yaw: float,
    speed_scale: float = 1.0,
    params: DiffDriveParams | Mapping[str, Any] | None = None,
    *,
    align_final_yaw: bool = True,
) -> tuple[float, float, bool]:
    """Compute smooth rotate-then-drive-then-align diff-drive velocity commands.

    Applies strict ISO/TS 15066 speed & separation scaling: ``speed_scale == 0.0``
    immediately outputs ``(0.0, 0.0, False)`` (protective stop).

    Returns:
        Tuple ``(v_lin_mps, v_ang_radps, reached)``.
    """
    cfg = DiffDriveParams.from_any(params)

    # Fail-closed ISO/TS 15066 speed scale handling.
    raw_scale = float(speed_scale)
    if not math.isfinite(raw_scale) or raw_scale <= 1e-6:
        return (0.0, 0.0, False)
    scale = min(1.0, raw_scale)

    dx = float(target_x) - float(cur_x)
    dy = float(target_y) - float(cur_y)
    dist = math.hypot(dx, dy)

    # Phase 3: Position reached -> align final docking yaw if required.
    if dist <= cfg.pos_tol:
        if not align_final_yaw:
            return (0.0, 0.0, True)
        yaw_err = wrap_angle(float(target_yaw) - float(cur_yaw))
        if abs(yaw_err) <= cfg.yaw_tol:
            return (0.0, 0.0, True)
        v_ang_raw = max(-cfg.max_angular_vel, min(cfg.max_angular_vel, cfg.k_yaw * yaw_err))
        if abs(v_ang_raw) < cfg.min_angular_vel:
            v_ang_raw = math.copysign(cfg.min_angular_vel, yaw_err)
        return (0.0, v_ang_raw * scale, False)

    # Heading toward waypoint.
    desired_heading = math.atan2(dy, dx)
    heading_err = wrap_angle(desired_heading - float(cur_yaw))

    # Phase 1: Rotate cleanly in place when facing far from waypoint heading.
    if abs(heading_err) > cfg.heading_align_threshold_rad:
        v_ang_raw = max(
            -cfg.max_angular_vel,
            min(cfg.max_angular_vel, cfg.k_angular * heading_err),
        )
        if abs(v_ang_raw) < cfg.min_angular_vel:
            v_ang_raw = math.copysign(cfg.min_angular_vel, heading_err)
        return (0.0, v_ang_raw * scale, False)

    # Phase 2: Drive smoothly forward with cosine heading attenuation and steering.
    v_lin_raw = min(cfg.max_linear_vel, cfg.k_linear * dist)
    v_lin_raw *= max(0.25, math.cos(heading_err))
    if v_lin_raw < cfg.min_linear_vel:
        v_lin_raw = min(cfg.max_linear_vel, cfg.min_linear_vel)

    v_ang_raw = max(
        -cfg.max_angular_vel,
        min(cfg.max_angular_vel, cfg.k_angular * heading_err),
    )

    return (v_lin_raw * scale, v_ang_raw * scale, False)


def validate_tiago_posture(positions: Sequence[float]) -> tuple[float, ...]:
    """Validate a 10-DOF TIAGo arm/torso/head posture against SDF joint limits."""
    expected = len(TIAGO_JOINT_NAMES)
    if len(positions) != expected:
        raise ValueError(
            f'TIAGo posture must have {expected} values matching {list(TIAGO_JOINT_NAMES)}, '
            f'got {len(positions)}.'
        )
    validated: list[float] = []
    for name, val_raw, (low, high) in zip(
        TIAGO_JOINT_NAMES, positions, TIAGO_JOINT_LIMITS, strict=True
    ):
        val = float(val_raw)
        if not math.isfinite(val):
            raise ValueError(f'Joint {name} target must be finite, got {val_raw!r}.')
        if val < low or val > high:
            raise ValueError(
                f'Joint {name} value {val:.6f} outside allowed limit [{low:.6f}, {high:.6f}].'
            )
        validated.append(val)
    return tuple(validated)


def validate_mission(mission: str) -> str:
    """Validate and normalize a TiagoTransport mission identifier."""
    normalized = str(mission or '').strip().upper()
    if normalized not in VALID_MISSIONS:
        raise ValueError(
            f'Unsupported TIAGo mission {mission!r}. '
            f'Valid missions: {", ".join(VALID_MISSIONS)}.'
        )
    return normalized
