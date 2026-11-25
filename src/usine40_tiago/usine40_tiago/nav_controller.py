"""Pure-Python navigation, SE(2)/SE(3) kinematics, 3D wall clearance, and mission planner for TIAGo.

Zero ROS 2 runtime dependencies so SE(2) odometry transforms, collision-free central-bay &
north-corridor routing (with zero redundant detours), 4 mm / 0.005 rad differential-drive
docking with bounded acceleration slew-rate limiting, ISO/TS 15066 speed scaling, 25 Hz
minimum-jerk 10-DOF arm trajectory interpolation, closed-loop /tiago1/joint_states
convergence checks, and exact 3D SE(3) link-vs-wall clearance verification can be unit-tested
offline with pytest.
"""

from __future__ import annotations

from dataclasses import dataclass
import heapq
import math
from typing import Any, Mapping, Sequence


DEFAULT_SPAWN_POSE: tuple[float, float, float, float] = (-12.80, -1.20, 0.0, -1.5708)
DEFAULT_CARRY_OFFSET: tuple[float, float, float] = (0.580, 0.0, 0.920)
GRIPPER_OPEN_POS: float = 0.064
GRIPPER_CLOSE_POS: float = 0.000

VALID_MISSIONS: tuple[str, ...] = (
    'PICK_STOCK_DELIVER_POSTE_A',
    'PICK_POSTE_A_DELIVER_POSTE_B',
    'PICK_POSTE_B_DELIVER_EXPEDITION',
    'GO_HOME',
    'GO_WAYPOINT',
)

MISSION_ALIASES: dict[str, str] = {
    'PICK_BLOC_A_DELIVER_BLOC_B': 'PICK_POSTE_A_DELIVER_POSTE_B',
    'TRANSFER_POSTE_A_TO_POSTE_B': 'PICK_POSTE_A_DELIVER_POSTE_B',
    'TRANSFER_BLOC_A_TO_BLOC_B': 'PICK_POSTE_A_DELIVER_POSTE_B',
    'TIAGO_A_TO_B': 'PICK_POSTE_A_DELIVER_POSTE_B',
    'TIAGO_TRANSIT_A_TO_B': 'PICK_POSTE_A_DELIVER_POSTE_B',
    'TIAGO_TRANSFER_A_TO_B': 'PICK_POSTE_A_DELIVER_POSTE_B',
}

WAYPOINT_ALIASES: dict[str, str] = {
    'bloc_a': 'poste_a',
    'bloc_a_in': 'poste_a',
    'bloc_a_out': 'poste_a_out',
    'poste_a_in': 'poste_a',
    'bloc_b': 'poste_b',
    'bloc_b_in': 'poste_b_in',
    'bloc_b_out': 'poste_b',
    'poste_b_out': 'poste_b',
    'expedition_1': 'expedition',
    'expedition_2': 'expedition_p2',
}

# Calibrated collision-free north-corridor + central-collaborative-bay waypoints [x, y, yaw].
DEFAULT_WAYPOINTS: dict[str, tuple[float, float, float]] = {
    'home': (-12.80, -1.55, -1.5708),
    'stock': (-9.00, -1.60, 1.5708),
    'corridor_east': (-10.45, -1.55, 3.1416),
    'corridor_center': (-12.80, -1.55, -1.5708),
    'bay_center': (-12.80, -3.05, -1.5708),
    'poste_a': (-11.66, -2.98, 0.0000),
    'poste_a_out': (-11.66, -2.98, 0.0000),
    'poste_b': (-13.96, -3.18, 3.1416),
    'poste_b_in': (-13.96, -3.18, 3.1416),
    'corridor_west': (-15.05, -1.55, 3.1416),
    'expedition': (-16.48, -1.60, 1.5708),
    'expedition_p2': (-16.72, -1.60, 1.5708),
}

# Calibrated physical tabletop handoff anchors (world x, y, z_table_top, yaw) at reach_x = +0.580 m.
DEFAULT_HANDOFF_ANCHORS: dict[str, tuple[float, float, float, float]] = {
    'stock': (-9.00, -1.02, 0.7200, 0.0),
    'poste_a_in': (-11.08, -2.98, 0.6324, 0.0),
    'poste_a_out': (-11.08, -2.98, 0.6324, 0.0),
    'poste_b_in': (-14.54, -3.18, 0.6324, 0.0),
    'poste_b_out': (-14.54, -3.18, 0.6324, 0.0),
    'world_expedition': (-16.48, -1.02, 0.7200, 0.0),
    'expedition': (-16.48, -1.02, 0.7200, 0.0),
    'expedition_p2': (-16.72, -1.02, 0.7200, 0.0),
}

# Undirected collision-free corridor + central collaborative bay connectivity graph.
CORRIDOR_SPINE: tuple[str, ...] = (
    'corridor_east',
    'corridor_center',
    'corridor_west',
    'bay_center',
)

CORRIDOR_GRAPH: dict[str, tuple[str, ...]] = {
    'home': ('corridor_center',),
    'stock': ('corridor_east',),
    'corridor_east': ('stock', 'corridor_center'),
    'corridor_center': ('home', 'corridor_east', 'corridor_west', 'bay_center'),
    'bay_center': ('corridor_center', 'poste_a', 'poste_a_out', 'poste_b', 'poste_b_in'),
    'poste_a': ('bay_center',),
    'poste_a_out': ('bay_center',),
    'poste_b': ('bay_center',),
    'poste_b_in': ('bay_center',),
    'corridor_west': ('corridor_center', 'expedition', 'expedition_p2'),
    'expedition': ('corridor_west',),
    'expedition_p2': ('corridor_west',),
}

# Exact 3D axis-aligned bounding boxes (name, cx, cy, cz, sx, sy, sz) of all safety carter walls
# and Room 315 perimeter walls from STL mesh geometry audit (#71).
ROOM315_WALL_BOXES: tuple[tuple[str, float, float, float, float, float, float], ...] = (
    # room315_carter_gauche_1 (Bloc A)
    ('cg_north_wall', -10.4745, -2.3548, 1.2125, 1.2450, 0.0460, 2.4250),
    ('cg_ne_wall', -9.8750, -2.9553, 1.2125, 0.0460, 1.2450, 2.4250),
    ('cg_mid_jog_wall', -9.6030, -3.5555, 1.2125, 0.5900, 0.0460, 2.4250),
    ('cg_east_wall', -9.3412, -4.7282, 1.2125, 0.0664, 2.3900, 2.4250),
    ('cg_se_wall', -9.6576, -5.9005, 1.2125, 0.6953, 0.0460, 2.4250),
    ('cg_south_wall', -10.8351, -6.4546, 1.2125, 1.7504, 0.0463, 2.4250),
    # room315_carter_droit_1 (Bloc B)
    ('cd_north_wall', -15.0125, -2.3520, 1.2125, 1.2450, 0.0460, 2.4250),
    ('cd_nw_wall', -15.6130, -2.9515, 1.2125, 0.0460, 1.2450, 2.4250),
    ('cd_mid_jog_wall', -15.8860, -3.5513, 1.2125, 0.5900, 0.0460, 2.4250),
    ('cd_west_wall', -16.1502, -4.7236, 1.2125, 0.0655, 2.3900, 2.4250),
    ('cd_sw_wall', -15.8354, -5.8964, 1.2125, 0.6951, 0.0460, 2.4250),
    ('cd_south_wall', -14.6581, -6.4524, 1.2125, 1.7505, 0.0463, 2.4250),
    # Room 315 perimeter walls
    ('room315_west_wall', -17.978, -2.730, 1.675, 0.115, 10.580, 3.350),
    ('room315_north_wall', -12.720, 2.508, 1.675, 10.635, 0.118, 3.350),
    ('room315_south_wall', -12.712, -7.717, 1.675, 10.635, 0.608, 3.350),
    ('room315_east_south_wall', -7.460, -4.600, 1.675, 0.130, 6.820, 3.350),
    ('room315_east_north_wall', -7.463, 1.135, 1.675, 0.130, 2.850, 3.350),
    # Yaskawa robot base pedestals (conservative 0.34 x 0.34 x 0.90 m keep-out columns)
    ('yaskawa_hc10dt_1_base', -10.4366, -3.00, 1.07, 0.34, 0.34, 0.90),
    ('yaskawa_hc10_1_base', -15.1622, -3.00, 1.07, 0.34, 0.34, 0.90),
)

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

# Pre-solved 10-DOF sagittal-plane & vertical-torso postures (#71):
# arm_tool_link +X points straight down (0, 0, -1) at reach_x = +0.580 m;
# stow/pre_grasp/reach_high/grasp_*/place_*/carry share arm_1 = 0.7696 so the arm NEVER swings sideways!
DEFAULT_POSTURES: dict[str, tuple[float, ...]] = {
    'stow': (0.3400, 0.7696, 1.0600, -1.3213, 2.3200, 0.9125, -1.2513, -0.8711, 0.00, -0.25),
    'pre_grasp': (0.2800, 0.7696, 0.9281, -1.3213, 1.7841, 0.9125, -1.2513, -0.8711, 0.00, -0.35),
    'reach_high': (0.2800, 0.7696, 0.9281, -1.3213, 1.7841, 0.9125, -1.2513, -0.8711, 0.00, -0.35),
    'grasp_stock_exp': (
        0.1500, 0.7696, 0.9281, -1.3213, 1.7841, 0.9125, -1.2513, -0.8711, 0.00, -0.45
    ),
    'place_stock_exp': (
        0.1560, 0.7696, 0.9281, -1.3213, 1.7841, 0.9125, -1.2513, -0.8711, 0.00, -0.45
    ),
    'grasp_poste_ab': (
        0.0624, 0.7696, 0.9281, -1.3213, 1.7841, 0.9125, -1.2513, -0.8711, 0.00, -0.45
    ),
    'place_poste_ab': (
        0.0685, 0.7696, 0.9281, -1.3213, 1.7841, 0.9125, -1.2513, -0.8711, 0.00, -0.45
    ),
    'carry': (0.3000, 0.7696, 0.9281, -1.3213, 1.7841, 0.9125, -1.2513, -0.8711, 0.00, -0.30),
    'reach_table': (
        0.0624, 0.7696, 0.9281, -1.3213, 1.7841, 0.9125, -1.2513, -0.8711, 0.00, -0.45
    ),
}


@dataclass(frozen=True)
class PostureTrajectoryPoint:
    """Single interpolated 10-DOF sample for TIAGo JointTrajectoryController."""

    time_from_start_sec: float
    positions: tuple[float, ...]
    velocities: tuple[float, ...]


@dataclass(frozen=True)
class MissionStep:
    """Single atomic step in a TIAGo physical mobile manipulation & transport mission."""

    kind: str
    target: str
    phase: str
    progress_start: float
    progress_end: float
    stage: str = ''
    duration_sec: float | None = None


@dataclass(frozen=True)
class DiffDriveParams:
    """Gains, acceleration bounds, and 4 mm / 0.005 rad dock tolerances for TIAGo."""

    max_linear_vel: float = 0.45
    max_angular_vel: float = 0.90
    min_linear_vel: float = 0.012
    min_angular_vel: float = 0.018
    max_linear_accel: float = 0.60
    max_angular_accel: float = 1.60
    k_linear: float = 1.40
    k_angular: float = 2.60
    k_yaw: float = 2.40
    pos_tol: float = 0.08
    yaw_tol: float = 0.10
    dock_pos_tol: float = 0.004
    dock_yaw_tol: float = 0.005
    heading_align_threshold_rad: float = 0.45

    @classmethod
    def from_any(cls, params: DiffDriveParams | Mapping[str, Any] | None) -> DiffDriveParams:
        """Normalize a dataclass, dict, or None into ``DiffDriveParams``."""
        if params is None:
            return cls()
        if isinstance(params, cls):
            return params
        if isinstance(params, Mapping):
            defaults = cls()
            pos_tol_val = float(params.get('pos_tol', defaults.pos_tol))
            yaw_tol_val = float(params.get('yaw_tol', defaults.yaw_tol))
            return cls(
                max_linear_vel=float(params.get('max_linear_vel', defaults.max_linear_vel)),
                max_angular_vel=float(params.get('max_angular_vel', defaults.max_angular_vel)),
                min_linear_vel=float(params.get('min_linear_vel', defaults.min_linear_vel)),
                min_angular_vel=float(params.get('min_angular_vel', defaults.min_angular_vel)),
                max_linear_accel=float(params.get('max_linear_accel', defaults.max_linear_accel)),
                max_angular_accel=float(
                    params.get('max_angular_accel', defaults.max_angular_accel)
                ),
                k_linear=float(params.get('k_linear', defaults.k_linear)),
                k_angular=float(params.get('k_angular', defaults.k_angular)),
                k_yaw=float(params.get('k_yaw', defaults.k_yaw)),
                pos_tol=pos_tol_val,
                yaw_tol=yaw_tol_val,
                dock_pos_tol=float(
                    params.get('dock_pos_tol', min(defaults.dock_pos_tol, pos_tol_val))
                ),
                dock_yaw_tol=float(
                    params.get('dock_yaw_tol', min(defaults.dock_yaw_tol, yaw_tol_val))
                ),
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
    """Exact 2D SE(2) rigid transform from TIAGo odometry frame to world frame."""
    c = math.cos(float(spawn_yaw))
    s = math.sin(float(spawn_yaw))
    ox = float(odom_x)
    oy = float(odom_y)
    wx = float(spawn_x) + c * ox - s * oy
    wy = float(spawn_y) + s * ox + c * oy
    wyaw = wrap_angle(float(spawn_yaw) + float(odom_yaw))
    return (wx, wy, wyaw)


def compute_carried_workpiece_pose(
    robot_x: float,
    robot_y: float,
    robot_z: float,
    robot_yaw: float,
    carry_offset: Sequence[float] = DEFAULT_CARRY_OFFSET,
) -> tuple[float, float, float, float]:
    """Compute nominal world ``(x, y, z, yaw)`` of TIAGo's carry TCP frame for diagnostics."""
    dx = float(carry_offset[0])
    dy = float(carry_offset[1])
    dz = float(carry_offset[2])
    cos_y = math.cos(float(robot_yaw))
    sin_y = math.sin(float(robot_yaw))
    wx = float(robot_x) + dx * cos_y - dy * sin_y
    wy = float(robot_y) + dx * sin_y + dy * cos_y
    wz = float(robot_z) + dz
    return (wx, wy, wz, wrap_angle(float(robot_yaw)))


# ----------------------------------------------------------------------
# Exact 3D SE(3) TIAGo Forward Kinematics & Link-vs-Wall Clearance
# ----------------------------------------------------------------------
def _mat4_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [
        [sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
        for i in range(4)
    ]


def _mat4_pose(
    x: float,
    y: float,
    z: float,
    roll: float = 0.0,
    pitch: float = 0.0,
    yaw: float = 0.0,
) -> list[list[float]]:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y],
        [-sp, cp * sr, cp * cr, z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _mat4_point(m: list[list[float]], px: float, py: float, pz: float) -> tuple[float, float, float]:
    return (
        m[0][0] * px + m[0][1] * py + m[0][2] * pz + m[0][3],
        m[1][0] * px + m[1][1] * py + m[1][2] * pz + m[1][3],
        m[2][0] * px + m[2][1] * py + m[2][2] * pz + m[2][3],
    )


def compute_tiago_arm_fk_world(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    posture: Sequence[float],
    *,
    robot_z: float = 0.0,
    gripper_pos: float = GRIPPER_OPEN_POS,
) -> dict[str, tuple[float, float, float]]:
    """Compute exact world ``(x, y, z)`` positions of all TIAGo links & gripper pads from SDF."""
    q = validate_tiago_posture(posture)
    half_pi = 0.5 * math.pi

    t_base = _mat4_pose(float(robot_x), float(robot_y), float(robot_z), 0.0, 0.0, float(robot_yaw))
    t_torso_fixed = _mat4_mul(t_base, _mat4_pose(-0.062, 0.0, 0.193))
    t_torso_lift = _mat4_mul(t_torso_fixed, _mat4_pose(0.0, 0.0, 0.597 + q[0]))

    t_arm1 = _mat4_mul(
        _mat4_mul(t_torso_lift, _mat4_pose(0.15505, 0.014, -0.151, 0.0, 0.0, -half_pi)),
        _mat4_pose(0.0, 0.0, 0.0, 0.0, 0.0, q[1]),
    )
    t_arm2 = _mat4_mul(
        _mat4_mul(t_arm1, _mat4_pose(0.125, 0.0195, -0.031, half_pi, 0.0, 0.0)),
        _mat4_pose(0.0, 0.0, 0.0, 0.0, 0.0, q[2]),
    )
    t_arm3 = _mat4_mul(
        _mat4_mul(t_arm2, _mat4_pose(0.0895, 0.0, -0.0015, -half_pi, 0.0, half_pi)),
        _mat4_pose(0.0, 0.0, 0.0, 0.0, 0.0, q[3]),
    )
    t_arm4 = _mat4_mul(
        _mat4_mul(t_arm3, _mat4_pose(-0.02, -0.027, -0.222, -half_pi, -half_pi, 0.0)),
        _mat4_pose(0.0, 0.0, 0.0, 0.0, 0.0, q[4]),
    )
    t_arm5 = _mat4_mul(
        _mat4_mul(t_arm4, _mat4_pose(-0.162, 0.02, 0.027, half_pi, -half_pi, -half_pi)),
        _mat4_pose(0.0, 0.0, 0.0, 0.0, 0.0, q[5]),
    )
    t_arm6 = _mat4_mul(
        _mat4_mul(t_arm5, _mat4_pose(0.0, 0.0, 0.15, 0.0, -half_pi, -half_pi)),
        _mat4_pose(0.0, 0.0, 0.0, 0.0, 0.0, q[6]),
    )
    t_arm7 = _mat4_mul(
        _mat4_mul(t_arm6, _mat4_pose(0.0, 0.0, 0.0, half_pi, 0.0, half_pi)),
        _mat4_pose(0.0, 0.0, 0.0, 0.0, 0.0, q[7]),
    )
    t_tool = _mat4_mul(t_arm7, _mat4_pose(0.0, 0.0, 0.046, half_pi, -half_pi, math.pi))

    jaw_y = 0.018 + max(0.0, float(gripper_pos))
    return {
        'base_link': _mat4_point(t_base, 0.0, 0.0, 0.22),
        'torso_fixed_link': _mat4_point(t_torso_fixed, 0.0, 0.0, 0.20),
        'torso_lift_link': _mat4_point(t_torso_lift, 0.0, 0.0, -0.10),
        'arm_1_link': _mat4_point(t_arm1, 0.0, 0.0, 0.0),
        'arm_2_link': _mat4_point(t_arm2, 0.0, 0.0, 0.0),
        'arm_3_link': _mat4_point(t_arm3, 0.0, 0.0, -0.11),
        'arm_4_link': _mat4_point(t_arm4, 0.0, 0.0, 0.0),
        'arm_5_link': _mat4_point(t_arm5, 0.0, 0.0, 0.075),
        'arm_6_link': _mat4_point(t_arm6, 0.0, 0.0, 0.0),
        'arm_7_link': _mat4_point(t_arm7, 0.0, 0.0, 0.02),
        'arm_tool_link': _mat4_point(t_tool, 0.0, 0.0, 0.0),
        'gripper_tcp': _mat4_point(t_tool, 0.105, 0.0, 0.0),
        'gripper_left_finger_link': _mat4_point(t_tool, 0.105, jaw_y, 0.0),
        'gripper_right_finger_link': _mat4_point(t_tool, 0.105, -jaw_y, 0.0),
    }


def _point_to_aabb_distance(
    px: float,
    py: float,
    pz: float,
    cx: float,
    cy: float,
    cz: float,
    sx: float,
    sy: float,
    sz: float,
) -> float:
    dx = max(abs(px - cx) - 0.5 * sx, 0.0)
    dy = max(abs(py - cy) - 0.5 * sy, 0.0)
    dz = max(abs(pz - cz) - 0.5 * sz, 0.0)
    outside = math.sqrt(dx * dx + dy * dy + dz * dz)
    if outside > 0.0:
        return outside
    # Signed penetration depth if point is inside box
    ix = 0.5 * sx - abs(px - cx)
    iy = 0.5 * sy - abs(py - cy)
    iz = 0.5 * sz - abs(pz - cz)
    return -min(ix, iy, iz)


def compute_min_tiago_clearance_m(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    posture: Sequence[float],
    *,
    obstacles: Sequence[tuple[str, float, float, float, float, float, float]] = ROOM315_WALL_BOXES,
    gripper_pos: float = GRIPPER_OPEN_POS,
) -> tuple[float, str, str]:
    """Return ``(min_clearance_m, closest_link, closest_obstacle)`` in 3D world coordinates."""
    fk = compute_tiago_arm_fk_world(
        robot_x, robot_y, robot_yaw, posture, gripper_pos=gripper_pos
    )
    link_radii: tuple[tuple[str, float], ...] = (
        ('base_link', 0.220),
        ('torso_fixed_link', 0.130),
        ('torso_lift_link', 0.130),
        ('arm_1_link', 0.060),
        ('arm_2_link', 0.060),
        ('arm_3_link', 0.055),
        ('arm_4_link', 0.060),
        ('arm_5_link', 0.045),
        ('arm_6_link', 0.040),
        ('arm_7_link', 0.035),
        ('arm_tool_link', 0.044),
        ('gripper_tcp', 0.030),
        ('gripper_left_finger_link', 0.025),
        ('gripper_right_finger_link', 0.025),
    )
    segments = (
        ('arm_1_link', 'arm_2_link', 0.055),
        ('arm_2_link', 'arm_4_link', 0.055),
        ('arm_4_link', 'arm_6_link', 0.045),
        ('arm_6_link', 'gripper_tcp', 0.035),
    )

    samples: list[tuple[str, float, float, float, float]] = [
        (lname, *fk[lname], rad) for lname, rad in link_radii
    ]
    for a_name, b_name, seg_rad in segments:
        ax, ay, az = fk[a_name]
        bx, by, bz = fk[b_name]
        samples.append(
            (f'{a_name}->{b_name}', 0.5 * (ax + bx), 0.5 * (ay + by), 0.5 * (az + bz), seg_rad)
        )

    min_clear = float('inf')
    best_link = ''
    best_obs = ''
    for lname, px, py, pz, rad in samples:
        for oname, cx, cy, cz, sx, sy, sz in obstacles:
            d = _point_to_aabb_distance(px, py, pz, cx, cy, cz, sx, sy, sz) - rad
            if d < min_clear:
                min_clear = d
                best_link = lname
                best_obs = oname
    return (min_clear, best_link, best_obs)


# ----------------------------------------------------------------------
# Waypoint routing, diff-drive docking, and closed-loop joint verification
# ----------------------------------------------------------------------
def resolve_waypoint_name(
    waypoint: str,
    waypoints: Mapping[str, Sequence[float]] = DEFAULT_WAYPOINTS,
) -> str:
    """Resolve a waypoint identifier or alias against ``waypoints``."""
    raw = str(waypoint or '').strip().lower()
    if raw in waypoints:
        return raw
    aliased = WAYPOINT_ALIASES.get(raw, raw)
    if aliased in waypoints:
        return aliased
    raise ValueError(
        f'Unknown waypoint {waypoint!r}. Available: {sorted(waypoints.keys())}.'
    )


def select_expedition_waypoint(
    part_id: str,
    waypoints: Mapping[str, Sequence[float]] = DEFAULT_WAYPOINTS,
) -> str:
    """Select side-by-side Expedition dropoff dock so Part #1 and Part #2 never collide."""
    norm = str(part_id or '').strip().upper()
    if 'expedition_p2' in waypoints and norm.endswith(
        ('P02', 'PART_2', 'PART-2', '_02', '-02', '002')
    ):
        return 'expedition_p2'
    return 'expedition'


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
    """Compute a collision-free north-corridor / central-bay waypoint sequence."""
    raw_goal = str(goal_wp or '').strip()
    if raw_goal in waypoints:
        goal_name = raw_goal
    elif raw_goal.lower() in WAYPOINT_ALIASES and WAYPOINT_ALIASES[raw_goal.lower()] in waypoints:
        goal_name = WAYPOINT_ALIASES[raw_goal.lower()]
    else:
        raise ValueError(
            f'Unknown goal waypoint {goal_wp!r}. Available: {sorted(waypoints.keys())}.'
        )

    include_start = False
    if isinstance(start_wp, str):
        raw_start = start_wp.strip()
        if raw_start in waypoints:
            start_name = raw_start
        elif (
            raw_start.lower() in WAYPOINT_ALIASES
            and WAYPOINT_ALIASES[raw_start.lower()] in waypoints
        ):
            start_name = WAYPOINT_ALIASES[raw_start.lower()]
        else:
            raise ValueError(
                f'Unknown start waypoint {start_wp!r}. Available: {sorted(waypoints.keys())}.'
            )
    else:
        if len(start_wp) < 2:
            raise ValueError('Coordinate start_wp must have at least (x, y).')
        sx, sy = float(start_wp[0]), float(start_wp[1])
        gx, gy = float(waypoints[goal_name][0]), float(waypoints[goal_name][1])
        if math.hypot(sx - gx, sy - gy) <= 0.25:
            return [goal_name]
        nearest_name, nearest_dist = find_nearest_waypoint(sx, sy, waypoints)
        if nearest_dist <= 0.25:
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

    sx0, sy0 = float(waypoints[start_name][0]), float(waypoints[start_name][1])
    gx0, gy0 = float(waypoints[goal_name][0]), float(waypoints[goal_name][1])
    if math.hypot(gx0 - sx0, gy0 - sy0) <= 1e-4:
        return [goal_name]

    adj = _build_corridor_adjacency(waypoints)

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


def slew_limit_cmd_vel(
    target_v_lin: float,
    target_v_ang: float,
    prev_v_lin: float,
    prev_v_ang: float,
    dt: float,
    *,
    max_linear_accel: float = 0.60,
    max_angular_accel: float = 1.60,
) -> tuple[float, float]:
    """Bound base linear and angular acceleration so carried parts experience gentle inertia."""
    dt_pos = max(1e-4, float(dt))
    max_dv_lin = max(0.01, float(max_linear_accel)) * dt_pos
    max_dv_ang = max(0.02, float(max_angular_accel)) * dt_pos

    dv_lin = float(target_v_lin) - float(prev_v_lin)
    if abs(dv_lin) > max_dv_lin:
        v_lin = float(prev_v_lin) + math.copysign(max_dv_lin, dv_lin)
    else:
        v_lin = float(target_v_lin)

    dv_ang = float(target_v_ang) - float(prev_v_ang)
    if abs(dv_ang) > max_dv_ang:
        v_ang = float(prev_v_ang) + math.copysign(max_dv_ang, dv_ang)
    else:
        v_ang = float(target_v_ang)

    return (v_lin, v_ang)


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
    in_final_yaw_align: bool = False,
) -> tuple[float, float, bool]:
    """Compute smooth rotate-then-drive-then-align diff-drive velocity commands."""
    cfg = DiffDriveParams.from_any(params)

    raw_scale = float(speed_scale)
    if not math.isfinite(raw_scale) or raw_scale <= 1e-6:
        return (0.0, 0.0, False)
    scale = min(1.0, raw_scale)

    dx = float(target_x) - float(cur_x)
    dy = float(target_y) - float(cur_y)
    dist = math.hypot(dx, dy)

    eff_pos_tol = cfg.dock_pos_tol if align_final_yaw else cfg.pos_tol
    eff_yaw_tol = cfg.dock_yaw_tol if align_final_yaw else cfg.yaw_tol
    hyst_pos_tol = max(3.0 * eff_pos_tol, 0.014) if in_final_yaw_align else eff_pos_tol

    if dist <= hyst_pos_tol:
        if not align_final_yaw:
            return (0.0, 0.0, True)
        yaw_err = wrap_angle(float(target_yaw) - float(cur_yaw))
        if abs(yaw_err) <= eff_yaw_tol:
            return (0.0, 0.0, True)
        v_ang_brake = math.sqrt(2.0 * max(0.2, 0.65 * cfg.max_angular_accel) * abs(yaw_err))
        v_ang_mag = min(cfg.max_angular_vel, cfg.k_yaw * abs(yaw_err), v_ang_brake)
        v_ang_mag = max(cfg.min_angular_vel, v_ang_mag)
        return (0.0, math.copysign(v_ang_mag, yaw_err) * scale, False)

    desired_heading = math.atan2(dy, dx)
    heading_err = wrap_angle(desired_heading - float(cur_yaw))

    if abs(heading_err) > cfg.heading_align_threshold_rad:
        v_ang_brake = math.sqrt(2.0 * max(0.2, 0.65 * cfg.max_angular_accel) * abs(heading_err))
        v_ang_mag = min(cfg.max_angular_vel, cfg.k_angular * abs(heading_err), v_ang_brake)
        v_ang_mag = max(cfg.min_angular_vel, v_ang_mag)
        return (0.0, math.copysign(v_ang_mag, heading_err) * scale, False)

    if align_final_yaw:
        v_lin_brake = math.sqrt(2.0 * max(0.15, 0.60 * cfg.max_linear_accel) * dist)
        v_lin_raw = min(cfg.max_linear_vel, cfg.k_linear * dist, v_lin_brake)
    else:
        v_lin_raw = min(cfg.max_linear_vel, cfg.k_linear * dist + 0.12)

    v_lin_raw *= max(0.25, math.cos(heading_err))
    if v_lin_raw < cfg.min_linear_vel:
        v_lin_raw = min(cfg.max_linear_vel, cfg.min_linear_vel)

    v_ang_raw = max(
        -cfg.max_angular_vel,
        min(cfg.max_angular_vel, cfg.k_angular * heading_err),
    )

    return (v_lin_raw * scale, v_ang_raw * scale, False)


def clamp_tiago_posture(positions: Sequence[float]) -> tuple[float, ...]:
    """Clamp a 10-DOF TIAGo joint vector into exact SDF joint limits."""
    expected = len(TIAGO_JOINT_NAMES)
    if len(positions) != expected:
        raise ValueError(
            f'TIAGo posture must have {expected} values, got {len(positions)}.'
        )
    clamped: list[float] = []
    for name, val_raw, (low, high) in zip(
        TIAGO_JOINT_NAMES, positions, TIAGO_JOINT_LIMITS, strict=True
    ):
        val = float(val_raw)
        if not math.isfinite(val):
            raise ValueError(f'Joint {name} value must be finite, got {val_raw!r}.')
        clamped.append(min(max(val, low), high))
    return tuple(clamped)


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


def evaluate_posture_convergence(
    actual_positions: Sequence[float],
    target_positions: Sequence[float],
    *,
    prismatic_tol_m: float = 0.012,
    revolute_tol_rad: float = 0.035,
) -> tuple[bool, float, str]:
    """Verify closed-loop /tiago1/joint_states convergence against target posture."""
    expected = len(TIAGO_JOINT_NAMES)
    if len(actual_positions) != expected or len(target_positions) != expected:
        raise ValueError(f'Expected {expected} joint values for convergence check.')
    converged = True
    worst_err = 0.0
    worst_joint = TIAGO_JOINT_NAMES[0]
    for idx, (jname, act, tgt) in enumerate(
        zip(TIAGO_JOINT_NAMES, actual_positions, target_positions, strict=True)
    ):
        err = abs(float(act) - float(tgt))
        tol = float(prismatic_tol_m) if idx == 0 else float(revolute_tol_rad)
        if err > worst_err:
            worst_err = err
            worst_joint = jname
        if err > tol:
            converged = False
    return (converged, worst_err, worst_joint)


def interpolate_posture_trajectory(
    start_positions: Sequence[float],
    target_positions: Sequence[float],
    duration_sec: float,
    *,
    rate_hz: float = 25.0,
) -> list[PostureTrajectoryPoint]:
    """Generate a smooth minimum-jerk multi-point 10-DOF TIAGo JointTrajectory."""
    q_start = clamp_tiago_posture(start_positions)
    q_target = validate_tiago_posture(target_positions)
    dur = max(0.10, float(duration_sec))
    hz = max(5.0, float(rate_hz))

    num_steps = max(2, int(math.ceil(dur * hz)))
    points: list[PostureTrajectoryPoint] = []
    for idx in range(1, num_steps + 1):
        u = idx / num_steps
        t_sec = dur * u
        u2 = u * u
        u3 = u2 * u
        u4 = u3 * u
        u5 = u4 * u
        s = 10.0 * u3 - 15.0 * u4 + 6.0 * u5
        ds_dt = (30.0 * u2 - 60.0 * u3 + 30.0 * u4) / dur

        pos = tuple(
            min(max(a + s * (b - a), lo), hi)
            for a, b, (lo, hi) in zip(q_start, q_target, TIAGO_JOINT_LIMITS, strict=True)
        )
        vel = (
            tuple(0.0 for _ in q_target)
            if idx == num_steps
            else tuple((b - a) * ds_dt for a, b in zip(q_start, q_target, strict=True))
        )
        points.append(
            PostureTrajectoryPoint(
                time_from_start_sec=t_sec,
                positions=pos,
                velocities=vel,
            )
        )
    return points


def validate_mission(mission: str) -> str:
    """Validate and normalize a TiagoTransport mission identifier."""
    normalized = str(mission or '').strip().upper()
    normalized = MISSION_ALIASES.get(normalized, normalized)
    if normalized not in VALID_MISSIONS:
        raise ValueError(
            f'Unsupported TIAGo mission {mission!r}. '
            f'Valid missions: {", ".join(VALID_MISSIONS)}.'
        )
    return normalized


def plan_transport_mission(
    mission: str,
    *,
    waypoint_name: str = '',
    part_id: str = '',
    waypoints: Mapping[str, Sequence[float]] = DEFAULT_WAYPOINTS,
) -> tuple[MissionStep, ...]:
    """Build the validated ordered physical pick/carry/place step sequence for TIAGo."""
    canonical = validate_mission(mission)

    if canonical == 'PICK_STOCK_DELIVER_POSTE_A':
        return (
            MissionStep('posture', 'stow', 'STOWING_FOR_TRANSIT', 0.00, 0.04, duration_sec=0.9),
            MissionStep('gripper', 'open', 'OPENING_GRIPPER_PRE_PICK', 0.04, 0.06, duration_sec=0.25),
            MissionStep('navigate', 'stock', 'DRIVING_TO_STOCK', 0.06, 0.28),
            MissionStep(
                'posture', 'reach_high', 'APPROACHING_ABOVE_STOCK', 0.28, 0.34, duration_sec=1.0
            ),
            MissionStep(
                'posture', 'grasp_stock_exp', 'DESCENDING_AT_STOCK', 0.34, 0.40, duration_sec=0.9
            ),
            MissionStep('gripper', 'close', 'CLAMPING_AT_STOCK', 0.40, 0.44, duration_sec=0.45),
            MissionStep('attach', 'tiago1', 'ATTACHED_AT_STOCK', 0.45, 0.45, stage='IN_TRANSIT_A'),
            MissionStep(
                'posture', 'reach_high', 'LIFTING_FROM_STOCK', 0.45, 0.50, duration_sec=0.9
            ),
            MissionStep(
                'posture', 'carry', 'CARRY_POSTURE_FOR_TRANSIT', 0.50, 0.56, duration_sec=0.8
            ),
            MissionStep('navigate', 'poste_a', 'DRIVING_TO_POSTE_A', 0.56, 0.78),
            MissionStep(
                'posture', 'reach_high', 'APPROACHING_ABOVE_POSTE_A', 0.78, 0.83, duration_sec=0.8
            ),
            MissionStep(
                'posture', 'place_poste_ab', 'DESCENDING_AT_POSTE_A', 0.83, 0.88, duration_sec=0.9
            ),
            MissionStep('gripper', 'open', 'RELEASING_AT_POSTE_A', 0.88, 0.92, duration_sec=0.40),
            MissionStep(
                'attach', 'poste_a_in', 'PLACED_AT_POSTE_A', 0.93, 0.93, stage='AT_POSTE_A'
            ),
            MissionStep(
                'posture', 'reach_high', 'RETRACTING_ABOVE_POSTE_A', 0.93, 0.96, duration_sec=0.8
            ),
            MissionStep('posture', 'stow', 'STOWING_ARM', 0.96, 1.00, duration_sec=0.9),
        )

    if canonical == 'PICK_POSTE_A_DELIVER_POSTE_B':
        return (
            MissionStep('posture', 'stow', 'STOWING_FOR_TRANSIT', 0.00, 0.04, duration_sec=0.9),
            MissionStep('gripper', 'open', 'OPENING_GRIPPER_PRE_PICK', 0.04, 0.06, duration_sec=0.25),
            MissionStep('navigate', 'poste_a', 'DRIVING_TO_POSTE_A', 0.06, 0.22),
            MissionStep(
                'posture', 'reach_high', 'APPROACHING_ABOVE_POSTE_A', 0.22, 0.28, duration_sec=1.0
            ),
            MissionStep(
                'posture', 'grasp_poste_ab', 'DESCENDING_AT_POSTE_A', 0.28, 0.34, duration_sec=0.9
            ),
            MissionStep('gripper', 'close', 'CLAMPING_AT_POSTE_A', 0.34, 0.38, duration_sec=0.45),
            MissionStep(
                'attach',
                'tiago1',
                'PICKED_AT_POSTE_A_OUT',
                0.39,
                0.39,
                stage='IN_TRANSIT_A_TO_B',
            ),
            MissionStep(
                'posture', 'reach_high', 'LIFTING_FROM_POSTE_A', 0.39, 0.45, duration_sec=0.9
            ),
            MissionStep(
                'posture', 'carry', 'CARRY_POSTURE_FOR_TRANSIT', 0.45, 0.51, duration_sec=0.8
            ),
            MissionStep('navigate', 'poste_b', 'DRIVING_A_TO_B_CENTRAL_BAY', 0.51, 0.78),
            MissionStep(
                'posture', 'reach_high', 'APPROACHING_ABOVE_POSTE_B', 0.78, 0.83, duration_sec=0.8
            ),
            MissionStep(
                'posture', 'place_poste_ab', 'DESCENDING_AT_POSTE_B', 0.83, 0.88, duration_sec=0.9
            ),
            MissionStep('gripper', 'open', 'RELEASING_AT_POSTE_B', 0.88, 0.92, duration_sec=0.40),
            MissionStep(
                'attach',
                'poste_b_in',
                'PLACED_AT_POSTE_B_IN',
                0.93,
                0.93,
                stage='POSTE_B_IN',
            ),
            MissionStep(
                'posture', 'reach_high', 'RETRACTING_ABOVE_POSTE_B', 0.93, 0.96, duration_sec=0.8
            ),
            MissionStep('posture', 'stow', 'STOWING_ARM', 0.96, 1.00, duration_sec=0.9),
        )

    if canonical == 'PICK_POSTE_B_DELIVER_EXPEDITION':
        exp_wp = select_expedition_waypoint(part_id, waypoints)
        return (
            MissionStep('posture', 'stow', 'STOWING_FOR_TRANSIT', 0.00, 0.04, duration_sec=0.9),
            MissionStep('gripper', 'open', 'OPENING_GRIPPER_PRE_PICK', 0.04, 0.06, duration_sec=0.25),
            MissionStep('navigate', 'poste_b', 'DRIVING_TO_POSTE_B', 0.06, 0.22),
            MissionStep(
                'posture', 'reach_high', 'APPROACHING_ABOVE_POSTE_B', 0.22, 0.28, duration_sec=1.0
            ),
            MissionStep(
                'posture', 'grasp_poste_ab', 'DESCENDING_AT_POSTE_B', 0.28, 0.34, duration_sec=0.9
            ),
            MissionStep('gripper', 'close', 'CLAMPING_AT_POSTE_B', 0.34, 0.38, duration_sec=0.45),
            MissionStep(
                'attach',
                'tiago1',
                'PICKED_AT_POSTE_B_OUT',
                0.39,
                0.39,
                stage='IN_TRANSIT_EXP',
            ),
            MissionStep(
                'posture', 'reach_high', 'LIFTING_FROM_POSTE_B', 0.39, 0.45, duration_sec=0.9
            ),
            MissionStep(
                'posture', 'carry', 'CARRY_POSTURE_FOR_TRANSIT', 0.45, 0.51, duration_sec=0.8
            ),
            MissionStep('navigate', exp_wp, 'DRIVING_TO_EXPEDITION', 0.51, 0.78),
            MissionStep(
                'posture', 'reach_high', 'APPROACHING_ABOVE_EXPEDITION', 0.78, 0.83, duration_sec=0.8
            ),
            MissionStep(
                'posture',
                'place_stock_exp',
                'DESCENDING_AT_EXPEDITION',
                0.83,
                0.88,
                duration_sec=0.9,
            ),
            MissionStep(
                'gripper', 'open', 'RELEASING_AT_EXPEDITION', 0.88, 0.92, duration_sec=0.40
            ),
            MissionStep(
                'attach',
                'world_expedition',
                'PLACED_AT_EXPEDITION',
                0.93,
                0.93,
                stage='EXPEDITED',
            ),
            MissionStep(
                'posture',
                'reach_high',
                'RETRACTING_ABOVE_EXPEDITION',
                0.93,
                0.96,
                duration_sec=0.8,
            ),
            MissionStep('posture', 'stow', 'STOWING_ARM', 0.96, 1.00, duration_sec=0.9),
        )

    if canonical == 'GO_HOME':
        return (
            MissionStep('posture', 'stow', 'STOWING_ARM', 0.00, 0.15),
            MissionStep('navigate', 'home', 'RETURNING_HOME', 0.15, 1.00),
        )

    resolved_wp = resolve_waypoint_name(waypoint_name, waypoints)
    return (
        MissionStep('navigate', resolved_wp, f'DRIVING_TO_{resolved_wp.upper()}', 0.0, 1.0),
    )
