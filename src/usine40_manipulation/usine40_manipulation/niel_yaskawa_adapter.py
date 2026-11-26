"""Pure-Python adapter between Usine 4.0 Room 315 scenarios and Niel's mfja_yaskawa ros2_control stack.

Zero ``rclpy`` dependencies so kinematic equivalence, joint mapping, and gripper
pulse helpers remain 100% unit-testable offline.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Sequence

from usine40_manipulation.trajectory_utils import YASKAWA_HC10_VELOCITY_LIMITS

NIEL_YASKAWA_JOINTS: tuple[str, ...] = (
    'joint_1',
    'joint_2',
    'joint_3',
    'joint_4',
    'joint_5',
    'joint_6',
)
NIEL_GRIPPER_GPIO: str = 'gripper'
NIEL_GRIPPER_REQUESTS: tuple[str, ...] = ('init', 'open', 'close')

HC10_COMMON_LIMITS: tuple[float, float] = (-math.pi, math.pi)
HC10DT_JOINT_LIMITS: tuple[tuple[float, float], ...] = (
    HC10_COMMON_LIMITS,
    HC10_COMMON_LIMITS,
    (-math.radians(95.0), math.radians(265.0)),
    HC10_COMMON_LIMITS,
    HC10_COMMON_LIMITS,
    HC10_COMMON_LIMITS,
)
HC10_JOINT_LIMITS: tuple[tuple[float, float], ...] = (
    HC10_COMMON_LIMITS,
    HC10_COMMON_LIMITS,
    (-math.radians(5.0), math.radians(355.0)),
    HC10_COMMON_LIMITS,
    HC10_COMMON_LIMITS,
    HC10_COMMON_LIMITS,
)


@dataclass(frozen=True)
class NielArmProfile:
    """Namespace, kinematics offset, and ros2_control/MotoROS2 endpoints for one Yaskawa arm."""

    station_id: str
    namespace: str
    model: str
    joint_3_offset_rad: float
    joint_limits: tuple[tuple[float, float], ...]
    velocity_limits: tuple[float, ...] = YASKAWA_HC10_VELOCITY_LIMITS
    joint_names: tuple[str, ...] = NIEL_YASKAWA_JOINTS
    tcp_offset_m: float = 0.1515
    base_pose: tuple[float, float, float, float] = (-10.4366, -3.0, 0.62, 1.57)

    @property
    def action_name(self) -> str:
        return f'/{self.namespace}/arm_controller/follow_joint_trajectory'

    @property
    def joint_states_topic(self) -> str:
        return f'/{self.namespace}/joint_state_broadcaster/joint_states'

    @property
    def dynamic_joint_states_topic(self) -> str:
        return f'/{self.namespace}/joint_state_broadcaster/dynamic_joint_states'

    @property
    def gripper_commands_topic(self) -> str:
        return f'/{self.namespace}/gripper_controller/commands'

    @property
    def controller_manager(self) -> str:
        return f'/{self.namespace}/controller_manager'

    @property
    def start_point_queue_service(self) -> str:
        return f'/{self.namespace}/start_point_queue_mode'

    @property
    def stop_traj_mode_service(self) -> str:
        return f'/{self.namespace}/stop_traj_mode'

    @property
    def reset_error_service(self) -> str:
        return f'/{self.namespace}/reset_error'


NIEL_ARM_PROFILES: dict[str, NielArmProfile] = {
    'poste_a': NielArmProfile(
        station_id='poste_a',
        namespace='yaskawa_LEFT',
        model='hc10dt',
        joint_3_offset_rad=-0.5 * math.pi,
        joint_limits=HC10DT_JOINT_LIMITS,
        tcp_offset_m=0.1515,
        base_pose=(-10.4366, -3.0, 0.62, 1.57),
    ),
    'poste_b': NielArmProfile(
        station_id='poste_b',
        namespace='yaskawa_RIGHT',
        model='hc10',
        joint_3_offset_rad=0.0,
        joint_limits=HC10_JOINT_LIMITS,
        tcp_offset_m=0.1182,
        base_pose=(-15.1622, -3.0, 0.62, 1.57),
    ),
}


def get_niel_arm_profile(station_id: str) -> NielArmProfile:
    if station_id not in NIEL_ARM_PROFILES:
        raise ValueError(
            f'Unknown Niel Yaskawa station "{station_id}". '
            f'Expected one of {sorted(NIEL_ARM_PROFILES)}.'
        )
    return NIEL_ARM_PROFILES[station_id]


def scenario_to_niel_joints(station_id: str, q_scenario: Sequence[float]) -> tuple[float, ...]:
    """Convert scenario (`joint_1_s..joint_6_t`) joints to Niel's `joint_1..joint_6`."""
    profile = get_niel_arm_profile(station_id)
    if len(q_scenario) != 6:
        raise ValueError(f'Expected 6 joint values, got {len(q_scenario)}')
    vals = [float(v) for v in q_scenario]
    if not all(math.isfinite(v) for v in vals):
        raise ValueError('Joint vector contains non-finite values')
    vals[2] += profile.joint_3_offset_rad
    for idx, (val, (lo, hi)) in enumerate(zip(vals, profile.joint_limits, strict=True)):
        if val < lo - 1e-6 or val > hi + 1e-6:
            raise ValueError(
                f'{station_id} Niel {profile.joint_names[idx]}={val:.4f} rad '
                f'outside [{lo:.4f}, {hi:.4f}]'
            )
        vals[idx] = min(max(val, lo), hi)
    return tuple(vals)


def niel_to_scenario_joints(station_id: str, q_niel: Sequence[float]) -> tuple[float, ...]:
    """Convert Niel's `joint_1..joint_6` vector back into `station_trajectories.yaml` space."""
    profile = get_niel_arm_profile(station_id)
    if len(q_niel) != 6:
        raise ValueError(f'Expected 6 joint values, got {len(q_niel)}')
    vals = [float(v) for v in q_niel]
    vals[2] -= profile.joint_3_offset_rad
    return tuple(vals)


def gripper_command_vector(request: str | None = None) -> list[float]:
    """Build `[init, open, close]` command vector matching `mfja_yaskawa_bringup/scripts/gripper.py`."""
    if request is not None and request not in NIEL_GRIPPER_REQUESTS:
        raise ValueError(
            f'Invalid gripper request {request!r}; expected one of {NIEL_GRIPPER_REQUESTS}'
        )
    return [1.0 if name == request else 0.0 for name in NIEL_GRIPPER_REQUESTS]


def extract_gripper_states(
    joint_names: Sequence[str],
    interface_values: Sequence[Any],
) -> dict[str, float] | None:
    """Extract `{interface: value}` for GPIO `'gripper'` from a `DynamicJointState`-like msg."""
    if NIEL_GRIPPER_GPIO not in joint_names:
        return None
    idx = list(joint_names).index(NIEL_GRIPPER_GPIO)
    values = interface_values[idx]
    return dict(zip(values.interface_names, values.values))


def is_gripper_flag_set(states: dict[str, float] | None, name: str) -> bool:
    if not states:
        return False
    val = states.get(name, math.nan)
    return not math.isnan(val) and float(val) >= 0.5


def _mat_mul4(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [
        [a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] + a[i][3] * b[3][j] for j in range(4)]
        for i in range(4)
    ]


def _mat_trans4(x: float, y: float, z: float) -> list[list[float]]:
    return [
        [1.0, 0.0, 0.0, x],
        [0.0, 1.0, 0.0, y],
        [0.0, 0.0, 1.0, z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _mat_rot_axis4(axis: tuple[float, float, float], angle: float) -> list[list[float]]:
    ax, ay, az = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return [
        [t * ax * ax + c, t * ax * ay - s * az, t * ax * az + s * ay, 0.0],
        [t * ax * ay + s * az, t * ay * ay + c, t * ay * az - s * ax, 0.0],
        [t * ax * az - s * ay, t * ay * az + s * ax, t * az * az + c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _mat_rpy4(roll: float, pitch: float, yaw: float) -> list[list[float]]:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, 0.0],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, 0.0],
        [-sp, cp * sr, cp * cr, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _rpy_from_mat4(t_mat: list[list[float]]) -> tuple[float, float, float]:
    sy = max(-1.0, min(1.0, -t_mat[2][0]))
    pitch = math.asin(sy)
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(t_mat[2][1], t_mat[2][2])
        yaw = math.atan2(t_mat[1][0], t_mat[0][0])
    else:
        roll = 0.0
        yaw = math.atan2(-t_mat[0][1], t_mat[1][1])
    return (roll, pitch, yaw)


def fk_niel_yaskawa_tool0_matrix(
    model: str,
    base_xyzyaw: tuple[float, float, float, float],
    q_niel: Sequence[float],
) -> list[list[float]]:
    """Compute exact 4x4 homogeneous transform of Niel's `tool0` frame in world coordinates."""
    if len(q_niel) != 6:
        raise ValueError(f'Expected 6 joint values, got {len(q_niel)}')
    q = [float(v) for v in q_niel]
    bx, by, bz, byaw = base_xyzyaw

    t = _mat_mul4(_mat_trans4(bx, by, bz), _mat_rot_axis4((0.0, 0.0, 1.0), byaw))
    t = _mat_mul4(t, _mat_mul4(_mat_trans4(0.0, 0.0, 0.275), _mat_rot_axis4((0.0, 0.0, 1.0), q[0])))
    t = _mat_mul4(t, _mat_rot_axis4((0.0, 1.0, 0.0), q[1]))
    t = _mat_mul4(t, _mat_mul4(_mat_trans4(0.0, 0.0, 0.700), _mat_rot_axis4((0.0, -1.0, 0.0), q[2])))

    norm_model = model.strip().lower()
    if norm_model in ('hc10dt', 'yaskawa_hc10dt'):
        t = _mat_mul4(t, _mat_mul4(_mat_trans4(0.500, 0.0, 0.0), _mat_rot_axis4((-1.0, 0.0, 0.0), q[3])))
        t = _mat_mul4(t, _mat_mul4(_mat_trans4(0.0, 0.162, 0.0), _mat_rot_axis4((0.0, -1.0, 0.0), q[4])))
        t = _mat_mul4(t, _mat_rot_axis4((-1.0, 0.0, 0.0), q[5]))
        t = _mat_mul4(t, _mat_trans4(0.170, 0.0, 0.0))  # flange
    elif norm_model in ('hc10', 'yaskawa_hc10'):
        t = _mat_mul4(t, _mat_mul4(_mat_trans4(0.0, 0.0, -0.500), _mat_rot_axis4((0.0, 0.0, 1.0), q[3])))
        t = _mat_mul4(t, _mat_mul4(_mat_trans4(0.0, 0.162, 0.0), _mat_rot_axis4((0.0, -1.0, 0.0), q[4])))
        t = _mat_mul4(t, _mat_rot_axis4((0.0, 0.0, 1.0), q[5]))
        t = _mat_mul4(t, _mat_mul4(_mat_trans4(0.0, 0.0, -0.130), _mat_rpy4(0.0, 0.5 * math.pi, 0.0)))  # flange
    else:
        raise ValueError(f'Unsupported Yaskawa model {model!r}; expected hc10dt or hc10')

    # Common ROS-Industrial flange -> tool0 transform
    return _mat_mul4(t, _mat_rpy4(math.pi, -0.5 * math.pi, 0.0))


def fk_niel_yaskawa_tool0(
    model: str,
    base_xyzyaw: tuple[float, float, float, float],
    q_niel: Sequence[float],
) -> tuple[float, float, float, float, float, float]:
    """Compute world `(x, y, z, roll, pitch, yaw)` of Niel's `tool0` frame."""
    t = fk_niel_yaskawa_tool0_matrix(model, base_xyzyaw, q_niel)
    r, p, yw = _rpy_from_mat4(t)
    return (float(t[0][3]), float(t[1][3]), float(t[2][3]), float(r), float(p), float(yw))
