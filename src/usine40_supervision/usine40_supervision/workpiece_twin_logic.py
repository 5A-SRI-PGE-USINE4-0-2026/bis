"""Pure-Python workpiece digital twin state & 6-DOF Gazebo visual-variant pose engine.

Zero ROS 2 dependencies. Manages workpiece lifecycle, exact SE(3) forward-kinematics
gripper TCP tracking for all 4 cell robots (`yaskawa_hc10dt_1`, `yaskawa_hc10_1`,
`staubli1`, `tiago1`), local Montrac left/right shuttles, static cell anchors,
and visual variant selection (`usine40_part_raw`, `usine40_part_op1_ok`,
`usine40_part_ok`, `usine40_part_defect`).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Callable, Dict, List, Optional, Sequence, Tuple


Pose4D = Tuple[float, float, float, float]
Pose6D = Tuple[float, float, float, float, float, float]
Mat4 = List[List[float]]

YASKAWA_JOINT_NAMES: Tuple[str, ...] = (
    'joint_1_s',
    'joint_2_l',
    'joint_3_u',
    'joint_4_r',
    'joint_5_b',
    'joint_6_t',
)

NIEL_YASKAWA_JOINT_NAMES: Tuple[str, ...] = (
    'joint_1',
    'joint_2',
    'joint_3',
    'joint_4',
    'joint_5',
    'joint_6',
)

STAUBLI_JOINT_NAMES: Tuple[str, ...] = (
    'joint_1',
    'joint_2',
    'joint_3',
    'joint_4',
    'joint_5',
    'joint_6',
)

TIAGO_FK_JOINT_NAMES: Tuple[str, ...] = (
    'torso_lift_joint',
    'arm_1_joint',
    'arm_2_joint',
    'arm_3_joint',
    'arm_4_joint',
    'arm_5_joint',
    'arm_6_joint',
    'arm_7_joint',
)

DEFAULT_ROBOT_BASES: Dict[str, Pose4D] = {
    'poste_a': (-10.4366, -3.00, 0.62, 1.57),
    'poste_b': (-15.1622, -3.00, 0.62, 1.57),
    'staubli': (-15.1622, -6.00, 1.00, 1.57),
}

DEFAULT_ANCHORS: Dict[str, Pose4D] = {
    'stock': (-9.00, -0.80, 0.76, 0.0),
    'expedition': (-16.60, -0.80, 0.76, 0.0),
    'poste_a_in': (-11.08, -2.98, 0.66, 0.0),
    'poste_a_out': (-11.08, -2.98, 0.66, 0.0),
    'poste_a_fixture': (-10.85, -2.95, 0.66, 0.0),
    'poste_a_ee': (-10.60, -3.10, 1.05, 0.0),
    'left_slot_1': (-10.3201, -3.8648, 0.8993, 3.1404),
    'left_slot_3': (-10.6102, -5.5426, 0.8993, 0.0),
    'right_slot_1': (-14.9498, -3.8561, 0.8993, 3.1398),
    'right_slot_3': (-15.2399, -5.5358, 0.8993, -0.0011),
    'poste_b_in': (-14.54, -3.18, 0.66, 0.0),
    'poste_b_fixture': (-14.75, -2.95, 0.66, 0.0),
    'poste_b_out': (-14.54, -3.18, 0.66, 0.0),
    'poste_b_ee': (-14.95, -3.10, 1.05, 0.0),
    'staubli_fixture': (-14.85, -5.90, 1.04, 0.0),
    'staubli_ee': (-15.05, -5.80, 1.25, 0.0),
    'scrap_bin': (-16.20, -2.55, 0.66, 0.0),
}

HOLDER_ALIASES: Dict[str, str] = {
    'zone_stock': 'stock',
    'stock_table': 'stock',
    'world_stock': 'stock',
    'zone_expedition': 'expedition',
    'expedition_table': 'expedition',
    'world_expedition': 'expedition',
    'zone_poste_a_in': 'poste_a_in',
    'zone_poste_a_out': 'poste_a_out',
    'poste_a_handoff': 'poste_a_out',
    'poste_a': 'poste_a_fixture',
    'poste_a_arm': 'poste_a_ee',
    'yaskawa_hc10dt_1': 'poste_a_ee',
    'yaskawa_left': 'poste_a_ee',
    'dzi1l': 'left_slot_1',
    'dzi3l': 'left_slot_3',
    'dzi1r': 'right_slot_1',
    'dzi3r': 'right_slot_3',
    'zone_poste_b_in': 'poste_b_in',
    'poste_b_handoff': 'poste_b_in',
    'zone_poste_b_out': 'poste_b_out',
    'poste_b': 'poste_b_fixture',
    'poste_b_arm': 'poste_b_ee',
    'yaskawa_hc10_1': 'poste_b_ee',
    'yaskawa_right': 'poste_b_ee',
    'staubli': 'staubli_fixture',
    'staubli1': 'staubli_ee',
    'staubli_arm': 'staubli_ee',
    'staubli_gripper': 'staubli_ee',
    'scrap': 'scrap_bin',
    'tiago1': 'tiago',
    'tiago_gripper': 'tiago',
    'tiago_tray': 'tiago',
    'montrac_left': 'left_shuttle',
    'left_rail': 'left_shuttle',
    'shuttle_left': 'left_shuttle',
    'left_shuttle_1': 'left_shuttle',
    'room315_left_shuttle_1': 'left_shuttle',
    'montrac_right': 'right_shuttle',
    'right_rail': 'right_shuttle',
    'shuttle_right': 'right_shuttle',
    'right_shuttle_1': 'right_shuttle',
    'room315_right_shuttle_1': 'right_shuttle',
}

RAW_STAGES = {
    'RAW_STOCK',
    'RAW',
    'IN_TRANSIT_A',
    'IN_TRANSIT_TO_POSTE_A',
    'AT_POSTE_A',
    'POSTE_A_IN',
    'PRE_OP1',
}
OP1_STAGES = {
    'OP1_DONE',
    'POSTE_A_OP1',
    'POSTE_A_OUT',
    'IN_TRANSIT_A_TO_B',
    'TIAGO_A_TO_B',
    'LEFT_SHUTTLE',
    'POSTE_B_IN',
    'AT_POSTE_B',
    'ARRIVED_POSTE_B',
}
POST_OP2_STAGES = {
    'OP2_DONE',
    'OP2_QC_READY',
    'POSTE_B_FIXTURE',
    'STAGED_FOR_REWORK',
    'ON_MONTRAC_REWORK',
    'AT_STAUBLI',
    'DEFECTIVE',
    'REWORK_DONE',
    'REWORKED',
    'RETURNED_FROM_REWORK',
    'POST_REWORK_QC_READY',
    'READY_EXPEDITION',
    'READY_FOR_EXPEDITION',
    'IN_TRANSIT_EXP',
    'IN_TRANSIT_TO_EXPEDITION',
    'EXPEDITED',
    'SHIPPED',
    'SCRAPPED',
}


# ----------------------------------------------------------------------
# Pure-Python SE(3) Forward Kinematics Helpers
# ----------------------------------------------------------------------


def _mat_mul(a: Mat4, b: Mat4) -> Mat4:
    return [
        [
            a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] + a[i][3] * b[3][j]
            for j in range(4)
        ]
        for i in range(4)
    ]


def _mat_rpy_xyz(x: float, y: float, z: float, r: float, p: float, yw: float) -> Mat4:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(yw), math.sin(yw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y],
        [-sp, cp * sr, cp * cr, z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _rot_axis(axis: Tuple[float, float, float], angle: float) -> Mat4:
    ax, ay, az = axis
    c, s = math.cos(angle), math.sin(angle)
    v = 1.0 - c
    return [
        [ax * ax * v + c, ax * ay * v - az * s, ax * az * v + ay * s, 0.0],
        [ay * ax * v + az * s, ay * ay * v + c, ay * az * v - ax * s, 0.0],
        [az * ax * v - ay * s, az * ay * v + ax * s, az * az * v + c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _rpy_from_mat(t_mat: Mat4) -> Tuple[float, float, float]:
    sy_val = max(-1.0, min(1.0, -t_mat[2][0]))
    pitch = math.asin(sy_val)
    if abs(math.cos(pitch)) > 1e-6:
        roll = math.atan2(t_mat[2][1], t_mat[2][2])
        yaw = math.atan2(t_mat[1][0], t_mat[0][0])
    else:
        roll = 0.0
        yaw = math.atan2(-t_mat[0][1], t_mat[1][1])
    return (roll, pitch, yaw)


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    half = 0.5 * float(yaw)
    return (0.0, 0.0, math.sin(half), math.cos(half))


def quaternion_from_rpy(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    cr, sr = math.cos(0.5 * roll), math.sin(0.5 * roll)
    cp, sp = math.cos(0.5 * pitch), math.sin(0.5 * pitch)
    cy, sy = math.cos(0.5 * yaw), math.sin(0.5 * yaw)
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    qw = cr * cp * cy + sr * sp * sy
    return (float(qx), float(qy), float(qz), float(qw))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return float(math.atan2(siny_cosp, cosy_cosp))


def rpy_from_quaternion(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (float(roll), float(pitch), float(yaw))


def fk_yaskawa_gripper_pose6d(
    base_pose: Pose4D,
    joints: Sequence[float],
    tcp_z_from_j6: float,
    grasp_depth_m: float = 0.055,
) -> Pose6D:
    """Exact SE(3) forward kinematics for Yaskawa HC10DT / HC10 `gripper_tcp` + upright part frame."""
    bx, by, bz, byaw = base_pose
    q0, q1, q2, q3, q4, q5 = [float(v) for v in joints[:6]]
    t_mat = _mat_rpy_xyz(bx, by, bz, 0.0, 0.0, byaw)
    t_mat = _mat_mul(t_mat, _mat_rpy_xyz(0.0, 0.0, 0.275, 0.0, 0.0, 0.0))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, 0.0, 1.0), q0))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, 1.0, 0.0), q1))
    t_mat = _mat_mul(t_mat, _mat_rpy_xyz(0.0, 0.0, 0.700, 0.0, 0.0, 0.0))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, -1.0, 0.0), q2))
    t_mat = _mat_mul(t_mat, _mat_rpy_xyz(0.0, 0.0, -0.500, 0.0, 0.0, 0.0))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, 0.0, 1.0), q3))
    t_mat = _mat_mul(t_mat, _mat_rpy_xyz(0.0, 0.162, 0.0, 0.0, 0.0, 0.0))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, -1.0, 0.0), q4))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, 0.0, 1.0), q5))
    # link_6_t -> gripper_tcp has Rx(pi) so tool +Z points downward; adding grasp_depth_m along
    # tool +Z and post-multiplying Rx(pi) places the workpiece upright between the gripper jaws.
    t_tcp = _mat_mul(t_mat, _mat_rpy_xyz(0.0, 0.0, tcp_z_from_j6, math.pi, 0.0, 0.0))
    t_part = _mat_mul(t_tcp, _mat_rpy_xyz(0.0, 0.0, grasp_depth_m, math.pi, 0.0, 0.0))
    r, p, yw = _rpy_from_mat(t_part)
    return (t_part[0][3], t_part[1][3], t_part[2][3], r, p, yw)


def fk_staubli_gripper_pose6d(
    base_pose: Pose4D,
    joints: Sequence[float],
    grasp_depth_m: float = 0.055,
) -> Pose6D:
    """Exact SE(3) forward kinematics for Staubli TX2-60L `gripper_tcp` + upright part frame."""
    bx, by, bz, byaw = base_pose
    q0, q1, q2, q3, q4, q5 = [float(v) for v in joints[:6]]
    t_mat = _mat_rpy_xyz(bx, by, bz, 0.0, 0.0, byaw)
    t_mat = _mat_mul(t_mat, _mat_rpy_xyz(0.0, 0.0, 0.375, 0.0, 0.0, 0.0))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, 0.0, 1.0), q0))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, 1.0, 0.0), q1))
    t_mat = _mat_mul(t_mat, _mat_rpy_xyz(0.0, 0.02, 0.40, 0.0, 0.0, 0.0))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, 1.0, 0.0), q2))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, 0.0, 1.0), q3))
    t_mat = _mat_mul(t_mat, _mat_rpy_xyz(0.0, 0.0, 0.45, 0.0, 0.0, 0.0))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, 1.0, 0.0), q4))
    t_tcp = _mat_mul(t_mat, _mat_rpy_xyz(0.0, 0.0, 0.07 + 0.0647, 0.0, 0.0, 0.0))
    t_tcp = _mat_mul(t_tcp, _rot_axis((0.0, 0.0, 1.0), q5))
    # At downward grasp (q1+q2+q4 ~ pi), tool +Z points downward; Ry(-pi) restores upright +Z.
    t_part = _mat_mul(t_tcp, _mat_rpy_xyz(0.0, 0.0, grasp_depth_m, 0.0, -math.pi, 0.0))
    r, p, yw = _rpy_from_mat(t_part)
    return (t_part[0][3], t_part[1][3], t_part[2][3], r, p, yw)


def fk_tiago_gripper_pose6d(
    base_pose: Pose4D,
    joints: Sequence[float],
    tool_tip_offset: Tuple[float, float, float] = (0.06, 0.0, 0.0),
) -> Pose6D:
    """Exact SE(3) forward kinematics for TIAGo `torso_lift_joint` + `arm_1..arm_7` -> `arm_tool_link`."""
    bx, by, bz, byaw = base_pose
    torso = float(joints[0])
    arm = [float(v) for v in joints[1:8]]
    hp = 0.5 * math.pi
    t_mat = _mat_rpy_xyz(bx, by, bz, 0.0, 0.0, byaw)
    t_mat = _mat_mul(t_mat, _mat_rpy_xyz(-0.062, 0.0, 0.193 + 0.597 + torso, 0.0, 0.0, 0.0))
    t_mat = _mat_mul(t_mat, _mat_rpy_xyz(0.15505, 0.014, -0.151, 0.0, 0.0, -hp))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, 0.0, 1.0), arm[0]))
    t_mat = _mat_mul(t_mat, _mat_rpy_xyz(0.125, 0.0195, -0.031, hp, 0.0, 0.0))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, 0.0, 1.0), arm[1]))
    t_mat = _mat_mul(t_mat, _mat_rpy_xyz(0.0895, 0.0, -0.0015, -hp, 0.0, hp))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, 0.0, 1.0), arm[2]))
    t_mat = _mat_mul(t_mat, _mat_rpy_xyz(-0.02, -0.027, -0.222, -hp, -hp, 0.0))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, 0.0, 1.0), arm[3]))
    t_mat = _mat_mul(t_mat, _mat_rpy_xyz(-0.162, 0.02, 0.027, hp, -hp, -hp))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, 0.0, 1.0), arm[4]))
    t_mat = _mat_mul(t_mat, _mat_rpy_xyz(0.0, 0.0, 0.15, 0.0, -hp, -hp))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, 0.0, 1.0), arm[5]))
    t_mat = _mat_mul(t_mat, _mat_rpy_xyz(0.0, 0.0, 0.0, hp, 0.0, hp))
    t_mat = _mat_mul(t_mat, _rot_axis((0.0, 0.0, 1.0), arm[6]))
    t_tool = _mat_mul(t_mat, _mat_rpy_xyz(0.0, 0.0, 0.046, hp, -hp, math.pi))
    t_tip = _mat_mul(
        t_tool,
        _mat_rpy_xyz(tool_tip_offset[0], tool_tip_offset[1], tool_tip_offset[2], 0.0, 0.0, 0.0),
    )
    # Keep workpiece upright (+Z world) on TIAGo's wrist flange while tracking exact 3D tip XYZ
    return (t_tip[0][3], t_tip[1][3], t_tip[2][3], 0.0, 0.0, byaw)


def _extract_ordered_joints(
    expected_names: Tuple[str, ...],
    names_or_positions: Sequence[object],
    positions: Optional[Sequence[float]] = None,
) -> Optional[Tuple[float, ...]]:
    if positions is None:
        if len(names_or_positions) < len(expected_names):
            return None
        return tuple(float(v) for v in names_or_positions[: len(expected_names)])  # type: ignore[arg-type]
    name_map = {
        str(n): float(p)
        for n, p in zip(names_or_positions, positions)
    }
    if not all(req in name_map for req in expected_names):
        return None
    return tuple(name_map[req] for req in expected_names)


@dataclass
class WorkpieceRecord:
    """Tracked digital-twin state of a single workpiece."""

    part_id: str
    batch_id: str
    stage: str = 'RAW_STOCK'
    holder: str = 'stock'
    quality_status: str = 'PENDING'
    simulated_defect: bool = False
    defect_type: str = ''
    rework_count: int = 0
    pose: Pose4D = (-9.00, -0.80, 0.76, 0.0)
    pose6d: Pose6D = (-9.00, -0.80, 0.76, 0.0, 0.0, 0.0)

    def to_dict(self) -> Dict[str, object]:
        return {
            'part_id': self.part_id,
            'batch_id': self.batch_id,
            'stage': self.stage,
            'holder': self.holder,
            'quality_status': self.quality_status,
            'simulated_defect': self.simulated_defect,
            'defect_type': self.defect_type,
            'rework_count': self.rework_count,
            'pose': {
                'x': round(self.pose[0], 4),
                'y': round(self.pose[1], 4),
                'z': round(self.pose[2], 4),
                'yaw': round(self.pose[3], 4),
            },
        }


class WorkpieceTwinEngine:
    """Pure-Python manager for workpiece state and 6-DOF Gazebo visual variant poses."""

    def __init__(
        self,
        anchors: Optional[Dict[str, Sequence[float]]] = None,
        variant_models: Optional[Dict[str, str]] = None,
        robot_bases: Optional[Dict[str, Sequence[float]]] = None,
        hidden_z: float = -5.0,
        defect_yaw_offset_rad: float = 0.45,
        tiago_carry_offset: Sequence[float] = (0.38, 0.0, 0.88),
        shuttle_z_offset: float = 0.06,
        handoff_blend_sec: float = 0.0,
        clock_fn: Callable[[], float] = time.monotonic,
    ) -> None:
        self.anchors: Dict[str, Pose4D] = dict(DEFAULT_ANCHORS)
        if anchors:
            for key, val in anchors.items():
                vals = list(val)
                while len(vals) < 4:
                    vals.append(0.0)
                self.anchors[key.strip().lower()] = (
                    float(vals[0]),
                    float(vals[1]),
                    float(vals[2]),
                    float(vals[3]),
                )

        self.robot_bases: Dict[str, Pose4D] = dict(DEFAULT_ROBOT_BASES)
        if robot_bases:
            for key, val in robot_bases.items():
                vals = list(val)
                while len(vals) < 4:
                    vals.append(0.0)
                self.robot_bases[key.strip().lower()] = (
                    float(vals[0]),
                    float(vals[1]),
                    float(vals[2]),
                    float(vals[3]),
                )

        self.variant_models: Dict[str, str] = {
            'raw': 'usine40_part_raw',
            'op1_ok': 'usine40_part_op1_ok',
            'ok': 'usine40_part_ok',
            'defect': 'usine40_part_defect',
        }
        if variant_models:
            self.variant_models.update(variant_models)

        self.hidden_z = float(hidden_z)
        self.defect_yaw_offset_rad = float(defect_yaw_offset_rad)
        off = list(tiago_carry_offset)
        while len(off) < 3:
            off.append(0.0)
        self.tiago_carry_offset = (float(off[0]), float(off[1]), float(off[2]))
        self.shuttle_z_offset = float(shuttle_z_offset)
        self.handoff_blend_sec = max(0.0, float(handoff_blend_sec))
        self._clock = clock_fn
        self._blend_from_pose6d: Optional[Pose6D] = None
        self._blend_start_ts: float = 0.0
        self._blend_part_id: Optional[str] = None

        self.workpieces: Dict[str, WorkpieceRecord] = {}
        self.active_part_id: Optional[str] = None
        self.physics_poses6d: Dict[str, Pose6D] = {}

        self.tiago_pose: Optional[Pose4D] = None
        self.left_shuttle_pose: Optional[Pose4D] = None
        self.right_shuttle_pose: Optional[Pose4D] = None

        self.poste_a_joints: Optional[Tuple[float, ...]] = None
        self.poste_b_joints: Optional[Tuple[float, ...]] = None
        self.staubli_joints: Optional[Tuple[float, ...]] = None
        self.tiago_joints: Optional[Tuple[float, ...]] = None

    @staticmethod
    def canonicalize_holder(holder: str) -> str:
        norm = (holder or '').strip().lower()
        return HOLDER_ALIASES.get(norm, norm)

    def update_tiago_pose(self, x: float, y: float, z: float, yaw: float) -> None:
        self.tiago_pose = (float(x), float(y), float(z), float(yaw))

    def update_physics_pose6d(self, part_id: str, pose6d: Pose6D) -> None:
        """Record authoritative 6-DOF Gazebo DART physics pose for a spawned workpiece."""
        p6 = (
            float(pose6d[0]),
            float(pose6d[1]),
            float(pose6d[2]),
            float(pose6d[3]),
            float(pose6d[4]),
            float(pose6d[5]),
        )
        self.physics_poses6d[part_id] = p6
        rec = self.workpieces.get(part_id)
        if rec is not None:
            rec.pose6d = p6
            rec.pose = (p6[0], p6[1], p6[2], p6[5])

    def update_left_shuttle_pose(self, x: float, y: float, z: float, yaw: float) -> None:
        self.left_shuttle_pose = (float(x), float(y), float(z), float(yaw))

    def update_right_shuttle_pose(self, x: float, y: float, z: float, yaw: float) -> None:
        self.right_shuttle_pose = (float(x), float(y), float(z), float(yaw))

    def update_poste_a_joints(
        self,
        names_or_positions: Sequence[object],
        positions: Optional[Sequence[float]] = None,
    ) -> bool:
        extracted = _extract_ordered_joints(YASKAWA_JOINT_NAMES, names_or_positions, positions)
        if extracted is None and positions is not None:
            niel = _extract_ordered_joints(NIEL_YASKAWA_JOINT_NAMES, names_or_positions, positions)
            if niel is not None:
                extracted = (
                    niel[0],
                    niel[1],
                    niel[2] + 0.5 * math.pi,
                    niel[3],
                    niel[4],
                    niel[5],
                )
        if extracted is None:
            return False
        self.poste_a_joints = extracted
        return True

    def update_poste_b_joints(
        self,
        names_or_positions: Sequence[object],
        positions: Optional[Sequence[float]] = None,
    ) -> bool:
        extracted = _extract_ordered_joints(YASKAWA_JOINT_NAMES, names_or_positions, positions)
        if extracted is None and positions is not None:
            extracted = _extract_ordered_joints(NIEL_YASKAWA_JOINT_NAMES, names_or_positions, positions)
        if extracted is None:
            return False
        self.poste_b_joints = extracted
        return True

    def update_staubli_joints(
        self,
        names_or_positions: Sequence[object],
        positions: Optional[Sequence[float]] = None,
    ) -> bool:
        extracted = _extract_ordered_joints(STAUBLI_JOINT_NAMES, names_or_positions, positions)
        if extracted is None:
            return False
        self.staubli_joints = extracted
        return True

    def update_tiago_joints(
        self,
        names_or_positions: Sequence[object],
        positions: Optional[Sequence[float]] = None,
    ) -> bool:
        extracted = _extract_ordered_joints(TIAGO_FK_JOINT_NAMES, names_or_positions, positions)
        if extracted is None:
            return False
        self.tiago_joints = extracted
        return True

    def resolve_holder_pose6d(self, holder: str) -> Pose6D:
        """Compute current 6-DOF world pose (x, y, z, roll, pitch, yaw) for any holder."""
        canon = self.canonicalize_holder(holder)

        if canon == 'poste_a_ee' and self.poste_a_joints is not None:
            return fk_yaskawa_gripper_pose6d(
                self.robot_bases['poste_a'],
                self.poste_a_joints,
                tcp_z_from_j6=-0.3215,
                grasp_depth_m=0.055,
            )

        if canon == 'poste_b_ee' and self.poste_b_joints is not None:
            return fk_yaskawa_gripper_pose6d(
                self.robot_bases['poste_b'],
                self.poste_b_joints,
                tcp_z_from_j6=-0.2482,
                grasp_depth_m=0.055,
            )

        if canon == 'staubli_ee' and self.staubli_joints is not None:
            return fk_staubli_gripper_pose6d(
                self.robot_bases['staubli'],
                self.staubli_joints,
                grasp_depth_m=0.055,
            )

        if canon == 'tiago':
            if self.tiago_pose is not None:
                if self.tiago_joints is not None:
                    return fk_tiago_gripper_pose6d(self.tiago_pose, self.tiago_joints)
                tx, ty, tz, tyaw = self.tiago_pose
                dx, dy, dz = self.tiago_carry_offset
                cos_y = math.cos(tyaw)
                sin_y = math.sin(tyaw)
                wx = tx + dx * cos_y - dy * sin_y
                wy = ty + dx * sin_y + dy * cos_y
                wz = tz + dz
                return (wx, wy, wz, 0.0, 0.0, tyaw)
            sx, sy, sz, syaw = self.anchors['stock']
            return (sx, sy, sz, 0.0, 0.0, syaw)

        if canon == 'left_shuttle':
            if self.left_shuttle_pose is not None:
                sx, sy, sz, syaw = self.left_shuttle_pose
                return (sx, sy, sz + self.shuttle_z_offset, 0.0, 0.0, syaw)
            ax, ay, az, ayaw = self.anchors['left_slot_1']
            return (ax, ay, az, 0.0, 0.0, ayaw)

        if canon == 'right_shuttle':
            if self.right_shuttle_pose is not None:
                sx, sy, sz, syaw = self.right_shuttle_pose
                return (sx, sy, sz + self.shuttle_z_offset, 0.0, 0.0, syaw)
            ax, ay, az, ayaw = self.anchors['right_slot_1']
            return (ax, ay, az, 0.0, 0.0, ayaw)

        if canon in self.anchors:
            ax, ay, az, ayaw = self.anchors[canon]
            return (ax, ay, az, 0.0, 0.0, ayaw)

        ax, ay, az, ayaw = self.anchors['stock']
        return (ax, ay, az, 0.0, 0.0, ayaw)

    def resolve_holder_pose(self, holder: str) -> Pose4D:
        """Compute current 4-DOF world pose (x, y, z, yaw) for backward compatibility."""
        x, y, z, _r, _p, yaw = self.resolve_holder_pose6d(holder)
        return (x, y, z, yaw)

    def select_visual_variant_key(self, record: WorkpieceRecord) -> str:
        """Select visual variant key in {'raw', 'op1_ok', 'ok', 'defect'}."""
        stage = record.stage.upper()
        quality = record.quality_status.upper()

        if quality in ('NON_CONFORMING', 'SCRAPPED') or stage == 'DEFECTIVE':
            return 'defect'
        if stage in POST_OP2_STAGES:
            if record.simulated_defect:
                return 'defect'
            return 'ok'
        if stage in OP1_STAGES:
            return 'op1_ok'
        return 'raw'

    def handle_command(
        self,
        command: str,
        part_id: str,
        batch_id: str = '',
        holder: str = '',
        stage: str = '',
        quality_status: str = '',
        simulated_defect: bool = False,
        defect_type: str = '',
    ) -> Tuple[bool, str, Optional[WorkpieceRecord]]:
        """Process an `AttachWorkpiece.srv` command and return (success, message, record)."""
        cmd = (command or '').strip().upper()

        if cmd in ('RESET', 'RESET_ALL', 'CLEAR_ALL'):
            self.workpieces.clear()
            self.physics_poses6d.clear()
            self.active_part_id = None
            self._blend_from_pose6d = None
            self._blend_part_id = None
            return True, 'Cleared all workpieces', None

        if not part_id:
            return False, 'part_id is required', None

        if cmd in ('SPAWN_STOCK', 'SPAWN'):
            canon_holder = self.canonicalize_holder(holder or 'stock')
            p6 = self.resolve_holder_pose6d(canon_holder)
            self._blend_from_pose6d = None
            self._blend_part_id = None
            rec = WorkpieceRecord(
                part_id=part_id,
                batch_id=batch_id,
                stage=(stage or 'RAW_STOCK').upper(),
                holder=canon_holder,
                quality_status=(quality_status or 'PENDING').upper(),
                simulated_defect=bool(simulated_defect),
                defect_type=defect_type or ('SURFACE_MISALIGNMENT' if simulated_defect else ''),
                rework_count=0,
                pose=(p6[0], p6[1], p6[2], p6[5]),
                pose6d=p6,
            )
            self.workpieces[part_id] = rec
            self.active_part_id = part_id
            return True, f'Spawned {part_id} at {canon_holder}', rec

        rec = self.workpieces.get(part_id)
        if rec is None:
            canon_holder = self.canonicalize_holder(holder or 'stock')
            p6 = self.resolve_holder_pose6d(canon_holder)
            rec = WorkpieceRecord(
                part_id=part_id,
                batch_id=batch_id,
                stage=(stage or 'RAW_STOCK').upper(),
                holder=canon_holder,
                quality_status=(quality_status or 'PENDING').upper(),
                simulated_defect=bool(simulated_defect),
                defect_type=defect_type,
                pose=(p6[0], p6[1], p6[2], p6[5]),
                pose6d=p6,
            )
            self.workpieces[part_id] = rec

        prev_holder = rec.holder
        prev_pose6d = rec.pose6d

        self.active_part_id = part_id
        if batch_id:
            rec.batch_id = batch_id

        if cmd in ('ATTACH', 'TRANSFER', 'MOVE', 'SET_HOLDER', 'SET_STAGE', 'UPDATE'):
            if holder:
                rec.holder = self.canonicalize_holder(holder)
            if stage:
                rec.stage = stage.upper()
            if quality_status:
                rec.quality_status = quality_status.upper()
            if simulated_defect:
                rec.simulated_defect = True
            if defect_type:
                rec.defect_type = defect_type
        elif cmd in ('MARK_OP1_DONE', 'COMPLETE_OP1'):
            if holder:
                rec.holder = self.canonicalize_holder(holder)
            rec.stage = (stage or 'OP1_DONE').upper()
        elif cmd in ('MARK_OP2_DONE', 'COMPLETE_OP2'):
            if holder:
                rec.holder = self.canonicalize_holder(holder)
            rec.stage = (stage or 'OP2_QC_READY').upper()
        elif cmd in ('SET_DEFECT', 'INJECT_DEFECT'):
            rec.simulated_defect = True
            rec.defect_type = defect_type or 'SURFACE_MISALIGNMENT'
            rec.quality_status = (quality_status or 'NON_CONFORMING').upper()
        elif cmd in ('CLEAR_DEFECT', 'REWORK_COMPLETE', 'MARK_REWORKED'):
            rec.simulated_defect = False
            rec.defect_type = ''
            rec.rework_count += 1
            if holder:
                rec.holder = self.canonicalize_holder(holder)
            rec.stage = (stage or 'REWORKED').upper()
            rec.quality_status = (quality_status or 'PENDING_RECHECK').upper()
        elif cmd == 'SET_QUALITY':
            if quality_status:
                rec.quality_status = quality_status.upper()
            if defect_type:
                rec.defect_type = defect_type
        elif cmd in ('MARK_SHIPPED', 'COMPLETE', 'DELIVER_EXPEDITION'):
            rec.holder = self.canonicalize_holder(holder or 'expedition')
            rec.stage = (stage or 'SHIPPED').upper()
            rec.quality_status = (quality_status or 'CONFORMING').upper()
        elif cmd in ('SCRAP', 'REMOVE'):
            rec.holder = self.canonicalize_holder(holder or 'scrap_bin')
            rec.stage = 'SCRAPPED'
            rec.quality_status = 'SCRAPPED'
            if cmd == 'REMOVE':
                self.active_part_id = None
        else:
            return False, f'Unknown workpiece management command "{command}"', rec

        target_p6 = self.resolve_holder_pose6d(rec.holder)
        if (
            self.handoff_blend_sec > 0.0
            and rec.holder != prev_holder
            and math.hypot(
                target_p6[0] - prev_pose6d[0],
                target_p6[1] - prev_pose6d[1],
            ) < 1.2
        ):
            self._blend_from_pose6d = prev_pose6d
            self._blend_start_ts = self._clock()
            self._blend_part_id = part_id
        elif rec.holder != prev_holder:
            self._blend_from_pose6d = None
            self._blend_part_id = None

        if part_id in self.physics_poses6d:
            p6 = self.physics_poses6d[part_id]
        else:
            p6 = self._apply_handoff_blend(part_id, target_p6)
        rec.pose6d = p6
        rec.pose = (p6[0], p6[1], p6[2], p6[5])
        return True, f'Executed {cmd} on {part_id} (holder={rec.holder}, stage={rec.stage})', rec

    def _apply_handoff_blend(self, part_id: str, target_p6: Pose6D) -> Pose6D:
        if (
            self.handoff_blend_sec <= 0.0
            or self._blend_from_pose6d is None
            or self._blend_part_id != part_id
        ):
            return target_p6
        elapsed = self._clock() - self._blend_start_ts
        if elapsed >= self.handoff_blend_sec:
            self._blend_from_pose6d = None
            self._blend_part_id = None
            return target_p6
        u = max(0.0, elapsed / self.handoff_blend_sec)
        s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
        src = self._blend_from_pose6d
        dyaw = math.atan2(math.sin(target_p6[5] - src[5]), math.cos(target_p6[5] - src[5]))
        return (
            src[0] + s * (target_p6[0] - src[0]),
            src[1] + s * (target_p6[1] - src[1]),
            src[2] + s * (target_p6[2] - src[2]),
            src[3] + s * (target_p6[3] - src[3]),
            src[4] + s * (target_p6[4] - src[4]),
            src[5] + s * dyaw,
        )

    def refresh_active_pose(self) -> Optional[WorkpieceRecord]:
        """Return the active workpiece record with DART physics pose (or offline FK fallback)."""
        if not self.active_part_id or self.active_part_id not in self.workpieces:
            return None
        rec = self.workpieces[self.active_part_id]
        if rec.part_id in self.physics_poses6d:
            p6 = self.physics_poses6d[rec.part_id]
        else:
            target_p6 = self.resolve_holder_pose6d(rec.holder)
            p6 = self._apply_handoff_blend(rec.part_id, target_p6)
        rec.pose6d = p6
        rec.pose = (p6[0], p6[1], p6[2], p6[5])
        return rec

    def compute_gazebo_variant_poses6d(self) -> Dict[str, Pose6D]:
        """Return 6-DOF target poses `(x, y, z, roll, pitch, yaw)` for all 4 Gazebo variants."""
        hidden_pose: Pose6D = (0.0, 0.0, self.hidden_z, 0.0, 0.0, 0.0)
        targets: Dict[str, Pose6D] = {
            model_name: hidden_pose for model_name in self.variant_models.values()
        }

        active = self.refresh_active_pose()
        if active is None:
            return targets

        variant_key = self.select_visual_variant_key(active)
        active_model = self.variant_models[variant_key]
        x, y, z, roll, pitch, yaw = active.pose6d
        if variant_key == 'defect':
            yaw += self.defect_yaw_offset_rad
        targets[active_model] = (x, y, z, roll, pitch, yaw)
        return targets

    def compute_gazebo_variant_poses(self) -> Dict[str, Pose4D]:
        """Return 4-DOF target poses `(x, y, z, yaw)` for all 4 Gazebo preloaded variants."""
        poses6 = self.compute_gazebo_variant_poses6d()
        return {name: (p[0], p[1], p[2], p[5]) for name, p in poses6.items()}

    def get_all_states_list(self) -> List[Dict[str, object]]:
        self.refresh_active_pose()
        return [rec.to_dict() for rec in self.workpieces.values()]
