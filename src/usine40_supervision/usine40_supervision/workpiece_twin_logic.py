"""Pure-Python workpiece digital twin state & Gazebo visual-variant pose engine.

Zero ROS 2 dependencies. Manages workpiece lifecycle, dynamic holder tracking
(TIAGo, Montrac left/right shuttles, inter-cell bridge, static cell anchors),
and visual variant selection (`usine40_part_raw`, `usine40_part_op1_ok`,
`usine40_part_ok`, `usine40_part_defect`).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Sequence, Tuple


Pose4D = Tuple[float, float, float, float]

DEFAULT_ANCHORS: Dict[str, Pose4D] = {
    'stock': (-9.00, -0.80, 0.76, 0.0),
    'expedition': (-16.60, -0.80, 0.76, 0.0),
    'poste_a_in': (-10.45, -2.55, 0.66, 0.0),
    'poste_a_fixture': (-10.85, -2.95, 0.66, 0.0),
    'poste_a_ee': (-10.60, -3.10, 1.05, 0.0),
    'left_slot_1': (-10.3201, -3.8648, 0.8993, 3.1404),
    'left_slot_3': (-10.6102, -5.5426, 0.8993, 0.0),
    'bridge_default': (-12.785, -4.515, 0.8993, 0.0),
    'right_slot_1': (-14.9498, -3.8561, 0.8993, 3.1398),
    'right_slot_3': (-15.2399, -5.5358, 0.8993, -0.0011),
    'poste_b_fixture': (-14.75, -2.95, 0.66, 0.0),
    'poste_b_out': (-15.10, -2.55, 0.66, 0.0),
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
    'poste_a': 'poste_a_fixture',
    'poste_a_arm': 'poste_a_ee',
    'yaskawa_hc10dt_1': 'poste_a_ee',
    'dzi1l': 'left_slot_1',
    'dzi3l': 'left_slot_3',
    'dzi1r': 'right_slot_1',
    'dzi3r': 'right_slot_3',
    'poste_b': 'poste_b_fixture',
    'poste_b_arm': 'poste_b_ee',
    'yaskawa_hc10_1': 'poste_b_ee',
    'staubli': 'staubli_fixture',
    'staubli1': 'staubli_fixture',
    'staubli_arm': 'staubli_ee',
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
    'bridge': 'montrac_bridge',
    'transfer_bridge': 'montrac_bridge',
    'transfer_carriage': 'montrac_bridge',
    'usine40_transfer_carriage': 'montrac_bridge',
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
    'ON_MONTRAC_A_TO_B',
    'IN_TRANSIT_A_TO_B',
    'LEFT_SHUTTLE',
    'BRIDGE',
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


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    half = 0.5 * float(yaw)
    return (0.0, 0.0, math.sin(half), math.cos(half))


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return float(math.atan2(siny_cosp, cosy_cosp))


class WorkpieceTwinEngine:
    """Pure-Python manager for workpiece state and Gazebo visual variant poses."""

    def __init__(
        self,
        anchors: Optional[Dict[str, Sequence[float]]] = None,
        variant_models: Optional[Dict[str, str]] = None,
        hidden_z: float = -5.0,
        defect_yaw_offset_rad: float = 0.45,
        tiago_carry_offset: Sequence[float] = (0.38, 0.0, 0.88),
        shuttle_z_offset: float = 0.06,
        bridge_z_offset: float = 0.06,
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
        self.bridge_z_offset = float(bridge_z_offset)

        self.workpieces: Dict[str, WorkpieceRecord] = {}
        self.active_part_id: Optional[str] = None

        self.tiago_pose: Optional[Pose4D] = None
        self.left_shuttle_pose: Optional[Pose4D] = None
        self.right_shuttle_pose: Optional[Pose4D] = None
        self.bridge_pose: Optional[Pose4D] = None

    @staticmethod
    def canonicalize_holder(holder: str) -> str:
        norm = (holder or '').strip().lower()
        return HOLDER_ALIASES.get(norm, norm)

    def update_tiago_pose(self, x: float, y: float, z: float, yaw: float) -> None:
        self.tiago_pose = (float(x), float(y), float(z), float(yaw))

    def update_left_shuttle_pose(self, x: float, y: float, z: float, yaw: float) -> None:
        self.left_shuttle_pose = (float(x), float(y), float(z), float(yaw))

    def update_right_shuttle_pose(self, x: float, y: float, z: float, yaw: float) -> None:
        self.right_shuttle_pose = (float(x), float(y), float(z), float(yaw))

    def update_bridge_pose(self, x: float, y: float, z: float, yaw: float) -> None:
        self.bridge_pose = (float(x), float(y), float(z), float(yaw))

    def resolve_holder_pose(self, holder: str) -> Pose4D:
        """Compute current world pose (x, y, z, yaw) for a static or dynamic holder."""
        canon = self.canonicalize_holder(holder)

        if canon == 'tiago':
            if self.tiago_pose is not None:
                tx, ty, tz, tyaw = self.tiago_pose
                dx, dy, dz = self.tiago_carry_offset
                cos_y = math.cos(tyaw)
                sin_y = math.sin(tyaw)
                wx = tx + dx * cos_y - dy * sin_y
                wy = ty + dx * sin_y + dy * cos_y
                wz = tz + dz
                return (wx, wy, wz, tyaw)
            return self.anchors['stock']

        if canon == 'left_shuttle':
            if self.left_shuttle_pose is not None:
                sx, sy, sz, syaw = self.left_shuttle_pose
                return (sx, sy, sz + self.shuttle_z_offset, syaw)
            return self.anchors['left_slot_1']

        if canon == 'right_shuttle':
            if self.right_shuttle_pose is not None:
                sx, sy, sz, syaw = self.right_shuttle_pose
                return (sx, sy, sz + self.shuttle_z_offset, syaw)
            return self.anchors['right_slot_1']

        if canon == 'montrac_bridge':
            if self.bridge_pose is not None:
                bx, by, bz, byaw = self.bridge_pose
                return (bx, by, bz + self.bridge_z_offset, byaw)
            return self.anchors['bridge_default']

        if canon in self.anchors:
            return self.anchors[canon]

        return self.anchors['stock']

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
            self.active_part_id = None
            return True, 'Cleared all workpieces and hid Gazebo visual variants', None

        if not part_id:
            return False, 'part_id is required', None

        if cmd in ('SPAWN_STOCK', 'SPAWN'):
            canon_holder = self.canonicalize_holder(holder or 'stock')
            rec = WorkpieceRecord(
                part_id=part_id,
                batch_id=batch_id,
                stage=(stage or 'RAW_STOCK').upper(),
                holder=canon_holder,
                quality_status=(quality_status or 'PENDING').upper(),
                simulated_defect=bool(simulated_defect),
                defect_type=defect_type or ('SURFACE_MISALIGNMENT' if simulated_defect else ''),
                rework_count=0,
                pose=self.resolve_holder_pose(canon_holder),
            )
            self.workpieces[part_id] = rec
            self.active_part_id = part_id
            return True, f'Spawned {part_id} at {canon_holder}', rec

        rec = self.workpieces.get(part_id)
        if rec is None:
            # Implicitly register if an external station updates an unknown part_id
            canon_holder = self.canonicalize_holder(holder or 'stock')
            rec = WorkpieceRecord(
                part_id=part_id,
                batch_id=batch_id,
                stage=(stage or 'RAW_STOCK').upper(),
                holder=canon_holder,
                quality_status=(quality_status or 'PENDING').upper(),
                simulated_defect=bool(simulated_defect),
                defect_type=defect_type,
                pose=self.resolve_holder_pose(canon_holder),
            )
            self.workpieces[part_id] = rec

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

        rec.pose = self.resolve_holder_pose(rec.holder)
        return True, f'Executed {cmd} on {part_id} (holder={rec.holder}, stage={rec.stage})', rec

    def refresh_active_pose(self) -> Optional[WorkpieceRecord]:
        """Recompute the active workpiece pose from its current holder."""
        if not self.active_part_id or self.active_part_id not in self.workpieces:
            return None
        rec = self.workpieces[self.active_part_id]
        rec.pose = self.resolve_holder_pose(rec.holder)
        return rec

    def compute_gazebo_variant_poses(self) -> Dict[str, Pose4D]:
        """Return target poses for all 4 Gazebo preloaded visual variant models.

        The active variant sits at the active workpiece pose (with `+0.45 rad` yaw
        offset if defective) while all inactive variants are hidden at `z = hidden_z`.
        """
        hidden_pose: Pose4D = (0.0, 0.0, self.hidden_z, 0.0)
        targets: Dict[str, Pose4D] = {
            model_name: hidden_pose for model_name in self.variant_models.values()
        }

        active = self.refresh_active_pose()
        if active is None:
            return targets

        variant_key = self.select_visual_variant_key(active)
        active_model = self.variant_models[variant_key]
        x, y, z, yaw = active.pose
        if variant_key == 'defect':
            yaw += self.defect_yaw_offset_rad
        targets[active_model] = (x, y, z, yaw)
        return targets

    def get_all_states_list(self) -> List[Dict[str, object]]:
        self.refresh_active_pose()
        return [rec.to_dict() for rec in self.workpieces.values()]
