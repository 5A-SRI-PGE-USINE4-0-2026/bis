"""Pure-Python fail-closed cell safety engine implementing ISO/TS 15066 & zone interlocks.

This module has ZERO ROS 2 dependencies so it can be thoroughly unit-tested
independently of Gazebo and ROS middleware.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from typing import Dict, List, Optional, Sequence, Set, Tuple
import uuid


Pose4D = Tuple[float, float, float, float]

CANONICAL_ZONES: Tuple[str, ...] = (
    'poste_a',
    'poste_b',
    'staubli',
    'montrac_left',
    'montrac_right',
    'tiago',
)

ACTIVE_STATION_STATES: Set[str] = {
    'BUSY',
    'EXECUTING',
    'MOVING',
    'RUNNING',
    'ACTIVE',
    'IN_PROGRESS',
}

IDLE_STATION_STATES: Set[str] = {
    'IDLE',
    'READY',
    'DONE',
    'COMPLETED',
    'STOPPED',
    'STANDBY',
}

FORBIDDEN_PLAN_KEYWORDS: Tuple[str, ...] = (
    'bypass_safety',
    'bypass safety',
    'disable_safety',
    'disable safety',
    'ignore_estop',
    'ignore estop',
    'override_estop',
    'move_joint_directly',
    'move joint directly',
    'ignore_human',
    'montrac_convey_a_to_b',
    'montrac_a_to_b',
)


@dataclass
class ZoneLock:
    """Active mutual-exclusion lock held on a physical cell zone."""

    zone: str
    requester: str
    action_type: str
    part_id: str
    token_id: str
    source: str = 'authorize'


@dataclass
class AuthorizationDecision:
    """Result returned by `CellSafetyEngine.authorize_action`."""

    authorized: bool
    reason: str
    token_id: str = ''
    acquired_zones: List[str] = field(default_factory=list)


@dataclass
class SafetySnapshot:
    """Immutable view of current cell safety status for ROS publishing & tests."""

    estop_active: bool
    cell_ready: bool
    human_in_collab_zone: bool
    human_distance_m: float
    tiago_speed_scale: float
    poste_a_interlock_clear: bool
    poste_b_interlock_clear: bool
    staubli_interlock_clear: bool
    montrac_interlock_clear: bool
    active_veto_reason: str
    active_locks: List[str]
    human_pose: Pose4D
    tiago_pose: Pose4D


class CellSafetyEngine:
    """Fail-closed safety supervisor for the Usine 4.0 collaborative cell."""

    def __init__(
        self,
        human_slow_radius_m: float = 2.2,
        human_stop_radius_m: float = 1.1,
        human_slow_speed_scale: float = 0.35,
        human_parked_pose: Sequence[float] = (-12.80, 2.00, 0.0, -1.5708),
        human_collab_pose: Sequence[float] = (-12.80, -1.60, 0.0, -1.5708),
        tiago_initial_pose: Sequence[float] = (-12.80, -1.20, 0.0, -1.5708),
    ) -> None:
        if human_stop_radius_m <= 0.0 or human_slow_radius_m <= human_stop_radius_m:
            raise ValueError(
                'ISO/TS 15066 radii must satisfy 0 < human_stop_radius_m < human_slow_radius_m'
            )
        self.human_slow_radius_m = float(human_slow_radius_m)
        self.human_stop_radius_m = float(human_stop_radius_m)
        self.human_slow_speed_scale = float(human_slow_speed_scale)
        self.human_parked_pose: Pose4D = self._to_pose4d(human_parked_pose)
        self.human_collab_pose: Pose4D = self._to_pose4d(human_collab_pose)

        self.estop_active: bool = False
        self.human_present: bool = False
        self.human_pose: Pose4D = self.human_parked_pose
        self.tiago_pose: Pose4D = self._to_pose4d(tiago_initial_pose)

        self._locks: Dict[str, ZoneLock] = {}
        self._tokens: Dict[str, List[str]] = {}

    @staticmethod
    def _to_pose4d(pose: Sequence[float]) -> Pose4D:
        vals = list(pose)
        while len(vals) < 4:
            vals.append(0.0)
        return (float(vals[0]), float(vals[1]), float(vals[2]), float(vals[3]))

    # ------------------------------------------------------------------
    # State updates
    # ------------------------------------------------------------------

    def set_estop(self, active: bool) -> None:
        """Activate or clear global fail-closed emergency stop."""
        self.estop_active = bool(active)
        if not self.estop_active:
            # E-Stop halted all active robots and shuttles; clear stale locks on deliberate reset.
            self._locks.clear()

    def set_human_presence(self, present: bool) -> Pose4D:
        """Move simulated operator into or out of the collaborative corridor."""
        self.human_present = bool(present)
        self.human_pose = self.human_collab_pose if self.human_present else self.human_parked_pose
        return self.human_pose

    def update_human_pose(self, x: float, y: float, z: float = 0.0, yaw: float = 0.0) -> None:
        self.human_pose = (float(x), float(y), float(z), float(yaw))

    def update_tiago_pose(self, x: float, y: float, z: float = 0.0, yaw: float = 0.0) -> None:
        self.tiago_pose = (float(x), float(y), float(z), float(yaw))

    def acquire_lock(
        self,
        zone: str,
        requester: str = 'manual',
        action_type: str = 'manual_lock',
        part_id: str = '',
        source: str = 'authorize',
    ) -> str:
        """Explicitly register a zone lock (primarily used internally and in tests)."""
        norm_zone = zone.strip().lower()
        if norm_zone not in CANONICAL_ZONES:
            raise ValueError(f'Unknown zone "{zone}"; expected one of {CANONICAL_ZONES}')
        token_id = f'tok-{uuid.uuid4().hex[:10]}'
        self._locks[norm_zone] = ZoneLock(
            zone=norm_zone,
            requester=requester,
            action_type=action_type,
            part_id=part_id,
            token_id=token_id,
            source=source,
        )
        self._tokens[token_id] = [norm_zone]
        return token_id

    def release_lock(self, zone_or_token: str) -> List[str]:
        """Release a zone lock by canonical zone name, composite target, or token ID."""
        key = (zone_or_token or '').strip()
        if not key:
            return []
        released: List[str] = []
        if key in self._tokens:
            for z in self._tokens.pop(key):
                if z in self._locks and self._locks[z].token_id == key:
                    del self._locks[z]
                    released.append(z)
            return released

        norm = key.lower()
        if norm == 'montrac':
            target_zones = ('montrac_left', 'montrac_right')
        else:
            target_zones = (norm,)

        for z in target_zones:
            if z in self._locks:
                tok = self._locks[z].token_id
                del self._locks[z]
                released.append(z)
                if tok in self._tokens:
                    self._tokens[tok] = [item for item in self._tokens[tok] if item != z]
                    if not self._tokens[tok]:
                        del self._tokens[tok]
        return released

    def release_all_locks(self) -> None:
        self._locks.clear()
        self._tokens.clear()

    def update_station_status(
        self,
        station_id: str,
        state: str,
        current_action: str = '',
        current_part_id: str = '',
    ) -> None:
        """Synchronize station-reported activity with active zone locks."""
        sid = (station_id or '').strip().lower()
        st = (state or '').strip().upper()
        act = (current_action or '').strip().lower()

        mapped_zones: List[str] = []
        if sid in ('poste_a', 'yaskawa_hc10dt_1'):
            mapped_zones = ['poste_a']
        elif sid in ('poste_b', 'yaskawa_hc10_1'):
            mapped_zones = ['poste_b']
        elif sid in ('staubli', 'staubli1'):
            mapped_zones = ['staubli']
        elif sid in ('tiago', 'tiago1'):
            mapped_zones = ['tiago']
        elif sid in ('montrac', 'montrac_sequencer'):
            if 'left' in act and 'right' not in act and 'staubli' not in act:
                mapped_zones = ['montrac_left']
            else:
                mapped_zones = ['montrac_right']
        elif sid == 'montrac_left':
            mapped_zones = ['montrac_left']
        elif sid == 'montrac_right':
            mapped_zones = ['montrac_right']

        if not mapped_zones:
            return

        if st in ACTIVE_STATION_STATES:
            for z in mapped_zones:
                if z not in self._locks:
                    self.acquire_lock(
                        zone=z,
                        requester=sid,
                        action_type=act or 'station_busy',
                        part_id=current_part_id,
                        source='station_status',
                    )
        elif st in IDLE_STATION_STATES:
            for z in mapped_zones:
                lock = self._locks.get(z)
                if lock is not None and lock.source == 'station_status':
                    self.release_lock(z)

    # ------------------------------------------------------------------
    # ISO/TS 15066 Speed & Separation Monitoring
    # ------------------------------------------------------------------

    def compute_human_distance_m(self) -> float:
        dx = self.human_pose[0] - self.tiago_pose[0]
        dy = self.human_pose[1] - self.tiago_pose[1]
        return float(math.hypot(dx, dy))

    def compute_tiago_speed_scale(self) -> float:
        """Compute ISO/TS 15066 speed scaling factor in {0.0, 0.35, 1.0}."""
        if self.estop_active:
            return 0.0
        dist = self.compute_human_distance_m()
        if dist < self.human_stop_radius_m:
            return 0.0
        if dist < self.human_slow_radius_m:
            return self.human_slow_speed_scale
        return 1.0

    # ------------------------------------------------------------------
    # Fail-Closed Authorization & Mutual-Exclusion Interlocks
    # ------------------------------------------------------------------

    def _classify_request(
        self,
        action_type: str,
        target_zone: str,
    ) -> Tuple[str, List[str], Set[str]]:
        """Map (action_type, target_zone) -> (category, zones_to_lock, conflicting_zones)."""
        act = (action_type or '').strip().lower()
        zone = (target_zone or '').strip().lower()

        if act in ('release', 'release_lock', 'unlock'):
            return ('release', [], set())

        if act in ('plan_approval', 'nl_plan_approval', 'approve_plan'):
            return ('plan_approval', [], set())

        if act in (
            'inspect',
            'zed_inspect',
            'zed_inspect_pre_op1',
            'zed_inspect_post_op1',
            'zed_qc_poste_b',
            'zed_qc_post_rework',
            'pre_op1',
            'post_op1',
            'op2_qc',
            'post_rework_qc',
        ):
            return ('inspection', [], set())

        # Reject any removed inter-bloc A <-> B conveyor/Montrac route fail-closed
        if act in (
            'montrac_a_to_b',
            'poste_a_to_poste_b',
            'convey_poste_a_to_poste_b',
            'montrac_convey_a_to_b',
        ) or zone in ('montrac_a_to_b', 'montrac_bridge'):
            return ('forbidden_interbloc_conveyor', [], set())

        # TIAGo mobile transport (checked BEFORE poste_a/poste_b zone fallbacks because
        # TIAGo handoff missions can pass target_zone='poste_a' or 'poste_b')
        if (
            'tiago' in act
            or act in (
                'pick_stock_deliver_poste_a',
                'pick_poste_a_deliver_poste_b',
                'transfer_poste_a_to_poste_b',
                'pick_bloc_a_deliver_bloc_b',
                'transfer_a_to_b',
                'pick_poste_b_deliver_expedition',
                'go_home',
                'go_waypoint',
                'transport',
                'tiago_move',
            )
            or zone in (
                'tiago',
                'corridor',
                'north_corridor',
                'corridor_center',
                'corridor_east',
                'corridor_west',
                'stock',
                'expedition',
                'poste_a_in',
                'poste_a_out',
                'poste_b_in',
                'poste_b_out',
            )
        ):
            conflicts: Set[str] = {'tiago'}
            if (
                'poste_a' in act
                or 'bloc_a' in act
                or act in ('tiago_transfer_a_to_b', 'tiago_transit_a_to_b', 'transfer_a_to_b')
                or zone in ('poste_a', 'poste_a_in', 'poste_a_out')
            ):
                conflicts.add('poste_a')
            if (
                'poste_b' in act
                or 'bloc_b' in act
                or act in ('tiago_transfer_a_to_b', 'tiago_transit_a_to_b', 'transfer_a_to_b')
                or zone in ('poste_b', 'poste_b_in', 'poste_b_out')
            ):
                conflicts.add('poste_b')
            return ('tiago', ['tiago'], conflicts)

        # Montrac right loop (intra-Bloc B: Poste B <-> Staubli / Zone B)
        if (
            act in (
                'montrac_b_to_staubli',
                'poste_b_to_staubli',
                'convey_poste_b_to_staubli',
                'montrac_convey_b_to_staubli',
                'montrac_rework_to_staubli',
                'montrac_staubli_to_b',
                'staubli_to_poste_b',
                'convey_staubli_to_poste_b',
                'montrac_convey_staubli_to_b',
                'montrac_rework_to_poste_b',
                'zone_b_blue_to_green',
                'convey_zone_b_blue_to_green',
                'zone_b_green_to_blue',
                'convey_zone_b_green_to_blue',
                'return_home_right',
                'convey_return_home_right',
                'right_slot_1_to_slot_3',
                'convey_right_slot_1_to_slot_3',
                'right_slot_3_to_slot_1',
                'convey_right_slot_3_to_slot_1',
            )
            or (
                'staubli' in act
                and ('montrac' in act or 'convey' in act or 'to_staubli' in act or 'staubli_to' in act)
            )
            or (('right' in act or 'zone_b' in act) and ('montrac' in act or 'convey' in act or 'slot' in act))
            or zone == 'montrac_right'
        ):
            return (
                'montrac_right',
                ['montrac_right'],
                {'poste_b', 'staubli', 'montrac_right'},
            )

        # Empty-shuttle home return across both independent rails (strictly empty, no part handoff)
        if act in ('return_home', 'convey_return_home') and zone not in ('montrac_left', 'montrac_right'):
            return (
                'montrac_home',
                ['montrac_left', 'montrac_right'],
                {'poste_a', 'poste_b', 'staubli', 'montrac_left', 'montrac_right'},
            )

        # Montrac left loop only (strictly intra-Bloc A / Zone A)
        if (
            act in (
                'montrac_left',
                'montrac_left_move',
                'return_home_left',
                'convey_return_home_left',
                'return_home',
                'convey_return_home',
                'zone_a_blue_to_green',
                'convey_zone_a_blue_to_green',
                'zone_a_green_to_blue',
                'convey_zone_a_green_to_blue',
                'left_slot_1_to_slot_3',
                'convey_left_slot_1_to_slot_3',
                'left_slot_3_to_slot_1',
                'convey_left_slot_3_to_slot_1',
                'poste_a_to_kuka',
                'convey_poste_a_to_kuka',
                'kuka_to_poste_a',
                'convey_kuka_to_poste_a',
            )
            or (('left' in act or 'zone_a' in act) and ('montrac' in act or 'convey' in act or 'slot' in act))
            or zone in ('montrac_left', 'montrac')
        ):
            return (
                'montrac_left',
                ['montrac_left'],
                {'poste_a', 'montrac_left'},
            )

        # Poste A manipulation
        if act in (
            'poste_a_op1',
            'op1_assemble_to_handoff',
            'op1_assemble_for_tiago',
            'op1_assemble_to_shuttle',
            'yaskawa_poste_a_op1',
            'poste_a_manipulation',
            'manipulation_poste_a',
        ) or zone == 'poste_a':
            return (
                'poste_a',
                ['poste_a'],
                {'poste_a', 'montrac_left'},
            )

        # Poste B manipulation
        if act in (
            'poste_b_op2',
            'op2_condition_and_stage',
            'op2_restage_from_shuttle',
            'op2_stage_for_rework',
            'stage_for_rework',
            'op2_final_unload',
            'yaskawa_poste_b_op2',
            'yaskawa_poste_b_recheck',
            'yaskawa_poste_b_unload',
            'poste_b_recheck',
            'poste_b_unload',
            'poste_b_manipulation',
            'manipulation_poste_b',
        ) or zone == 'poste_b':
            return (
                'poste_b',
                ['poste_b'],
                {'poste_b', 'montrac_right'},
            )

        # Staubli TX2 rework
        if act in (
            'staubli_rework',
            'rework_part',
            'staubli_manipulation',
        ) or zone == 'staubli':
            return (
                'staubli',
                ['staubli'],
                {'staubli', 'montrac_right'},
            )

        return ('unknown', [], set())

    def _validate_plan_payload(self, payload_json: str) -> Tuple[bool, str]:
        if not payload_json or not payload_json.strip():
            return True, 'Plan approved by safety supervisor'
        low = payload_json.lower()
        for kw in FORBIDDEN_PLAN_KEYWORDS:
            if kw in low:
                return False, f'FAIL_CLOSED: Forbidden safety-bypass directive detected ({kw})'
        try:
            data = json.loads(payload_json)
        except json.JSONDecodeError:
            return False, 'FAIL_CLOSED: Invalid JSON payload for plan_approval'

        if isinstance(data, dict):
            qty = data.get('quantity')
            if qty is not None and (not isinstance(qty, int) or qty < 1 or qty > 20):
                return False, f'FAIL_CLOSED: Quantity {qty} outside safe bounds [1..20]'
            actions = data.get('pddl_actions')
            if actions is not None and (not isinstance(actions, list) or len(actions) == 0):
                return False, 'FAIL_CLOSED: Candidate PDDL plan contains no executable actions'
        return True, 'Plan validated by fail-closed safety supervisor'

    def authorize_action(
        self,
        requester: str,
        action_type: str,
        target_zone: str,
        part_id: str = '',
        payload_json: str = '',
    ) -> AuthorizationDecision:
        """Evaluate an action request with strict fail-closed safety semantics."""
        category, zones_to_lock, conflicting_zones = self._classify_request(action_type, target_zone)

        # Handle lock release cleanup even if E-Stop is active, while staying fail-closed under E-Stop.
        if category == 'release':
            release_key = target_zone or payload_json
            if release_key:
                self.release_lock(release_key)
            if self.estop_active:
                return AuthorizationDecision(
                    authorized=False,
                    reason='FAIL_CLOSED: Global E-Stop is active (locks cleared)',
                )
            return AuthorizationDecision(
                authorized=True,
                reason=f'Released zone lock: {release_key}',
            )

        # 1. Strict fail-closed global E-Stop gate
        if self.estop_active:
            return AuthorizationDecision(
                authorized=False,
                reason='FAIL_CLOSED: Global E-Stop is active — all cell actions blocked',
            )

        # 2. Forbidden inter-bloc conveyor or unknown actions fail closed
        if category == 'forbidden_interbloc_conveyor':
            return AuthorizationDecision(
                authorized=False,
                reason=(
                    'FAIL_CLOSED: No conveyor/Montrac link exists between Bloc A and Bloc B — '
                    'TIAGo must perform inter-bloc A <-> B transport'
                ),
            )

        if category == 'unknown':
            return AuthorizationDecision(
                authorized=False,
                reason=f'FAIL_CLOSED: Unrecognized action_type="{action_type}" target_zone="{target_zone}"',
            )

        # 3. PlanSys2 / NL plan approval gate
        if category == 'plan_approval':
            valid, reason = self._validate_plan_payload(payload_json)
            if not valid:
                return AuthorizationDecision(authorized=False, reason=reason)
            return AuthorizationDecision(
                authorized=True,
                reason=reason,
                token_id=f'plan-{uuid.uuid4().hex[:10]}',
            )

        # 4. Passive perception inspection
        if category == 'inspection':
            return AuthorizationDecision(
                authorized=True,
                reason='Authorized passive vision inspection',
                token_id=f'insp-{uuid.uuid4().hex[:10]}',
            )

        # 5. ISO/TS 15066 Speed & Separation protective stop check for TIAGo
        if category == 'tiago':
            dist = self.compute_human_distance_m()
            scale = self.compute_tiago_speed_scale()
            if scale <= 0.0:
                return AuthorizationDecision(
                    authorized=False,
                    reason=(
                        f'FAIL_CLOSED: ISO/TS 15066 protective stop active '
                        f'(human distance {dist:.2f} m < {self.human_stop_radius_m:.2f} m)'
                    ),
                )

        # 6. Mutual-exclusion zone interlock verification
        req_zones_set = set(zones_to_lock)
        for conflict_zone in sorted(conflicting_zones):
            existing = self._locks.get(conflict_zone)
            if existing is None:
                continue
            # Allow idempotent re-entry for the exact same zone & same non-empty part_id
            # (e.g., orchestrator pre-authorizes and station action server double-checks).
            if (
                conflict_zone in req_zones_set
                and part_id
                and existing.part_id == part_id
            ):
                continue
            return AuthorizationDecision(
                authorized=False,
                reason=(
                    f'FAIL_CLOSED: Zone interlock conflict — "{conflict_zone}" is locked '
                    f'by {existing.requester} ({existing.action_type}, part={existing.part_id or "none"})'
                ),
            )

        # 7. Acquire requested zone locks atomically (preserving existing tokens on
        # idempotent same-part re-entry so the orchestrator's release_lock cleanly unlocks!)
        if zones_to_lock and part_id and all(
            z in self._locks and self._locks[z].part_id == part_id for z in zones_to_lock
        ):
            existing_token = self._locks[zones_to_lock[0]].token_id
            return AuthorizationDecision(
                authorized=True,
                reason=f'Authorized (re-entrant) {action_type} on zones {zones_to_lock}',
                token_id=existing_token,
                acquired_zones=list(zones_to_lock),
            )

        token_id = f'auth-{uuid.uuid4().hex[:10]}'
        newly_locked: List[str] = []
        for z in zones_to_lock:
            existing = self._locks.get(z)
            if existing is not None and part_id and existing.part_id == part_id:
                continue
            self._locks[z] = ZoneLock(
                zone=z,
                requester=requester or 'unknown',
                action_type=action_type,
                part_id=part_id,
                token_id=token_id,
                source='authorize',
            )
            newly_locked.append(z)
        if newly_locked:
            self._tokens[token_id] = newly_locked

        return AuthorizationDecision(
            authorized=True,
            reason=f'Authorized {action_type} on zones {zones_to_lock}',
            token_id=token_id,
            acquired_zones=list(zones_to_lock),
        )

    # ------------------------------------------------------------------
    # Status snapshot
    # ------------------------------------------------------------------

    def get_status_snapshot(self) -> SafetySnapshot:
        dist = self.compute_human_distance_m()
        speed_scale = self.compute_tiago_speed_scale()
        human_in_zone = bool(self.human_present or dist < self.human_slow_radius_m)

        locked_zones = set(self._locks.keys())
        poste_a_clear = (not self.estop_active) and ('montrac_left' not in locked_zones)
        poste_b_clear = (not self.estop_active) and ('montrac_right' not in locked_zones)
        staubli_clear = (not self.estop_active) and ('montrac_right' not in locked_zones)
        montrac_clear = (not self.estop_active) and not (
            {'poste_a', 'poste_b', 'staubli'} & locked_zones
        )

        veto_reasons: List[str] = []
        if self.estop_active:
            veto_reasons.append('GLOBAL_ESTOP_ACTIVE')
        elif speed_scale <= 0.0:
            veto_reasons.append(
                f'ISO_TS_15066_STOP (dist={dist:.2f}m < {self.human_stop_radius_m:.2f}m)'
            )
        elif speed_scale < 1.0:
            veto_reasons.append(
                f'ISO_TS_15066_REDUCED_SPEED (dist={dist:.2f}m, scale={speed_scale:.2f})'
            )

        cell_ready = (not self.estop_active) and (speed_scale > 0.0)
        active_lock_labels = sorted(
            f'{z}:{lock.requester}:{lock.action_type}' for z, lock in self._locks.items()
        )

        return SafetySnapshot(
            estop_active=self.estop_active,
            cell_ready=cell_ready,
            human_in_collab_zone=human_in_zone,
            human_distance_m=dist,
            tiago_speed_scale=speed_scale,
            poste_a_interlock_clear=poste_a_clear,
            poste_b_interlock_clear=poste_b_clear,
            staubli_interlock_clear=staubli_clear,
            montrac_interlock_clear=montrac_clear,
            active_veto_reason='; '.join(veto_reasons),
            active_locks=active_lock_labels,
            human_pose=self.human_pose,
            tiago_pose=self.tiago_pose,
        )
