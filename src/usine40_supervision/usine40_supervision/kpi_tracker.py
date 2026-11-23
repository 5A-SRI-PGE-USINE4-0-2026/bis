"""Pure-Python Industry 4.0 KPI (OEE/TRS) and traceability engine.

Zero ROS 2 dependencies. Supports an injectable monotonic clock function for
deterministic unit testing of availability, performance, quality, OEE/TRS,
cadence, average cycle time, WIP, and structured traceability events.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import json
import time
from typing import Any, Callable, Dict, List, Optional


DOWNTIME_STATES = {'PAUSED', 'ESTOP', 'FAULT'}


@dataclass
class KpiSnapshot:
    """Point-in-time Industry 4.0 KPI metrics matching `usine40_interfaces/msg/CellKpi`."""

    line_state: str
    active_batch_id: str
    target_quantity: int
    parts_started: int
    parts_completed: int
    parts_conforming_first_pass: int
    parts_reworked: int
    parts_scrapped: int
    wip_count: int
    availability_ratio: float
    performance_ratio: float
    quality_ratio: float
    oee_trs: float
    conformity_rate: float
    cadence_parts_per_hour: float
    avg_cycle_time_sec: float
    elapsed_sec: float
    downtime_sec: float
    operating_time_sec: float
    current_step_description: str
    active_plan_json: str

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


class CellKpiTracker:
    """Real-time Industry 4.0 OEE/TRS & structured traceability tracker."""

    def __init__(
        self,
        ideal_cycle_time_sec: float = 45.0,
        clock_fn: Callable[[], float] = time.monotonic,
        max_trace_events: int = 500,
    ) -> None:
        if ideal_cycle_time_sec <= 0.0:
            raise ValueError('ideal_cycle_time_sec must be strictly positive')
        self.ideal_cycle_time_sec = float(ideal_cycle_time_sec)
        self._clock = clock_fn
        self._max_trace_events = max(10, int(max_trace_events))
        self.reset()

    def reset(self) -> None:
        """Reset all counters, timers, active plan, and traceability buffer."""
        self.line_state: str = 'IDLE'
        self.active_batch_id: str = ''
        self.target_quantity: int = 0
        self.parts_started: int = 0
        self.parts_completed: int = 0
        self.parts_conforming_first_pass: int = 0
        self.parts_reworked: int = 0
        self.parts_scrapped: int = 0
        self.current_step_description: str = 'Cell idle — awaiting production order'
        self.active_plan_json: str = '{}'

        self._batch_start_ts: Optional[float] = None
        self._batch_end_ts: Optional[float] = None
        self._downtime_start_ts: Optional[float] = None
        self._accumulated_downtime_sec: float = 0.0
        self._part_start_ts: Dict[str, float] = {}
        self._part_cycle_times: List[float] = []
        self._event_seq: int = 0
        self.traceability_events: List[Dict[str, Any]] = []

    # ------------------------------------------------------------------
    # Batch & line lifecycle
    # ------------------------------------------------------------------

    def start_batch(self, batch_id: str, target_quantity: int, source: str = 'manual') -> Dict[str, Any]:
        now = self._clock()
        self.active_batch_id = batch_id
        self.target_quantity = max(0, int(target_quantity))
        self.parts_started = 0
        self.parts_completed = 0
        self.parts_conforming_first_pass = 0
        self.parts_reworked = 0
        self.parts_scrapped = 0
        self._part_start_ts.clear()
        self._part_cycle_times.clear()

        self._batch_start_ts = now
        self._batch_end_ts = None
        self._downtime_start_ts = None
        self._accumulated_downtime_sec = 0.0
        self.line_state = 'RUNNING'
        self.current_step_description = f'Starting batch {batch_id} (qty={self.target_quantity})'

        return self.record_event(
            event_type='BATCH_STARTED',
            station_id='orchestrator',
            status='RUNNING',
            details={'quantity': self.target_quantity, 'source': source},
        )

    def set_line_state(self, new_state: str) -> None:
        """Transition line state while accurately accounting for pause/E-Stop downtime."""
        state = (new_state or 'IDLE').strip().upper()
        now = self._clock()

        if self._batch_start_ts is not None and self._batch_end_ts is None:
            entering_downtime = state in DOWNTIME_STATES
            currently_in_downtime = self._downtime_start_ts is not None
            if entering_downtime and not currently_in_downtime:
                self._downtime_start_ts = now
            elif not entering_downtime and currently_in_downtime:
                self._accumulated_downtime_sec += max(0.0, now - self._downtime_start_ts)
                self._downtime_start_ts = None

        self.line_state = state

    def finish_batch(self, final_state: str = 'COMPLETED') -> Dict[str, Any]:
        now = self._clock()
        if self._downtime_start_ts is not None:
            self._accumulated_downtime_sec += max(0.0, now - self._downtime_start_ts)
            self._downtime_start_ts = None
        if self._batch_start_ts is not None and self._batch_end_ts is None:
            self._batch_end_ts = now
        self.line_state = final_state.strip().upper()
        self.current_step_description = f'Batch {self.active_batch_id} {self.line_state.lower()}'
        snap = self.snapshot()
        return self.record_event(
            event_type='BATCH_FINISHED',
            station_id='orchestrator',
            status=self.line_state,
            details={
                'parts_completed': snap.parts_completed,
                'parts_reworked': snap.parts_reworked,
                'parts_scrapped': snap.parts_scrapped,
                'oee_trs': round(snap.oee_trs, 4),
                'conformity_rate': round(snap.conformity_rate, 4),
            },
        )

    def set_current_step(self, description: str) -> None:
        self.current_step_description = description

    def set_active_plan(self, plan_payload: Dict[str, Any]) -> None:
        self.active_plan_json = json.dumps(plan_payload, ensure_ascii=False)

    # ------------------------------------------------------------------
    # Per-part lifecycle
    # ------------------------------------------------------------------

    def start_part(self, part_id: str) -> None:
        now = self._clock()
        if part_id not in self._part_start_ts:
            self._part_start_ts[part_id] = now
            self.parts_started += 1

    def record_part_completed(self, part_id: str, reworked: bool = False) -> float:
        """Record a conforming finished part delivered to Expedition."""
        now = self._clock()
        start_ts = self._part_start_ts.pop(part_id, None)
        cycle_time = max(0.0, now - start_ts) if start_ts is not None else self.ideal_cycle_time_sec
        self._part_cycle_times.append(cycle_time)
        self.parts_completed += 1
        if reworked:
            self.parts_reworked += 1
        else:
            self.parts_conforming_first_pass += 1
        return cycle_time

    def record_part_scrapped(self, part_id: str) -> float:
        """Record a non-conforming scrapped part."""
        now = self._clock()
        start_ts = self._part_start_ts.pop(part_id, None)
        cycle_time = max(0.0, now - start_ts) if start_ts is not None else self.ideal_cycle_time_sec
        self._part_cycle_times.append(cycle_time)
        self.parts_scrapped += 1
        return cycle_time

    # ------------------------------------------------------------------
    # Traceability
    # ------------------------------------------------------------------

    def record_event(
        self,
        event_type: str,
        part_id: str = '',
        station_id: str = 'orchestrator',
        status: str = 'INFO',
        details: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        self._event_seq += 1
        record: Dict[str, Any] = {
            'event_id': self._event_seq,
            'timestamp_utc': datetime.now(timezone.utc).isoformat(),
            'batch_id': self.active_batch_id,
            'part_id': part_id,
            'station_id': station_id,
            'event_type': event_type,
            'status': status,
            'details': details or {},
        }
        self.traceability_events.append(record)
        if len(self.traceability_events) > self._max_trace_events:
            self.traceability_events = self.traceability_events[-self._max_trace_events :]
        return record

    # ------------------------------------------------------------------
    # Real-time KPI computation
    # ------------------------------------------------------------------

    def snapshot(self) -> KpiSnapshot:
        now = self._clock()
        if self._batch_start_ts is None:
            elapsed_sec = 0.0
            downtime_sec = 0.0
        else:
            end_ref = self._batch_end_ts if self._batch_end_ts is not None else now
            elapsed_sec = max(0.0, end_ref - self._batch_start_ts)
            live_downtime = (
                max(0.0, end_ref - self._downtime_start_ts)
                if self._downtime_start_ts is not None
                else 0.0
            )
            downtime_sec = min(elapsed_sec, self._accumulated_downtime_sec + live_downtime)

        operating_time_sec = max(0.0, elapsed_sec - downtime_sec)
        total_evaluated = self.parts_completed + self.parts_scrapped
        wip_count = max(0, self.parts_started - total_evaluated)

        # Availability (A)
        if elapsed_sec > 0.0:
            availability_ratio = max(0.0, min(1.0, operating_time_sec / elapsed_sec))
        else:
            availability_ratio = 0.0 if self.line_state in DOWNTIME_STATES else 1.0

        # Performance (P)
        if operating_time_sec > 0.0 and total_evaluated > 0:
            raw_perf = (self.ideal_cycle_time_sec * total_evaluated) / operating_time_sec
            performance_ratio = max(0.0, min(1.0, raw_perf))
        else:
            performance_ratio = 0.0

        # Quality (Q) & Conformity rate
        if total_evaluated > 0:
            quality_ratio = max(0.0, min(1.0, self.parts_completed / float(total_evaluated)))
            conformity_rate = quality_ratio
        else:
            quality_ratio = 1.0
            conformity_rate = 1.0

        # OEE / TRS = A * P * Q
        oee_trs = availability_ratio * performance_ratio * quality_ratio

        # Cadence (conforming parts per hour) & mean cycle time
        cadence_parts_per_hour = (
            (self.parts_completed * 3600.0) / elapsed_sec if elapsed_sec > 0.0 else 0.0
        )
        avg_cycle_time_sec = (
            sum(self._part_cycle_times) / len(self._part_cycle_times)
            if self._part_cycle_times
            else 0.0
        )

        return KpiSnapshot(
            line_state=self.line_state,
            active_batch_id=self.active_batch_id,
            target_quantity=self.target_quantity,
            parts_started=self.parts_started,
            parts_completed=self.parts_completed,
            parts_conforming_first_pass=self.parts_conforming_first_pass,
            parts_reworked=self.parts_reworked,
            parts_scrapped=self.parts_scrapped,
            wip_count=wip_count,
            availability_ratio=availability_ratio,
            performance_ratio=performance_ratio,
            quality_ratio=quality_ratio,
            oee_trs=oee_trs,
            conformity_rate=conformity_rate,
            cadence_parts_per_hour=cadence_parts_per_hour,
            avg_cycle_time_sec=avg_cycle_time_sec,
            elapsed_sec=elapsed_sec,
            downtime_sec=downtime_sec,
            operating_time_sec=operating_time_sec,
            current_step_description=self.current_step_description,
            active_plan_json=self.active_plan_json,
        )
