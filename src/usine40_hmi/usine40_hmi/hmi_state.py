"""Pure-Python thread-safe state store and image encoder for Usine 4.0 HMI (Lot 7).

This module intentionally has ZERO ROS 2 (`rclpy`) dependencies so that all state
aggregation, JSON serialization, coordinate conversion, and image encoding logic
can be unit-tested cleanly offline with pytest.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import io
import json
import math
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Tuple

try:
    import cv2  # type: ignore
    import numpy as np  # type: ignore
except ImportError:  # pragma: no cover - optional runtime optimization
    cv2 = None
    np = None

try:
    from PIL import Image as PilImage, ImageDraw as PilImageDraw  # type: ignore
except ImportError:  # pragma: no cover - fallback when Pillow is unavailable
    PilImage = None
    PilImageDraw = None


# Minimal 1x1 dark-slate JPEG fallback if neither OpenCV nor Pillow is installed.
_MINIMAL_FALLBACK_JPEG = bytes([
    0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x10, 0x4A, 0x46, 0x49, 0x46, 0x00, 0x01,
    0x01, 0x01, 0x00, 0x48, 0x00, 0x48, 0x00, 0x00, 0xFF, 0xDB, 0x00, 0x43,
    0x00, 0x08, 0x06, 0x06, 0x07, 0x06, 0x05, 0x08, 0x07, 0x07, 0x07, 0x09,
    0x09, 0x08, 0x0A, 0x0C, 0x14, 0x0D, 0x0C, 0x0B, 0x0B, 0x0C, 0x19, 0x12,
    0x13, 0x0F, 0x14, 0x1D, 0x1A, 0x1F, 0x1E, 0x1D, 0x1A, 0x1C, 0x1C, 0x20,
    0x24, 0x2E, 0x27, 0x20, 0x22, 0x2C, 0x23, 0x1C, 0x1C, 0x28, 0x37, 0x29,
    0x2C, 0x30, 0x31, 0x34, 0x34, 0x34, 0x1F, 0x27, 0x39, 0x3D, 0x38, 0x32,
    0x3C, 0x2E, 0x33, 0x34, 0x32, 0xFF, 0xC0, 0x00, 0x0B, 0x08, 0x00, 0x01,
    0x00, 0x01, 0x01, 0x01, 0x11, 0x00, 0xFF, 0xC4, 0x00, 0x14, 0x00, 0x01,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x08, 0xFF, 0xC4, 0x00, 0x14, 0x10, 0x01, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0xFF, 0xDA, 0x00, 0x08, 0x01, 0x01, 0x00, 0x00, 0x3F, 0x00,
    0x37, 0xFF, 0xD9,
])

KNOWN_STATIONS = (
    'supervision',
    'tiago',
    'poste_a',
    'montrac',
    'poste_b',
    'staubli',
    'perception',
)


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Extract planar yaw (rad) from a 3D orientation quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _safe_float(value: Any, default: float = 0.0) -> float:
    try:
        out = float(value)
        if math.isnan(out) or math.isinf(out):
            return default
        return out
    except (TypeError, ValueError):
        return default


def make_placeholder_jpeg(
    camera_label: str,
    width: int = 640,
    height: int = 360,
    subtitle: str = 'En attente du flux ZED 2...',
) -> bytes:
    """Render an offline industrial placeholder JPEG frame when no camera frame arrived yet."""
    if PilImage is not None and PilImageDraw is not None:
        img = PilImage.new('RGB', (width, height), color=(14, 21, 34))
        draw = PilImageDraw.Draw(img)
        # Subtle grid lines
        for gx in range(40, width, 40):
            draw.line([(gx, 0), (gx, height)], fill=(23, 35, 54), width=1)
        for gy in range(40, height, 40):
            draw.line([(0, gy), (width, gy)], fill=(23, 35, 54), width=1)
        # Outer inspection frame & center ROI box
        draw.rectangle([12, 12, width - 12, height - 12], outline=(42, 65, 96), width=2)
        roi_w, roi_h = int(width * 0.42), int(height * 0.46)
        rx0, ry0 = (width - roi_w) // 2, (height - roi_h) // 2
        draw.rectangle([rx0, ry0, rx0 + roi_w, ry0 + roi_h], outline=(56, 189, 248), width=2)
        # Crosshair
        cx, cy = width // 2, height // 2
        draw.line([(cx - 18, cy), (cx + 18, cy)], fill=(56, 189, 248), width=1)
        draw.line([(cx, cy - 18), (cx, cy + 18)], fill=(56, 189, 248), width=1)
        # Header bar and text
        draw.rectangle([14, 14, width - 14, 46], fill=(19, 30, 48))
        draw.text((24, 24), f'ZED 2  |  {camera_label.upper()}  |  STANDBY', fill=(226, 232, 240))
        draw.text((rx0 + 10, ry0 + roi_h + 12), subtitle, fill=(148, 163, 184))
        buf = io.BytesIO()
        img.save(buf, format='JPEG', quality=82)
        return buf.getvalue()

    if cv2 is not None and np is not None:  # pragma: no cover
        frame = np.full((height, width, 3), (34, 21, 14), dtype=np.uint8)
        cv2.rectangle(frame, (12, 12), (width - 12, height - 12), (96, 65, 42), 2)
        cv2.putText(
            frame,
            f'ZED 2 | {camera_label.upper()} | STANDBY',
            (24, 42),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (240, 232, 226),
            2,
        )
        ok, encoded = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 82])
        if ok:
            return encoded.tobytes()

    return _MINIMAL_FALLBACK_JPEG


def make_placeholder_svg(camera_label: str, subtitle: str = 'En attente du flux ZED 2...') -> str:
    """Render a crisp inline SVG placeholder for tooling or SVG-requested camera routes."""
    safe_label = camera_label.replace('&', '&amp;').replace('<', '&lt;').upper()
    safe_sub = subtitle.replace('&', '&amp;').replace('<', '&lt;')
    return (
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 640 360">'
        '<rect width="640" height="360" fill="#0e1522"/>'
        '<rect x="12" y="12" width="616" height="336" fill="none" stroke="#2a4160" stroke-width="2"/>'
        '<rect x="185" y="97" width="270" height="166" fill="none" stroke="#38bdf8" stroke-dasharray="8 4" stroke-width="2"/>'
        '<line x1="302" y1="180" x2="338" y2="180" stroke="#38bdf8" stroke-width="1.5"/>'
        '<line x1="320" y1="162" x2="320" y2="198" stroke="#38bdf8" stroke-width="1.5"/>'
        f'<text x="26" y="38" fill="#e2e8f0" font-family="monospace" font-size="16">ZED 2 | {safe_label} | STANDBY</text>'
        f'<text x="320" y="294" text-anchor="middle" fill="#94a3b8" font-family="sans-serif" font-size="14">{safe_sub}</text>'
        '</svg>'
    )


def encode_ros_image_to_jpeg(
    width: int,
    height: int,
    encoding: str,
    data: bytes,
    step: int = 0,
    quality: int = 80,
) -> Optional[bytes]:
    """Encode raw ROS `sensor_msgs/Image` pixel bytes into JPEG bytes.

    Supports `rgb8`, `bgr8`, `rgba8`, `bgra8`, `mono8`, and `16UC1`/`mono16`.
    Uses OpenCV when available and falls back seamlessly to Pillow (pure-bytes,
    zero numpy dependency).
    """
    if width <= 0 or height <= 0 or not data:
        return None

    enc = (encoding or 'rgb8').strip().lower()
    raw = bytes(data)
    clamped_quality = max(20, min(95, int(quality)))

    # Fast path: OpenCV + NumPy if installed
    if cv2 is not None and np is not None:  # pragma: no cover - tested via PIL path offline
        try:
            if enc in ('rgb8', 'bgr8'):
                channels = 3
                row_bytes = step if step > 0 else width * channels
                arr = np.frombuffer(raw, dtype=np.uint8)
                if arr.size < height * row_bytes:
                    return None
                img = arr[: height * row_bytes].reshape((height, row_bytes))[:, : width * channels]
                img = img.reshape((height, width, channels))
                if enc == 'rgb8':
                    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            elif enc in ('rgba8', 'bgra8'):
                channels = 4
                row_bytes = step if step > 0 else width * channels
                arr = np.frombuffer(raw, dtype=np.uint8)
                if arr.size < height * row_bytes:
                    return None
                img = arr[: height * row_bytes].reshape((height, row_bytes))[:, : width * channels]
                img = img.reshape((height, width, channels))
                code = cv2.COLOR_RGBA2BGR if enc == 'rgba8' else cv2.COLOR_BGRA2BGR
                img = cv2.cvtColor(img, code)
            elif enc in ('mono8', '8uc1'):
                row_bytes = step if step > 0 else width
                arr = np.frombuffer(raw, dtype=np.uint8)
                if arr.size < height * row_bytes:
                    return None
                img = arr[: height * row_bytes].reshape((height, row_bytes))[:, :width]
            else:
                return None
            ok, encoded = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), clamped_quality])
            return encoded.tobytes() if ok else None
        except Exception:
            pass

    # Pure Pillow path (zero numpy required)
    if PilImage is not None:
        try:
            if enc == 'rgb8':
                stride = step if step > 0 else width * 3
                if len(raw) < height * stride:
                    return None
                pil_img = PilImage.frombytes('RGB', (width, height), raw, 'raw', 'RGB', stride, 1)
            elif enc == 'bgr8':
                stride = step if step > 0 else width * 3
                if len(raw) < height * stride:
                    return None
                pil_img = PilImage.frombytes('RGB', (width, height), raw, 'raw', 'BGR', stride, 1)
            elif enc == 'rgba8':
                stride = step if step > 0 else width * 4
                if len(raw) < height * stride:
                    return None
                pil_img = PilImage.frombytes('RGBA', (width, height), raw, 'raw', 'RGBA', stride, 1).convert('RGB')
            elif enc == 'bgra8':
                stride = step if step > 0 else width * 4
                if len(raw) < height * stride:
                    return None
                pil_img = PilImage.frombytes('RGBA', (width, height), raw, 'raw', 'BGRA', stride, 1).convert('RGB')
            elif enc in ('mono8', '8uc1'):
                stride = step if step > 0 else width
                if len(raw) < height * stride:
                    return None
                pil_img = PilImage.frombytes('L', (width, height), raw, 'raw', 'L', stride, 1).convert('RGB')
            elif enc in ('mono16', '16uc1'):
                stride = step if step > 0 else width * 2
                if len(raw) < height * stride:
                    return None
                pil_img = PilImage.frombytes('I;16', (width, height), raw, 'raw', 'I;16', stride, 1)
                pil_img = pil_img.point(lambda p: p * (1.0 / 256.0)).convert('L').convert('RGB')
            else:
                return None

            buf = io.BytesIO()
            pil_img.save(buf, format='JPEG', quality=clamped_quality)
            return buf.getvalue()
        except Exception:
            return None

    return None


@dataclass
class CameraFrameSlot:
    """Latest JPEG frame and metadata for one ZED 2 camera."""

    camera_id: str
    jpeg_bytes: bytes
    is_placeholder: bool = True
    frame_count: int = 0
    width: int = 640
    height: int = 360
    updated_at: float = 0.0


class HmiStateStore:
    """Thread-safe telemetry store aggregating all Room 315 Usine 4.0 topics."""

    def __init__(self, traceability_max_events: int = 100) -> None:
        self._lock = threading.RLock()
        self._start_time = time.time()
        self._ros_connected = False
        self._traceability_max = max(10, int(traceability_max_events))

        self._kpi: Dict[str, Any] = {
            'line_state': 'IDLE',
            'active_batch_id': '',
            'target_quantity': 0,
            'parts_started': 0,
            'parts_completed': 0,
            'parts_conforming_first_pass': 0,
            'parts_reworked': 0,
            'parts_scrapped': 0,
            'wip_count': 0,
            'availability_ratio': 1.0,
            'performance_ratio': 0.0,
            'quality_ratio': 1.0,
            'oee_trs': 0.0,
            'conformity_rate': 100.0,
            'cadence_parts_per_hour': 0.0,
            'avg_cycle_time_sec': 0.0,
            'elapsed_sec': 0.0,
            'current_step_description': 'Cellule prête — en attente d’ordre de fabrication',
            'active_plan_json': '[]',
            'updated_at': 0.0,
        }
        self._active_plan: List[Dict[str, Any]] = []

        self._safety: Dict[str, Any] = {
            'estop_active': False,
            'cell_ready': True,
            'human_in_collab_zone': False,
            'human_distance_m': 99.0,
            'tiago_speed_scale': 1.0,
            'poste_a_interlock_clear': True,
            'poste_b_interlock_clear': True,
            'staubli_interlock_clear': True,
            'montrac_interlock_clear': True,
            'active_veto_reason': '',
            'active_locks': [],
            'updated_at': 0.0,
        }

        # Defaults aligned with INTERFACE_CONTRACT.md coordinates
        self._human_pose: Dict[str, float] = {
            'x': -12.80,
            'y': 2.00,
            'z': 0.0,
            'yaw': -1.5708,
            'updated_at': 0.0,
        }
        self._tiago_pose: Dict[str, float] = {
            'x': -12.80,
            'y': -1.20,
            'z': 0.0,
            'yaw': -1.5708,
            'updated_at': 0.0,
        }
        self._tiago_cmd_vel: Dict[str, float] = {
            'linear_x': 0.0,
            'angular_z': 0.0,
            'updated_at': 0.0,
        }
        self._robot_joints: Dict[str, Dict[str, Any]] = {
            'poste_a': {'joints_deg': [0.0] * 6, 'updated_at': 0.0},
            'poste_b': {'joints_deg': [0.0] * 6, 'updated_at': 0.0},
            'staubli': {'joints_deg': [0.0] * 6, 'updated_at': 0.0},
            'tiago': {
                'joints_deg': [44.1, 60.7, -75.7, 132.9, 52.3, -71.7, -49.9],
                'torso_lift_m': 0.34,
                'gripper_opening_m': 0.064,
                'updated_at': 0.0,
            },
        }

        self._stations: Dict[str, Dict[str, Any]] = {
            sid: {
                'station_id': sid,
                'state': 'IDLE',
                'current_action': '',
                'current_part_id': '',
                'progress': 0.0,
                'detail': 'En attente',
                'updated_at': 0.0,
            }
            for sid in KNOWN_STATIONS
        }

        self._shuttles: Dict[str, Dict[str, Any]] = {
            'left': {
                'side': 'left',
                'name': 'L1',
                'mode': 'WAITING',
                'current_segment': 'DZI1L',
                's': 0.0,
                'x': -10.3201,
                'y': -3.8648,
                'z': 0.8393,
                'yaw': 3.1404,
                'speed': 0.0,
                'reached_target_slot': '',
                'updated_at': 0.0,
            },
            'right': {
                'side': 'right',
                'name': 'R1',
                'mode': 'WAITING',
                'current_segment': 'DZI1R',
                's': 0.0,
                'x': -14.9498,
                'y': -3.8561,
                'z': 0.8393,
                'yaw': 3.1398,
                'speed': 0.0,
                'reached_target_slot': '',
                'updated_at': 0.0,
            },
        }
        self._shuttles_by_key: Dict[str, Dict[str, Any]] = {}

        self._workpieces: List[Dict[str, Any]] = []

        self._inspections: Dict[str, Dict[str, Any]] = {
            'poste_a': self._empty_inspection('poste_a'),
            'poste_b': self._empty_inspection('poste_b'),
        }

        self._traceability: Deque[Dict[str, Any]] = deque(maxlen=self._traceability_max)
        self._latest_nl_proposal: Optional[Dict[str, Any]] = None
        self._nl_proposals_history: Deque[Dict[str, Any]] = deque(maxlen=15)

        self._cameras: Dict[str, CameraFrameSlot] = {
            'poste_a': CameraFrameSlot(
                camera_id='poste_a',
                jpeg_bytes=make_placeholder_jpeg('Poste A — HC10DT'),
                is_placeholder=True,
            ),
            'poste_b': CameraFrameSlot(
                camera_id='poste_b',
                jpeg_bytes=make_placeholder_jpeg('Poste B — Contrôle Qualité'),
                is_placeholder=True,
            ),
        }

    @staticmethod
    def _empty_inspection(station_id: str) -> Dict[str, Any]:
        return {
            'station_id': station_id,
            'inspection_phase': '',
            'part_id': '',
            'part_detected': False,
            'orientation_ok': False,
            'conforming': False,
            'defect_type': '',
            'confidence': 0.0,
            'orientation_deg': 0.0,
            'red_ratio': 0.0,
            'green_ratio': 0.0,
            'estimated_position': {'x': 0.0, 'y': 0.0, 'z': 0.0},
            'summary': 'Aucune inspection réalisée',
            'updated_at': 0.0,
        }

    def set_ros_connected(self, connected: bool) -> None:
        with self._lock:
            self._ros_connected = bool(connected)

    @staticmethod
    def parse_active_plan(raw_json: str, line_state: str = '') -> List[Dict[str, Any]]:
        """Parse `CellKpi.active_plan_json` into a normalized list of plan step dicts."""
        if not raw_json:
            return []
        try:
            parsed = json.loads(raw_json)
        except (TypeError, json.JSONDecodeError):
            return []

        completed_steps: Optional[int] = None
        if isinstance(parsed, dict):
            steps = parsed.get('steps') or parsed.get('actions') or parsed.get('plan') or []
            if not isinstance(steps, list):
                return []
            comp_raw = parsed.get('completed_steps')
            if isinstance(comp_raw, (int, float)):
                completed_steps = max(0, int(comp_raw))
        elif isinstance(parsed, list):
            steps = parsed
        else:
            return []

        line_up = (line_state or '').strip().upper()
        normalized: List[Dict[str, Any]] = []
        for idx, item in enumerate(steps):
            if isinstance(item, dict):
                act = str(
                    item.get('action_name')
                    or item.get('action')
                    or item.get('name')
                    or item.get('raw_action')
                    or item.get('pddl')
                    or f'step_{idx + 1}'
                )
                if item.get('status') is not None and str(item.get('status')).strip():
                    st_val = str(item.get('status')).strip().lower()
                elif completed_steps is not None or line_up:
                    done_n = completed_steps if completed_steps is not None else 0
                    if line_up == 'COMPLETED' or idx < done_n:
                        st_val = 'done'
                    elif idx == done_n and line_up in ('ESTOP', 'FAULT', 'ERROR'):
                        st_val = 'error'
                    elif idx == done_n and line_up in ('RUNNING', 'PAUSED'):
                        st_val = 'active'
                    else:
                        st_val = 'pending'
                else:
                    st_val = 'pending'
                normalized.append({
                    'index': item.get('index', idx),
                    'action': act,
                    'status': st_val,
                    'station': str(item.get('station') or item.get('actor') or ''),
                    'part_id': str(item.get('part_id', '')),
                    'detail': str(item.get('detail') or item.get('description') or item.get('raw_action') or ''),
                })
            else:
                normalized.append({
                    'index': idx,
                    'action': str(item),
                    'status': 'pending',
                    'station': '',
                    'part_id': '',
                    'detail': '',
                })
        return normalized

    def update_kpi(self, data: Dict[str, Any]) -> None:
        now = time.time()
        with self._lock:
            self._ros_connected = True
            raw_plan = str(data.get('active_plan_json', self._kpi['active_plan_json']))
            self._kpi.update({
                'line_state': str(data.get('line_state', self._kpi['line_state'])),
                'active_batch_id': str(data.get('active_batch_id', '')),
                'target_quantity': int(data.get('target_quantity', 0)),
                'parts_started': int(data.get('parts_started', 0)),
                'parts_completed': int(data.get('parts_completed', 0)),
                'parts_conforming_first_pass': int(data.get('parts_conforming_first_pass', 0)),
                'parts_reworked': int(data.get('parts_reworked', 0)),
                'parts_scrapped': int(data.get('parts_scrapped', 0)),
                'wip_count': int(data.get('wip_count', 0)),
                'availability_ratio': _safe_float(data.get('availability_ratio', 1.0)),
                'performance_ratio': _safe_float(data.get('performance_ratio', 0.0)),
                'quality_ratio': _safe_float(data.get('quality_ratio', 1.0)),
                'oee_trs': _safe_float(data.get('oee_trs', 0.0)),
                'conformity_rate': _safe_float(data.get('conformity_rate', 100.0)),
                'cadence_parts_per_hour': _safe_float(data.get('cadence_parts_per_hour', 0.0)),
                'avg_cycle_time_sec': _safe_float(data.get('avg_cycle_time_sec', 0.0)),
                'elapsed_sec': _safe_float(data.get('elapsed_sec', 0.0)),
                'current_step_description': str(data.get('current_step_description', '')),
                'active_plan_json': raw_plan,
                'updated_at': now,
            })
            self._active_plan = self.parse_active_plan(raw_plan, self._kpi['line_state'])

    def update_safety(self, data: Dict[str, Any]) -> None:
        now = time.time()
        with self._lock:
            self._ros_connected = True
            self._safety.update({
                'estop_active': bool(data.get('estop_active', False)),
                'cell_ready': bool(data.get('cell_ready', True)),
                'human_in_collab_zone': bool(data.get('human_in_collab_zone', False)),
                'human_distance_m': _safe_float(data.get('human_distance_m', 99.0), 99.0),
                'tiago_speed_scale': _safe_float(data.get('tiago_speed_scale', 1.0), 1.0),
                'poste_a_interlock_clear': bool(data.get('poste_a_interlock_clear', True)),
                'poste_b_interlock_clear': bool(data.get('poste_b_interlock_clear', True)),
                'staubli_interlock_clear': bool(data.get('staubli_interlock_clear', True)),
                'montrac_interlock_clear': bool(data.get('montrac_interlock_clear', True)),
                'active_veto_reason': str(data.get('active_veto_reason', '')),
                'active_locks': [str(item) for item in (data.get('active_locks') or [])],
                'updated_at': now,
            })

    def update_pose(self, target: str, x: float, y: float, z: float, yaw: float) -> None:
        now = time.time()
        pose = {
            'x': _safe_float(x),
            'y': _safe_float(y),
            'z': _safe_float(z),
            'yaw': _safe_float(yaw),
            'updated_at': now,
        }
        with self._lock:
            self._ros_connected = True
            if target == 'human':
                self._human_pose = pose
            elif target == 'tiago':
                self._tiago_pose = pose

    def update_robot_joints(self, robot_id: str, positions_rad: List[float]) -> None:
        key = robot_id.strip().lower()
        if not key:
            return
        now = time.time()
        deg = [round(math.degrees(_safe_float(v)), 2) for v in (positions_rad or [])[:6]]
        while len(deg) < 6:
            deg.append(0.0)
        with self._lock:
            self._ros_connected = True
            self._robot_joints[key] = {'joints_deg': deg, 'updated_at': now}

    def update_tiago_cmd_vel(self, linear_x: float, angular_z: float) -> None:
        now = time.time()
        with self._lock:
            self._ros_connected = True
            self._tiago_cmd_vel = {
                'linear_x': round(_safe_float(linear_x), 4),
                'angular_z': round(_safe_float(angular_z), 4),
                'updated_at': now,
            }

    def update_tiago_joints(self, names: List[str], positions_rad: List[float]) -> None:
        if not positions_rad:
            return
        now = time.time()
        with self._lock:
            self._ros_connected = True
            entry = dict(self._robot_joints.get('tiago', {}))
            if names and len(names) == len(positions_rad):
                by_name = {str(n): _safe_float(v) for n, v in zip(names, positions_rad)}
                if 'torso_lift_joint' in by_name:
                    entry['torso_lift_m'] = round(max(0.0, min(0.35, by_name['torso_lift_joint'])), 4)
                arm_vals = [by_name.get(f'arm_{idx}_joint') for idx in range(1, 8)]
                if any(v is not None for v in arm_vals):
                    prev = entry.get('joints_deg', [0.0] * 7)
                    entry['joints_deg'] = [
                        round(math.degrees(v), 2) if v is not None else prev[i]
                        for i, v in enumerate(arm_vals)
                    ]
                lf = by_name.get('gripper_left_finger_joint')
                rf = by_name.get('gripper_right_finger_joint')
                if lf is not None or rf is not None:
                    entry['gripper_opening_m'] = round(
                        max(0.0, (lf if lf is not None else 0.0) + (rf if rf is not None else (lf or 0.0))),
                        4,
                    )
            elif len(positions_rad) >= 8:
                entry['torso_lift_m'] = round(max(0.0, min(0.35, _safe_float(positions_rad[0]))), 4)
                entry['joints_deg'] = [round(math.degrees(_safe_float(v)), 2) for v in positions_rad[1:8]]
            entry['updated_at'] = now
            self._robot_joints['tiago'] = entry

    def update_station_status(self, data: Dict[str, Any]) -> None:
        station_id = str(data.get('station_id', '')).strip()
        if not station_id:
            return
        now = time.time()
        with self._lock:
            self._ros_connected = True
            self._stations[station_id] = {
                'station_id': station_id,
                'state': str(data.get('state', 'IDLE')),
                'current_action': str(data.get('current_action', '')),
                'current_part_id': str(data.get('current_part_id', '')),
                'progress': max(0.0, min(1.0, _safe_float(data.get('progress', 0.0)))),
                'detail': str(data.get('detail', '')),
                'updated_at': now,
            }

    def update_shuttle_state(self, rail_side: str, data: Dict[str, Any]) -> None:
        side = 'left' if rail_side.strip().lower() == 'left' else 'right'
        now = time.time()
        entry = {
            'side': side,
            'name': str(data.get('name', 'L1' if side == 'left' else 'R1')),
            'mode': str(data.get('mode', 'UNKNOWN')),
            'current_segment': str(data.get('current_segment', '')),
            's': _safe_float(data.get('s', 0.0)),
            'x': _safe_float(data.get('x', 0.0)),
            'y': _safe_float(data.get('y', 0.0)),
            'z': _safe_float(data.get('z', 0.8393)),
            'yaw': _safe_float(data.get('yaw', 0.0)),
            'speed': _safe_float(data.get('speed', 0.0)),
            'reached_target_slot': str(data.get('reached_target_slot', '')),
            'updated_at': now,
        }
        with self._lock:
            self._ros_connected = True
            self._shuttles[side] = entry
            self._shuttles_by_key[f'{side}:{entry["name"]}'] = entry

    def update_workpieces_json(self, raw_json: str) -> None:
        if not raw_json:
            return
        try:
            parsed = json.loads(raw_json)
        except (TypeError, json.JSONDecodeError):
            return

        if isinstance(parsed, dict):
            if isinstance(parsed.get('workpieces'), list):
                items = parsed['workpieces']
            elif isinstance(parsed.get('parts'), list):
                items = parsed['parts']
            else:
                items = [parsed]
        elif isinstance(parsed, list):
            items = parsed
        else:
            return

        normalized = [item for item in items if isinstance(item, dict)]
        with self._lock:
            self._ros_connected = True
            self._workpieces = normalized

    def update_active_workpiece(self, data: Dict[str, Any]) -> None:
        part_id = str(data.get('part_id', '')).strip()
        if not part_id:
            return
        with self._lock:
            self._ros_connected = True
            for idx, existing in enumerate(self._workpieces):
                if existing.get('part_id') == part_id:
                    self._workpieces[idx] = dict(data)
                    return
            self._workpieces.append(dict(data))

    def update_inspection(self, station_id: str, data: Dict[str, Any]) -> None:
        key = station_id.strip().lower() or str(data.get('station_id', '')).strip().lower()
        if not key:
            return
        now = time.time()
        pos = data.get('estimated_position') or {}
        entry = {
            'station_id': key,
            'inspection_phase': str(data.get('inspection_phase', '')),
            'part_id': str(data.get('part_id', '')),
            'part_detected': bool(data.get('part_detected', False)),
            'orientation_ok': bool(data.get('orientation_ok', False)),
            'conforming': bool(data.get('conforming', False)),
            'defect_type': str(data.get('defect_type', '')),
            'confidence': _safe_float(data.get('confidence', 0.0)),
            'orientation_deg': _safe_float(data.get('orientation_deg', 0.0)),
            'red_ratio': _safe_float(data.get('red_ratio', 0.0)),
            'green_ratio': _safe_float(data.get('green_ratio', 0.0)),
            'estimated_position': {
                'x': _safe_float(pos.get('x', 0.0)),
                'y': _safe_float(pos.get('y', 0.0)),
                'z': _safe_float(pos.get('z', 0.0)),
            },
            'summary': str(data.get('summary', '')),
            'updated_at': now,
        }
        with self._lock:
            self._ros_connected = True
            self._inspections[key] = entry

    def add_traceability_event(self, raw_or_dict: Any) -> Dict[str, Any]:
        now = time.time()
        if isinstance(raw_or_dict, str):
            try:
                parsed = json.loads(raw_or_dict)
                if isinstance(parsed, dict):
                    event = dict(parsed)
                else:
                    event = {'message': str(parsed)}
            except json.JSONDecodeError:
                event = {'message': raw_or_dict}
        elif isinstance(raw_or_dict, dict):
            event = dict(raw_or_dict)
        else:
            event = {'message': str(raw_or_dict)}

        event.setdefault('timestamp', now)
        event.setdefault('iso_time', time.strftime('%H:%M:%S', time.localtime(now)))
        event.setdefault('source', str(event.get('station_id') or event.get('actor') or 'CELL'))
        event.setdefault('level', 'INFO')
        event.setdefault('part_id', '')
        if 'message' not in event:
            event['message'] = str(
                event.get('event')
                or event.get('detail')
                or event.get('summary')
                or json.dumps(event, ensure_ascii=False)
            )

        with self._lock:
            self._ros_connected = True
            self._traceability.append(event)
        return event

    def update_nl_proposal(self, data: Dict[str, Any]) -> Dict[str, Any]:
        now = time.time()
        entry = {
            'proposal_id': str(data.get('proposal_id', '')),
            'raw_instruction': str(data.get('raw_instruction', '')),
            'detected_language': str(data.get('detected_language', 'fr')),
            'quantity': int(data.get('quantity', 0)),
            'enable_qc': bool(data.get('enable_qc', True)),
            'enable_rework': bool(data.get('enable_rework', True)),
            'inject_defect_count': int(data.get('inject_defect_count', 0)),
            'visual_grounding_summary': str(data.get('visual_grounding_summary', '')),
            'pddl_actions': [str(a) for a in (data.get('pddl_actions') or [])],
            'supervisor_valid': bool(data.get('supervisor_valid', False)),
            'supervisor_reason': str(data.get('supervisor_reason', '')),
            'status': str(data.get('status', 'PROPOSED')),
            'updated_at': now,
        }
        with self._lock:
            self._ros_connected = True
            self._latest_nl_proposal = entry
            # Replace existing entry if same proposal_id, otherwise append
            replaced = False
            for idx, old in enumerate(self._nl_proposals_history):
                if entry['proposal_id'] and old.get('proposal_id') == entry['proposal_id']:
                    self._nl_proposals_history[idx] = entry
                    replaced = True
                    break
            if not replaced:
                self._nl_proposals_history.append(entry)
        return entry

    def update_camera_jpeg(
        self,
        camera_id: str,
        jpeg_bytes: bytes,
        width: int = 0,
        height: int = 0,
    ) -> None:
        if not jpeg_bytes:
            return
        key = camera_id.strip().lower()
        now = time.time()
        with self._lock:
            self._ros_connected = True
            slot = self._cameras.get(key)
            if slot is None:
                slot = CameraFrameSlot(camera_id=key, jpeg_bytes=jpeg_bytes, is_placeholder=False)
                self._cameras[key] = slot
            slot.jpeg_bytes = jpeg_bytes
            slot.is_placeholder = False
            slot.frame_count += 1
            if width > 0:
                slot.width = int(width)
            if height > 0:
                slot.height = int(height)
            slot.updated_at = now

    def get_camera_jpeg(self, camera_id: str) -> Tuple[bytes, bool, int]:
        """Return `(jpeg_bytes, is_placeholder, frame_count)` for a camera."""
        key = camera_id.strip().lower()
        with self._lock:
            slot = self._cameras.get(key)
            if slot is None:
                placeholder = make_placeholder_jpeg(key)
                return placeholder, True, 0
            return slot.jpeg_bytes, slot.is_placeholder, slot.frame_count

    def snapshot(self) -> Dict[str, Any]:
        """Return a JSON-serializable snapshot of the complete Usine 4.0 cell state."""
        now = time.time()
        with self._lock:
            cameras_meta = {
                cid: {
                    'camera_id': slot.camera_id,
                    'is_placeholder': slot.is_placeholder,
                    'frame_count': slot.frame_count,
                    'width': slot.width,
                    'height': slot.height,
                    'updated_at': slot.updated_at,
                }
                for cid, slot in self._cameras.items()
            }
            return {
                'timestamp': now,
                'uptime_sec': round(now - self._start_time, 2),
                'ros_connected': self._ros_connected,
                'inter_bloc_link': 'tiago',
                'tiago_model': 'PAL Robotics TIAGo (7-DOF + Parallel Gripper)',
                'kpi': dict(self._kpi),
                'active_plan': list(self._active_plan),
                'safety': dict(self._safety),
                'human_pose': dict(self._human_pose),
                'tiago_pose': dict(self._tiago_pose),
                'tiago_cmd_vel': dict(self._tiago_cmd_vel),
                'robot_joints': {k: dict(v) for k, v in self._robot_joints.items()},
                'stations': {k: dict(v) for k, v in self._stations.items()},
                'shuttles': {k: dict(v) for k, v in self._shuttles.items()},
                'shuttles_all': [dict(v) for v in self._shuttles_by_key.values()],
                'workpieces': [dict(wp) for wp in self._workpieces],
                'inspections': {k: dict(v) for k, v in self._inspections.items()},
                'traceability': list(self._traceability),
                'latest_nl_proposal': dict(self._latest_nl_proposal) if self._latest_nl_proposal else None,
                'nl_proposals_history': list(self._nl_proposals_history),
                'cameras': cameras_meta,
            }
