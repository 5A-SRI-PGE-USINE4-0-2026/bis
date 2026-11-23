"""ROS 2 Jazzy ZED 2 RGB-D Visual Quality Control Node (`zed2_inspection_node`).

Subscribes to bridged Gazebo ZED 2 RGB-D camera streams for Poste A and Poste B,
serves on-demand visual inspections (`/usine40/perception/inspect`), publishes
5 Hz annotated HUD image streams and `InspectionResult` topics, and broadcasts
unified `StationStatus` updates on `/usine40/stations/status`.

Image decoding/encoding uses pure NumPy buffer views (no `cv_bridge` ABI fragility)
and delegates all computer vision logic to `usine40_perception.vision_qc`.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import threading
import time
from typing import Any

import cv2
import numpy as np
import yaml

from usine40_perception.vision_qc import (
    Zed2QcConfig,
    analyze_inspection_frame,
    normalize_inspection_phase,
    normalize_station_id,
    render_synthetic_zed2_frame,
)

# Guard ROS 2 imports so pure helper functions remain importable in non-ROS unit tests.
try:
    from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    from geometry_msgs.msg import Point
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from usine40_interfaces.msg import InspectionResult, StationStatus, WorkpieceState
    from usine40_interfaces.srv import InspectPart

    _ROS2_AVAILABLE = True
except ImportError:  # pragma: no cover - exercised only when ROS 2 is not sourced
    _ROS2_AVAILABLE = False
    Node = object  # type: ignore[assignment,misc]


def decode_ros_rgb_image(msg: Any) -> np.ndarray | None:
    """Decode a `sensor_msgs/msg/Image` into an `(H, W, 3)` uint8 BGR NumPy array."""
    height = int(msg.height)
    width = int(msg.width)
    step = int(msg.step)
    encoding = str(msg.encoding).strip().lower()
    if height <= 0 or width <= 0 or not msg.data:
        return None

    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if encoding in {'bgr8', 'rgb8'}:
        row_bytes = width * 3
        stride = step if step >= row_bytes else row_bytes
        if raw.size < height * stride:
            return None
        rows = raw[: height * stride].reshape((height, stride))
        img = rows[:, :row_bytes].reshape((height, width, 3))
        if encoding == 'rgb8':
            return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        return img.copy()

    if encoding in {'bgra8', 'rgba8'}:
        row_bytes = width * 4
        stride = step if step >= row_bytes else row_bytes
        if raw.size < height * stride:
            return None
        rows = raw[: height * stride].reshape((height, stride))
        img = rows[:, :row_bytes].reshape((height, width, 4))
        if encoding == 'rgba8':
            return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)

    if encoding == 'mono8':
        stride = step if step >= width else width
        if raw.size < height * stride:
            return None
        rows = raw[: height * stride].reshape((height, stride))
        gray = rows[:, :width]
        return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

    return None


def decode_ros_depth_image(msg: Any) -> np.ndarray | None:
    """Decode a `sensor_msgs/msg/Image` depth frame into `(H, W)` float32 meters."""
    height = int(msg.height)
    width = int(msg.width)
    step = int(msg.step)
    encoding = str(msg.encoding).strip().lower()
    if height <= 0 or width <= 0 or not msg.data:
        return None

    endian = '>' if getattr(msg, 'is_bigendian', 0) else '<'
    raw = np.frombuffer(msg.data, dtype=np.uint8)

    if encoding == '32fc1':
        row_bytes = width * 4
        stride = step if step >= row_bytes else row_bytes
        if raw.size < height * stride:
            return None
        rows = raw[: height * stride].reshape((height, stride))[:, :row_bytes]
        dtype = np.dtype(f'{endian}f4')
        return np.frombuffer(np.ascontiguousarray(rows).tobytes(), dtype=dtype).reshape(
            (height, width)
        ).astype(np.float32, copy=True)

    if encoding == '64fc1':
        row_bytes = width * 8
        stride = step if step >= row_bytes else row_bytes
        if raw.size < height * stride:
            return None
        rows = raw[: height * stride].reshape((height, stride))[:, :row_bytes]
        dtype = np.dtype(f'{endian}f8')
        return np.frombuffer(np.ascontiguousarray(rows).tobytes(), dtype=dtype).reshape(
            (height, width)
        ).astype(np.float32, copy=True)

    if encoding in {'16uc1', 'mono16'}:
        row_bytes = width * 2
        stride = step if step >= row_bytes else row_bytes
        if raw.size < height * stride:
            return None
        rows = raw[: height * stride].reshape((height, stride))[:, :row_bytes]
        dtype = np.dtype(f'{endian}u2')
        depth_mm = np.frombuffer(np.ascontiguousarray(rows).tobytes(), dtype=dtype).reshape(
            (height, width)
        )
        depth_m = depth_mm.astype(np.float32) * 0.001
        depth_m[depth_mm == 0] = np.nan
        return depth_m

    return None


def encode_bgr_to_ros_image(
    bgr: np.ndarray,
    stamp: Any,
    frame_id: str,
) -> Any:
    """Encode an `(H, W, 3)` uint8 BGR array into a `sensor_msgs/msg/Image`."""
    contiguous = np.ascontiguousarray(bgr, dtype=np.uint8)
    height, width = contiguous.shape[:2]
    msg = Image()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = int(height)
    msg.width = int(width)
    msg.encoding = 'bgr8'
    msg.is_bigendian = 0
    msg.step = int(width * 3)
    msg.data = contiguous.tobytes()
    return msg


@dataclass
class _StationBuffer:
    """Thread-safe container for latest live camera frames and inspection state."""

    rgb_bgr: np.ndarray | None = None
    rgb_stamp_mono: float = 0.0
    depth_m: np.ndarray | None = None
    depth_stamp_mono: float = 0.0
    active_phase: str = 'pre_op1'
    active_part_id: str = ''
    last_metrics: dict[str, Any] | None = None


def infer_synthetic_scene_from_workpiece(
    station_id: str,
    requested_phase: str,
    wp_state: Any | None,
    config: Zed2QcConfig,
    explicit_inspect: bool,
) -> tuple[bool, str, bool, str, str]:
    """Infer `(part_present, stage, simulated_defect, defect_type, part_id)` for twin fallback."""
    norm_station = normalize_station_id(station_id)
    phase = normalize_inspection_phase(requested_phase)
    station_cfg = config.get_station(norm_station)

    if wp_state is None:
        if explicit_inspect:
            return True, phase, False, '', ''
        return False, phase, False, '', ''

    part_id = str(getattr(wp_state, 'part_id', '') or '')
    holder_l = str(getattr(wp_state, 'holder', '') or '').strip().lower()
    stage_l = str(getattr(wp_state, 'stage', '') or '').strip().lower()
    quality_u = str(getattr(wp_state, 'quality_status', '') or '').strip().upper()
    sim_defect = bool(getattr(wp_state, 'simulated_defect', False))
    defect_type = str(getattr(wp_state, 'defect_type', '') or '')

    # Determine whether the active workpiece is currently physically at this station.
    if norm_station == 'poste_a':
        poste_a_tokens = ('poste_a', 'hc10dt', 'zed2_a', 'station_a')
        if phase == 'post_op1':
            poste_a_tokens = poste_a_tokens + ('left_shuttle', 'left_slot')
        holder_match = any(tok in holder_l for tok in poste_a_tokens)
        stage_hint = (not holder_l) and any(tok in stage_l for tok in ('pre_op1', 'post_op1', 'poste_a'))
    else:
        holder_match = (
            any(tok in holder_l for tok in ('poste_b', 'zed2_b', 'station_b'))
            or ('hc10' in holder_l and 'hc10dt' not in holder_l)
        )
        stage_hint = (not holder_l) and any(
            tok in stage_l for tok in ('op2', 'poste_b', 'post_rework')
        )

    pose_match = False
    pose = getattr(wp_state, 'pose', None)
    pos = getattr(pose, 'position', None) if pose is not None else None
    if pos is not None:
        px, py = float(pos.x), float(pos.y)
        if abs(px) > 1e-4 or abs(py) > 1e-4:
            cam_x, cam_y, _ = station_cfg.camera_pose_world
            fix_x, fix_y, _ = station_cfg.fixture_world_pose
            dist_cam = math.hypot(px - cam_x, py - cam_y)
            dist_fix = math.hypot(px - fix_x, py - fix_y)
            pose_match = min(dist_cam, dist_fix) <= station_cfg.proximity_radius_m

    part_present = bool(holder_match or stage_hint or pose_match)

    # Pick stage visual appearance: prefer explicit workpiece stage if descriptive, else phase.
    descriptive_tokens = ('raw', 'pre_op1', 'op1', 'op2', 'ok', 'rework', 'defect', 'nok', 'finish')
    effective_stage = stage_l if any(tok in stage_l for tok in descriptive_tokens) else phase

    # On Poste A raw/op1 inspections, keep Op2-scheduled defects healthy unless already marked NOK.
    quality_is_nok = any(tok in quality_u for tok in ('NOK', 'NON_CONFORM', 'DEFECT', 'FAIL'))
    stage_is_nok = any(tok in stage_l for tok in ('defect', 'nok', 'reject'))
    if norm_station == 'poste_a' and phase in {'pre_op1', 'post_op1'}:
        effective_defect = bool(quality_is_nok or stage_is_nok)
    else:
        effective_defect = bool(sim_defect or quality_is_nok or stage_is_nok)

    return part_present, effective_stage, effective_defect, defect_type, part_id


def _resolve_default_config_path() -> Path:
    if _ROS2_AVAILABLE:
        try:
            share_dir = Path(get_package_share_directory('usine40_perception'))
            candidate = share_dir / 'config' / 'zed2_qc_params.yaml'
            if candidate.is_file():
                return candidate
        except PackageNotFoundError:
            pass
    return Path(__file__).resolve().parent.parent / 'config' / 'zed2_qc_params.yaml'


def _load_yaml_ros_params(yaml_path: Path) -> dict[str, Any]:
    if not yaml_path.is_file():
        return {}
    with yaml_path.open('r', encoding='utf-8') as stream:
        data = yaml.safe_load(stream) or {}
    if not isinstance(data, dict):
        return {}
    node_block = data.get('zed2_inspection_node', data)
    if isinstance(node_block, dict) and 'ros__parameters' in node_block:
        params = node_block['ros__parameters']
        if isinstance(params, dict):
            return params
    return node_block if isinstance(node_block, dict) else {}


class Zed2InspectionNode(Node):
    """ROS 2 node serving ZED 2 visual QC inspections and 5 Hz HUD streams."""

    def __init__(self) -> None:
        if not _ROS2_AVAILABLE:  # pragma: no cover
            raise RuntimeError('ROS 2 Python libraries (rclpy / usine40_interfaces) are unavailable.')
        super().__init__('zed2_inspection_node')

        default_cfg_path = str(_resolve_default_config_path())
        self.declare_parameter('config_file', default_cfg_path)
        config_file_str = str(self.get_parameter('config_file').value or default_cfg_path)
        config_path = Path(config_file_str)
        yaml_params = _load_yaml_ros_params(config_path)
        yaml_topics = yaml_params.get('topics', {}) if isinstance(yaml_params.get('topics'), dict) else {}
        yaml_services = (
            yaml_params.get('services', {}) if isinstance(yaml_params.get('services'), dict) else {}
        )

        # Load pure-Python OpenCV vision QC config from YAML
        if config_path.is_file():
            self._qc_config = Zed2QcConfig.from_yaml(config_path)
            self.get_logger().info(f'Loaded ZED 2 QC config from {config_path}')
        else:
            self._qc_config = Zed2QcConfig.default()
            self.get_logger().warning(
                f'Config file {config_path} not found; using built-in Zed2QcConfig defaults.'
            )

        # Declare runtime parameters (all defaults come from YAML config)
        self.declare_parameter(
            'allow_synthetic_fallback',
            bool(yaml_params.get('allow_synthetic_fallback', True)),
        )
        self.declare_parameter(
            'live_frame_timeout_sec',
            float(yaml_params.get('live_frame_timeout_sec', 3.0)),
        )
        self.declare_parameter(
            'publish_rate_hz',
            float(yaml_params.get('publish_rate_hz', 5.0)),
        )
        self.declare_parameter(
            'default_poste_a_phase',
            str(yaml_params.get('default_poste_a_phase', 'pre_op1')),
        )
        self.declare_parameter(
            'default_poste_b_phase',
            str(yaml_params.get('default_poste_b_phase', 'op2_qc')),
        )

        # Topic & service parameters
        topic_defaults = {
            'topics.poste_a_rgb': yaml_topics.get('poste_a_rgb', '/usine40/zed2_poste_a/rgb/image_raw'),
            'topics.poste_a_depth': yaml_topics.get(
                'poste_a_depth', '/usine40/zed2_poste_a/depth/image_raw'
            ),
            'topics.poste_b_rgb': yaml_topics.get('poste_b_rgb', '/usine40/zed2_poste_b/rgb/image_raw'),
            'topics.poste_b_depth': yaml_topics.get(
                'poste_b_depth', '/usine40/zed2_poste_b/depth/image_raw'
            ),
            'topics.workpiece_active_state': yaml_topics.get(
                'workpiece_active_state', '/usine40/workpieces/active_state'
            ),
            'topics.poste_a_annotated': yaml_topics.get(
                'poste_a_annotated', '/usine40/perception/poste_a/annotated_image'
            ),
            'topics.poste_b_annotated': yaml_topics.get(
                'poste_b_annotated', '/usine40/perception/poste_b/annotated_image'
            ),
            'topics.poste_a_result': yaml_topics.get(
                'poste_a_result', '/usine40/perception/poste_a/result'
            ),
            'topics.poste_b_result': yaml_topics.get(
                'poste_b_result', '/usine40/perception/poste_b/result'
            ),
            'topics.station_status': yaml_topics.get('station_status', '/usine40/stations/status'),
            'services.inspect': yaml_services.get('inspect', '/usine40/perception/inspect'),
        }
        for param_name, default_val in topic_defaults.items():
            self.declare_parameter(param_name, str(default_val))

        self._allow_synthetic_fallback = bool(self.get_parameter('allow_synthetic_fallback').value)
        self._live_timeout_sec = max(0.2, float(self.get_parameter('live_frame_timeout_sec').value))
        self._publish_rate_hz = max(0.5, float(self.get_parameter('publish_rate_hz').value))

        self._lock = threading.Lock()
        self._workpiece_state: WorkpieceState | None = None
        self._stations: dict[str, _StationBuffer] = {
            'poste_a': _StationBuffer(
                active_phase=normalize_inspection_phase(
                    str(self.get_parameter('default_poste_a_phase').value)
                )
            ),
            'poste_b': _StationBuffer(
                active_phase=normalize_inspection_phase(
                    str(self.get_parameter('default_poste_b_phase').value)
                )
            ),
        }

        # Subscribe BEST_EFFORT to sensor streams so both RELIABLE (ros_gz_bridge)
        # and BEST_EFFORT camera publishers connect cleanly.
        sensor_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )
        reliable_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )

        # Subscriptions
        self._sub_a_rgb = self.create_subscription(
            Image,
            str(self.get_parameter('topics.poste_a_rgb').value),
            lambda msg: self._on_rgb_image('poste_a', msg),
            sensor_qos,
        )
        self._sub_a_depth = self.create_subscription(
            Image,
            str(self.get_parameter('topics.poste_a_depth').value),
            lambda msg: self._on_depth_image('poste_a', msg),
            sensor_qos,
        )
        self._sub_b_rgb = self.create_subscription(
            Image,
            str(self.get_parameter('topics.poste_b_rgb').value),
            lambda msg: self._on_rgb_image('poste_b', msg),
            sensor_qos,
        )
        self._sub_b_depth = self.create_subscription(
            Image,
            str(self.get_parameter('topics.poste_b_depth').value),
            lambda msg: self._on_depth_image('poste_b', msg),
            sensor_qos,
        )
        self._sub_wp = self.create_subscription(
            WorkpieceState,
            str(self.get_parameter('topics.workpiece_active_state').value),
            self._on_workpiece_state,
            reliable_qos,
        )

        # Publishers (RELIABLE so both HMI and RViz subscribers connect seamlessly)
        self._annotated_pubs = {
            'poste_a': self.create_publisher(
                Image,
                str(self.get_parameter('topics.poste_a_annotated').value),
                reliable_qos,
            ),
            'poste_b': self.create_publisher(
                Image,
                str(self.get_parameter('topics.poste_b_annotated').value),
                reliable_qos,
            ),
        }
        self._result_pubs = {
            'poste_a': self.create_publisher(
                InspectionResult,
                str(self.get_parameter('topics.poste_a_result').value),
                reliable_qos,
            ),
            'poste_b': self.create_publisher(
                InspectionResult,
                str(self.get_parameter('topics.poste_b_result').value),
                reliable_qos,
            ),
        }
        self._status_pub = self.create_publisher(
            StationStatus,
            str(self.get_parameter('topics.station_status').value),
            reliable_qos,
        )

        # Service server
        inspect_srv_name = str(self.get_parameter('services.inspect').value)
        self._inspect_srv = self.create_service(
            InspectPart,
            inspect_srv_name,
            self._handle_inspect_request,
        )

        # Continuous HUD & telemetry timer (5 Hz default)
        self._timer = self.create_timer(1.0 / self._publish_rate_hz, self._on_publish_timer)

        self.get_logger().info(
            f'ZED 2 inspection node ready on {inspect_srv_name} '
            f'(rate={self._publish_rate_hz:.1f} Hz, '
            f'allow_synthetic_fallback={self._allow_synthetic_fallback}).'
        )

    def _on_rgb_image(self, station_id: str, msg: Image) -> None:
        frame = decode_ros_rgb_image(msg)
        if frame is None:
            return
        now_mono = time.monotonic()
        with self._lock:
            buf = self._stations[station_id]
            buf.rgb_bgr = frame
            buf.rgb_stamp_mono = now_mono

    def _on_depth_image(self, station_id: str, msg: Image) -> None:
        depth = decode_ros_depth_image(msg)
        if depth is None:
            return
        now_mono = time.monotonic()
        with self._lock:
            buf = self._stations[station_id]
            buf.depth_m = depth
            buf.depth_stamp_mono = now_mono

    def _on_workpiece_state(self, msg: WorkpieceState) -> None:
        with self._lock:
            self._workpiece_state = msg
            stage_l = str(msg.stage or '').strip().lower()
            holder_l = str(msg.holder or '').strip().lower()
            if 'poste_a' in holder_l:
                if 'post_op1' in stage_l or ('op1' in stage_l and 'pre_op1' not in stage_l):
                    self._stations['poste_a'].active_phase = 'post_op1'
                else:
                    self._stations['poste_a'].active_phase = 'pre_op1'
                self._stations['poste_a'].active_part_id = str(msg.part_id or '')
            elif 'poste_b' in holder_l:
                if int(msg.rework_count) > 0 or 'rework' in stage_l:
                    self._stations['poste_b'].active_phase = 'post_rework_qc'
                else:
                    self._stations['poste_b'].active_phase = 'op2_qc'
                self._stations['poste_b'].active_part_id = str(msg.part_id or '')

    def _acquire_station_frames(
        self,
        station_id: str,
        phase: str,
        requested_part_id: str,
        explicit_inspect: bool,
    ) -> tuple[np.ndarray | None, np.ndarray | None, str, str]:
        """Return `(rgb_bgr, depth_m, source_label, resolved_part_id)` for a station."""
        now_mono = time.monotonic()
        with self._lock:
            buf = self._stations[station_id]
            live_rgb = (
                buf.rgb_bgr.copy()
                if (buf.rgb_bgr is not None and (now_mono - buf.rgb_stamp_mono) <= self._live_timeout_sec)
                else None
            )
            live_depth = (
                buf.depth_m.copy()
                if (
                    buf.depth_m is not None
                    and (now_mono - buf.depth_stamp_mono) <= self._live_timeout_sec
                )
                else None
            )
            wp_state = self._workpiece_state
            fallback_part_id = requested_part_id or buf.active_part_id or (
                str(wp_state.part_id) if wp_state is not None else ''
            )

        if live_rgb is not None:
            return live_rgb, live_depth, 'LIVE GAZEBO ZED2', fallback_part_id

        if not self._allow_synthetic_fallback:
            return None, None, 'OFFLINE', fallback_part_id

        part_present, stage, sim_defect, defect_type, wp_part_id = (
            infer_synthetic_scene_from_workpiece(
                station_id=station_id,
                requested_phase=phase,
                wp_state=wp_state,
                config=self._qc_config,
                explicit_inspect=explicit_inspect,
            )
        )
        synth_rgb, synth_depth = render_synthetic_zed2_frame(
            station_id=station_id,
            stage=stage,
            simulated_defect=sim_defect,
            defect_type=defect_type,
            part_present=part_present,
            config=self._qc_config,
        )
        resolved_part_id = requested_part_id or (wp_part_id if part_present else '')
        return synth_rgb, synth_depth, 'TWIN-SYNTH ZED2', resolved_part_id

    def _metrics_to_ros_result(self, metrics: dict[str, Any], stamp: Any) -> InspectionResult:
        res = InspectionResult()
        res.stamp = stamp
        res.station_id = str(metrics['station_id'])
        res.inspection_phase = str(metrics['inspection_phase'])
        res.part_id = str(metrics.get('part_id', ''))
        res.part_detected = bool(metrics['part_detected'])
        res.orientation_ok = bool(metrics['orientation_ok'])
        res.conforming = bool(metrics['conforming'])
        res.defect_type = str(metrics['defect_type'])
        res.confidence = float(metrics['confidence'])
        res.orientation_deg = float(metrics['orientation_deg'])
        res.red_ratio = float(metrics['red_ratio'])
        res.green_ratio = float(metrics['green_ratio'])
        px, py, pz = metrics['estimated_position']
        res.estimated_position = Point(x=float(px), y=float(py), z=float(pz))
        res.summary = str(metrics['summary'])
        return res

    def _publish_station_status(
        self,
        station_id: str,
        stamp: Any,
        metrics: dict[str, Any] | None,
        action_prefix: str,
    ) -> None:
        station_cfg = self._qc_config.get_station(station_id)
        status = StationStatus()
        status.stamp = stamp
        status.station_id = station_cfg.status_station_id

        if metrics is None:
            status.state = 'OFFLINE'
            status.current_action = f'{action_prefix}:waiting_feed'
            status.current_part_id = ''
            status.progress = 0.0
            status.detail = 'No live ZED 2 frame received and synthetic fallback disabled.'
        else:
            if not metrics['part_detected']:
                status.state = 'IDLE'
            elif metrics['conforming']:
                status.state = 'OK'
            else:
                status.state = 'NOK'
            status.current_action = f"{action_prefix}:{metrics['inspection_phase']}"
            status.current_part_id = str(metrics.get('part_id', ''))
            status.progress = 1.0
            mode_tag = 'LIVE' if 'LIVE' in str(metrics['source_label']) else 'SYNTH'
            status.detail = (
                f"[{mode_tag}] defect={metrics['defect_type']} "
                f"angle={metrics['orientation_deg']:+.1f}deg "
                f"conf={metrics['confidence']:.2f}"
            )

        self._status_pub.publish(status)

    def _run_and_publish_station(
        self,
        station_id: str,
        phase: str,
        part_id: str,
        explicit_inspect: bool,
    ) -> tuple[bool, InspectionResult]:
        norm_station = normalize_station_id(station_id)
        if norm_station not in self._stations:
            norm_station = 'poste_a'
        norm_phase = normalize_inspection_phase(phase)
        stamp = self.get_clock().now().to_msg()
        station_cfg = self._qc_config.get_station(norm_station)

        rgb_bgr, depth_m, source_label, resolved_part_id = self._acquire_station_frames(
            station_id=norm_station,
            phase=norm_phase,
            requested_part_id=part_id,
            explicit_inspect=explicit_inspect,
        )

        if rgb_bgr is None:
            empty_res = InspectionResult()
            empty_res.stamp = stamp
            empty_res.station_id = norm_station
            empty_res.inspection_phase = norm_phase
            empty_res.part_id = resolved_part_id
            empty_res.part_detected = False
            empty_res.orientation_ok = False
            empty_res.conforming = False
            empty_res.defect_type = 'NO_CAMERA_FEED'
            empty_res.confidence = 0.0
            empty_res.summary = (
                f'No live ZED 2 frame available for {norm_station} '
                'and allow_synthetic_fallback is false.'
            )
            self._result_pubs[norm_station].publish(empty_res)
            self._publish_station_status(
                norm_station,
                stamp,
                None,
                'inspect' if explicit_inspect else 'monitor',
            )
            return False, empty_res

        metrics, annotated_bgr = analyze_inspection_frame(
            rgb_bgr=rgb_bgr,
            depth_m=depth_m,
            station_id=norm_station,
            inspection_phase=norm_phase,
            config=self._qc_config,
            source_label=source_label,
            part_id=resolved_part_id,
        )

        with self._lock:
            buf = self._stations[norm_station]
            buf.last_metrics = metrics
            if explicit_inspect:
                buf.active_phase = norm_phase
                if resolved_part_id:
                    buf.active_part_id = resolved_part_id

        result_msg = self._metrics_to_ros_result(metrics, stamp)
        annotated_msg = encode_bgr_to_ros_image(
            annotated_bgr,
            stamp=stamp,
            frame_id=station_cfg.optical_frame_id,
        )

        self._annotated_pubs[norm_station].publish(annotated_msg)
        self._result_pubs[norm_station].publish(result_msg)
        self._publish_station_status(
            norm_station,
            stamp,
            metrics,
            action_prefix='inspect' if explicit_inspect else 'monitor',
        )
        return True, result_msg

    def _handle_inspect_request(
        self,
        request: InspectPart.Request,
        response: InspectPart.Response,
    ) -> InspectPart.Response:
        norm_station = normalize_station_id(request.station_id)
        norm_phase = normalize_inspection_phase(request.inspection_phase)
        part_id = str(request.part_id or '')

        success, result_msg = self._run_and_publish_station(
            station_id=norm_station,
            phase=norm_phase,
            part_id=part_id,
            explicit_inspect=True,
        )
        response.success = success
        response.result = result_msg

        self.get_logger().info(
            f'InspectPart[{norm_station}/{norm_phase}] part={result_msg.part_id or "-"} -> '
            f'detected={result_msg.part_detected}, conforming={result_msg.conforming}, '
            f'defect={result_msg.defect_type}, angle={result_msg.orientation_deg:+.1f}deg, '
            f'conf={result_msg.confidence:.2f}'
        )
        return response

    def _on_publish_timer(self) -> None:
        for station_id in ('poste_a', 'poste_b'):
            with self._lock:
                phase = self._stations[station_id].active_phase
                part_id = self._stations[station_id].active_part_id
            try:
                self._run_and_publish_station(
                    station_id=station_id,
                    phase=phase,
                    part_id=part_id,
                    explicit_inspect=False,
                )
            except Exception as exc:  # pragma: no cover - defensive runtime guard
                self.get_logger().error(f'Inspection timer error on {station_id}: {exc}')


def main(args: list[str] | None = None) -> None:
    """ROS 2 console entry point for `zed2_inspection_node`."""
    rclpy.init(args=args)
    node = Zed2InspectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
