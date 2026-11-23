"""Pure-Python OpenCV + NumPy ZED 2 visual quality control pipeline.

This module intentionally has ZERO ROS 2 (`rclpy`) dependencies so that all
HSV segmentation, contour geometry, orientation estimation, depth elevation
checks, HUD overlay rendering, and twin-synthetic ZED 2 rendering can be unit
tested cleanly with `pytest` without a running ROS 2 graph or Gazebo server.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml


# Contract RGB [0..1] -> OpenCV BGR [0..255] from docs/INTERFACE_CONTRACT.md Section 2
WORKPIECE_BGR_COLORS: dict[str, tuple[int, int, int]] = {
    'raw_blue': (230, 115, 38),    # RGB [0.15, 0.45, 0.90]
    'op1_teal': (191, 199, 26),    # RGB [0.10, 0.78, 0.75]
    'ok_green': (56, 224, 31),     # RGB [0.12, 0.88, 0.22]
    'defect_red': (31, 31, 242),   # RGB [0.95, 0.12, 0.12]
}

WORKPIECE_ELEVATIONS_M: dict[str, float] = {
    'raw_blue': 0.060,
    'op1_teal': 0.075,
    'ok_green': 0.080,
    'defect_red': 0.080,
}


def normalize_station_id(station_id: str) -> str:
    """Normalize station aliases into canonical `'poste_a'` or `'poste_b'` keys."""
    key = (station_id or '').strip().lower()
    if key in {'poste_a', 'zed2_a', 'zed2_poste_a', 'station_a', 'a', 'hc10dt', 'yaskawa_hc10dt_1'}:
        return 'poste_a'
    if key in {'poste_b', 'zed2_b', 'zed2_poste_b', 'station_b', 'b', 'hc10', 'yaskawa_hc10_1'}:
        return 'poste_b'
    return key or 'poste_a'


def normalize_inspection_phase(phase: str) -> str:
    """Normalize inspection phase string to lowercase canonical identifier."""
    cleaned = (phase or '').strip().lower()
    if cleaned in {'pre_op1', 'post_op1', 'op2_qc', 'post_rework_qc'}:
        return cleaned
    return cleaned or 'op2_qc'


@dataclass(frozen=True)
class ColorRangeHsv:
    """Inclusive OpenCV HSV range (`H in [0,179], S in [0,255], V in [0,255]`)."""

    lower: tuple[int, int, int]
    upper: tuple[int, int, int]

    def lower_array(self) -> np.ndarray:
        return np.array(self.lower, dtype=np.uint8)

    def upper_array(self) -> np.ndarray:
        return np.array(self.upper, dtype=np.uint8)


@dataclass(frozen=True)
class StationVisionConfig:
    """Per-station ROI and camera extrinsic/intrinsic geometry."""

    station_id: str
    status_station_id: str
    optical_frame_id: str
    roi_norm: tuple[float, float, float, float]
    camera_pose_world: tuple[float, float, float]
    fixture_world_pose: tuple[float, float, float]
    hfov_rad: float = 1.15
    nominal_orientation_deg: float = 0.0
    proximity_radius_m: float = 0.60


def _default_hsv_ranges() -> dict[str, list[ColorRangeHsv]]:
    return {
        'raw_blue': [ColorRangeHsv((98, 70, 45), (132, 255, 255))],
        'op1_teal': [ColorRangeHsv((78, 65, 45), (97, 255, 255))],
        'ok_green': [ColorRangeHsv((38, 65, 45), (77, 255, 255))],
        'defect_red': [
            ColorRangeHsv((0, 70, 45), (12, 255, 255)),
            ColorRangeHsv((165, 70, 45), (179, 255, 255)),
        ],
    }


def _default_stations() -> dict[str, StationVisionConfig]:
    return {
        'poste_a': StationVisionConfig(
            station_id='poste_a',
            status_station_id='zed2_a',
            optical_frame_id='zed2_poste_a_optical_frame',
            roi_norm=(0.10, 0.10, 0.90, 0.90),
            camera_pose_world=(-10.65, -2.95, 1.75),
            fixture_world_pose=(-10.85, -2.95, 0.66),
            hfov_rad=1.15,
            nominal_orientation_deg=0.0,
            proximity_radius_m=0.60,
        ),
        'poste_b': StationVisionConfig(
            station_id='poste_b',
            status_station_id='zed2_b',
            optical_frame_id='zed2_poste_b_optical_frame',
            roi_norm=(0.10, 0.10, 0.90, 0.90),
            camera_pose_world=(-14.85, -2.95, 1.75),
            fixture_world_pose=(-14.75, -2.95, 0.66),
            hfov_rad=1.15,
            nominal_orientation_deg=0.0,
            proximity_radius_m=0.60,
        ),
    }


@dataclass
class Zed2QcConfig:
    """Configuration container for the ZED 2 visual quality control pipeline."""

    hsv_ranges: dict[str, list[ColorRangeHsv]] = field(default_factory=_default_hsv_ranges)
    morph_kernel_size: int = 5
    min_contour_area_px: int = 400
    min_part_area_ratio: float = 0.004
    max_part_area_ratio: float = 0.65
    defect_red_ratio_threshold: float = 0.15
    ok_green_ratio_threshold: float = 0.50
    expected_color_ratio_threshold: float = 0.45
    max_orientation_deg: float = 12.0
    alignment_symmetry_deg: float = 90.0
    min_valid_depth_m: float = 0.20
    max_valid_depth_m: float = 3.50
    nominal_table_depth_m: float = 1.13
    min_part_elevation_m: float = 0.025
    max_part_elevation_m: float = 0.160
    max_robot_filter_elevation_m: float = 0.380
    min_part_depth_pixels: int = 30
    min_table_depth_pixels: int = 100
    depth_mask_erode_px: int = 5
    depth_bg_dilate_px: int = 15
    synthetic_width: int = 640
    synthetic_height: int = 480
    synthetic_defect_angle_deg: float = 25.8
    stations: dict[str, StationVisionConfig] = field(default_factory=_default_stations)

    def get_station(self, station_id: str) -> StationVisionConfig:
        norm = normalize_station_id(station_id)
        if norm in self.stations:
            return self.stations[norm]
        return next(iter(self.stations.values()))

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> Zed2QcConfig:
        """Build a `Zed2QcConfig` from a parsed YAML dictionary."""
        cfg = raw
        if 'zed2_inspection_node' in cfg and isinstance(cfg['zed2_inspection_node'], dict):
            cfg = cfg['zed2_inspection_node']
        if 'ros__parameters' in cfg and isinstance(cfg['ros__parameters'], dict):
            cfg = cfg['ros__parameters']
        if 'vision_qc' in cfg and isinstance(cfg['vision_qc'], dict):
            cfg = cfg['vision_qc']

        hsv_ranges = _default_hsv_ranges()
        raw_hsv = cfg.get('hsv_ranges')
        if isinstance(raw_hsv, dict):
            parsed_hsv: dict[str, list[ColorRangeHsv]] = {}
            for color_key, entries in raw_hsv.items():
                if not isinstance(entries, list):
                    continue
                ranges_for_key: list[ColorRangeHsv] = []
                for item in entries:
                    lower = tuple(int(v) for v in item['lower'])
                    upper = tuple(int(v) for v in item['upper'])
                    if len(lower) != 3 or len(upper) != 3:
                        raise ValueError(f'HSV range for {color_key} must have 3 elements.')
                    ranges_for_key.append(ColorRangeHsv(lower=lower, upper=upper))
                if ranges_for_key:
                    parsed_hsv[color_key] = ranges_for_key
            hsv_ranges.update(parsed_hsv)

        stations = _default_stations()
        raw_stations = cfg.get('stations')
        if isinstance(raw_stations, dict):
            parsed_stations: dict[str, StationVisionConfig] = {}
            for st_key, st_data in raw_stations.items():
                norm_key = normalize_station_id(st_key)
                roi = tuple(float(v) for v in st_data.get('roi_norm', (0.10, 0.10, 0.90, 0.90)))
                cam_pose = tuple(
                    float(v) for v in st_data.get('camera_pose_world', (-10.65, -2.95, 1.75))
                )
                fix_pose = tuple(
                    float(v) for v in st_data.get('fixture_world_pose', (-10.85, -2.95, 0.66))
                )
                parsed_stations[norm_key] = StationVisionConfig(
                    station_id=norm_key,
                    status_station_id=str(st_data.get('status_station_id', f'zed2_{norm_key[-1]}')),
                    optical_frame_id=str(
                        st_data.get('optical_frame_id', f'zed2_{norm_key}_optical_frame')
                    ),
                    roi_norm=(roi[0], roi[1], roi[2], roi[3]),
                    camera_pose_world=(cam_pose[0], cam_pose[1], cam_pose[2]),
                    fixture_world_pose=(fix_pose[0], fix_pose[1], fix_pose[2]),
                    hfov_rad=float(st_data.get('hfov_rad', 1.15)),
                    nominal_orientation_deg=float(st_data.get('nominal_orientation_deg', 0.0)),
                    proximity_radius_m=float(st_data.get('proximity_radius_m', 0.60)),
                )
            stations.update(parsed_stations)

        return cls(
            hsv_ranges=hsv_ranges,
            morph_kernel_size=int(cfg.get('morph_kernel_size', 5)),
            min_contour_area_px=int(cfg.get('min_contour_area_px', 400)),
            min_part_area_ratio=float(cfg.get('min_part_area_ratio', 0.004)),
            max_part_area_ratio=float(cfg.get('max_part_area_ratio', 0.65)),
            defect_red_ratio_threshold=float(cfg.get('defect_red_ratio_threshold', 0.15)),
            ok_green_ratio_threshold=float(cfg.get('ok_green_ratio_threshold', 0.50)),
            expected_color_ratio_threshold=float(cfg.get('expected_color_ratio_threshold', 0.45)),
            max_orientation_deg=float(cfg.get('max_orientation_deg', 12.0)),
            alignment_symmetry_deg=float(cfg.get('alignment_symmetry_deg', 90.0)),
            min_valid_depth_m=float(cfg.get('min_valid_depth_m', 0.20)),
            max_valid_depth_m=float(cfg.get('max_valid_depth_m', 3.50)),
            nominal_table_depth_m=float(cfg.get('nominal_table_depth_m', 1.13)),
            min_part_elevation_m=float(cfg.get('min_part_elevation_m', 0.025)),
            max_part_elevation_m=float(cfg.get('max_part_elevation_m', 0.160)),
            max_robot_filter_elevation_m=float(cfg.get('max_robot_filter_elevation_m', 0.380)),
            min_part_depth_pixels=int(cfg.get('min_part_depth_pixels', 30)),
            min_table_depth_pixels=int(cfg.get('min_table_depth_pixels', 100)),
            depth_mask_erode_px=int(cfg.get('depth_mask_erode_px', 5)),
            depth_bg_dilate_px=int(cfg.get('depth_bg_dilate_px', 15)),
            synthetic_width=int(cfg.get('synthetic_width', 640)),
            synthetic_height=int(cfg.get('synthetic_height', 480)),
            synthetic_defect_angle_deg=float(cfg.get('synthetic_defect_angle_deg', 25.8)),
            stations=stations,
        )

    @classmethod
    def from_yaml(cls, yaml_path: str | Path) -> Zed2QcConfig:
        """Load a `Zed2QcConfig` from a YAML configuration file."""
        path = Path(yaml_path)
        with path.open('r', encoding='utf-8') as stream:
            data = yaml.safe_load(stream) or {}
        if not isinstance(data, dict):
            raise ValueError(f'Invalid YAML root type in {path}: expected mapping.')
        return cls.from_dict(data)

    @classmethod
    def default(cls) -> Zed2QcConfig:
        """Load package `config/zed2_qc_params.yaml` if available, else defaults."""
        candidate = Path(__file__).resolve().parent.parent / 'config' / 'zed2_qc_params.yaml'
        if candidate.is_file():
            return cls.from_yaml(candidate)
        return cls()


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _compute_roi_bounds(
    width: int,
    height: int,
    roi_norm: tuple[float, float, float, float],
) -> tuple[int, int, int, int]:
    x0 = int(round(_clamp(roi_norm[0], 0.0, 0.95) * width))
    y0 = int(round(_clamp(roi_norm[1], 0.0, 0.95) * height))
    x1 = int(round(_clamp(roi_norm[2], 0.05, 1.0) * width))
    y1 = int(round(_clamp(roi_norm[3], 0.05, 1.0) * height))
    x1 = max(x0 + 1, min(width, x1))
    y1 = max(y0 + 1, min(height, y1))
    return x0, y0, x1, y1


def _compute_hsv_mask(hsv_roi: np.ndarray, ranges: list[ColorRangeHsv]) -> np.ndarray:
    mask = np.zeros(hsv_roi.shape[:2], dtype=np.uint8)
    for color_range in ranges:
        part = cv2.inRange(hsv_roi, color_range.lower_array(), color_range.upper_array())
        mask = cv2.bitwise_or(mask, part)
    return mask


def _clean_binary_mask(mask: np.ndarray, kernel_size: int) -> np.ndarray:
    k = max(3, int(kernel_size))
    if k % 2 == 0:
        k += 1
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    opened = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    closed = cv2.morphologyEx(opened, cv2.MORPH_CLOSE, kernel)
    return closed


def _extract_orientation_deg(
    rect: tuple[tuple[float, float], tuple[float, float], float],
    nominal_deg: float,
    symmetry_deg: float,
) -> tuple[float, float, np.ndarray]:
    """Compute signed orientation error in degrees using version-independent boxPoints."""
    box = cv2.boxPoints(rect).astype(np.float32)
    edge0 = box[1] - box[0]
    edge1 = box[2] - box[1]
    len0 = float(np.hypot(edge0[0], edge0[1]))
    len1 = float(np.hypot(edge1[0], edge1[1]))
    long_vec = edge0 if len0 >= len1 else edge1

    raw_deg = math.degrees(math.atan2(float(long_vec[1]), float(long_vec[0])))
    while raw_deg <= -90.0:
        raw_deg += 180.0
    while raw_deg > 90.0:
        raw_deg -= 180.0

    period = max(1.0, float(symmetry_deg))
    half = period / 2.0
    error_deg = ((raw_deg - nominal_deg + half) % period) - half
    if abs(error_deg) < 1e-6:
        error_deg = 0.0
    return float(error_deg), float(raw_deg), box


def _compute_depth_metrics(
    depth_m: np.ndarray | None,
    rgb_shape: tuple[int, int],
    roi_xyxy: tuple[int, int, int, int],
    part_mask_roi: np.ndarray | None,
    config: Zed2QcConfig,
) -> dict[str, Any]:
    """Measure workpiece elevation above the table plane from a float depth frame."""
    result: dict[str, Any] = {
        'depth_valid': False,
        'depth_ok': True,
        'depth_delta_m': None,
        'part_depth_m': None,
        'table_depth_m': None,
    }
    if depth_m is None or part_mask_roi is None:
        return result

    depth_arr = np.asarray(depth_m, dtype=np.float32)
    if depth_arr.ndim == 3 and depth_arr.shape[2] == 1:
        depth_arr = depth_arr[:, :, 0]
    if depth_arr.ndim != 2 or depth_arr.size == 0:
        return result

    rgb_h, rgb_w = rgb_shape
    if depth_arr.shape[0] != rgb_h or depth_arr.shape[1] != rgb_w:
        depth_arr = cv2.resize(depth_arr, (rgb_w, rgb_h), interpolation=cv2.INTER_NEAREST)

    x0, y0, x1, y1 = roi_xyxy
    depth_roi = depth_arr[y0:y1, x0:x1]
    valid_mask = (
        np.isfinite(depth_roi)
        & (depth_roi > config.min_valid_depth_m)
        & (depth_roi < config.max_valid_depth_m)
    )
    if not np.any(valid_mask):
        return result

    # Erode part mask slightly to avoid mixing boundary/table depths.
    erode_px = max(1, int(config.depth_mask_erode_px))
    erode_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (erode_px, erode_px))
    inner_part_mask = cv2.erode(part_mask_roi, erode_kernel) > 0
    part_valid = valid_mask & inner_part_mask
    if int(np.count_nonzero(part_valid)) < config.min_part_depth_pixels:
        part_valid = valid_mask & (part_mask_roi > 0)
    if int(np.count_nonzero(part_valid)) < config.min_part_depth_pixels:
        return result

    part_depth_m = float(np.median(depth_roi[part_valid]))

    # Measure surrounding table plane outside dilated workpiece mask.
    dilate_px = max(3, int(config.depth_bg_dilate_px))
    dilate_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (dilate_px, dilate_px))
    expanded_part = cv2.dilate(part_mask_roi, dilate_kernel) > 0
    bg_valid = valid_mask & (~expanded_part)
    if int(np.count_nonzero(bg_valid)) >= config.min_table_depth_pixels:
        table_depth_m = float(np.median(depth_roi[bg_valid]))
    else:
        table_depth_m = float(config.nominal_table_depth_m)

    depth_delta_m = float(table_depth_m - part_depth_m)
    depth_ok = bool(config.min_part_elevation_m <= depth_delta_m <= config.max_part_elevation_m)

    result['depth_valid'] = True
    result['depth_ok'] = depth_ok
    result['depth_delta_m'] = depth_delta_m
    result['part_depth_m'] = part_depth_m
    result['table_depth_m'] = table_depth_m
    return result


def _estimate_world_position(
    centroid_px: tuple[float, float] | None,
    img_shape: tuple[int, int],
    part_depth_m: float | None,
    station_cfg: StationVisionConfig,
    config: Zed2QcConfig,
) -> tuple[float, float, float]:
    """Project detected image centroid into approximate Gazebo world coordinates."""
    if centroid_px is None:
        return (0.0, 0.0, 0.0)

    img_h, img_w = img_shape
    cx, cy = centroid_px
    depth = (
        float(part_depth_m)
        if part_depth_m is not None and math.isfinite(part_depth_m)
        else max(0.2, float(config.nominal_table_depth_m) - 0.07)
    )
    hfov = max(0.2, float(station_cfg.hfov_rad))
    focal_px = (img_w / 2.0) / math.tan(hfov / 2.0)
    dx_cam = ((cx - img_w / 2.0) / focal_px) * depth
    dy_cam = ((cy - img_h / 2.0) / focal_px) * depth

    cam_x, cam_y, cam_z = station_cfg.camera_pose_world
    world_x = cam_x - dy_cam
    world_y = cam_y - dx_cam
    world_z = cam_z - depth
    return (round(world_x, 4), round(world_y, 4), round(world_z, 4))


def _evaluate_verdict(
    phase: str,
    part_detected: bool,
    orientation_ok: bool,
    orientation_deg: float,
    depth_valid: bool,
    depth_ok: bool,
    depth_delta_m: float | None,
    red_ratio: float,
    green_ratio: float,
    blue_ratio: float,
    teal_ratio: float,
    config: Zed2QcConfig,
) -> tuple[bool, str, float, str]:
    """Apply phase-specific visual quality control acceptance rules."""
    if not part_detected:
        return (
            False,
            'ABSENT',
            0.96,
            f'Phase {phase}: no workpiece detected inside inspection ROI.',
        )

    align_score = max(
        0.0,
        1.0 - abs(orientation_deg) / max(config.max_orientation_deg, 1.0),
    )
    depth_bonus = 0.02 if (depth_valid and depth_ok) else 0.0
    depth_note = (
        f', elev={depth_delta_m * 1000.0:.0f}mm'
        if depth_valid and depth_delta_m is not None
        else ''
    )

    if red_ratio >= config.defect_red_ratio_threshold:
        conf = _clamp(0.85 + 0.13 * max(red_ratio, 1.0 - green_ratio), 0.85, 0.98)
        extra = f' + misaligned ({orientation_deg:+.1f} deg)' if not orientation_ok else ''
        return (
            False,
            'SURFACE_COLOR',
            round(conf, 4),
            (
                f'Phase {phase}: non-conforming red surface defect '
                f'(red={red_ratio * 100.0:.1f}%, angle={orientation_deg:+.1f} deg{extra}{depth_note}).'
            ),
        )

    if depth_valid and not depth_ok:
        return (
            False,
            'HEIGHT_ANOMALY',
            0.94,
            (
                f'Phase {phase}: workpiece elevation out of tolerance '
                f'({(depth_delta_m or 0.0) * 1000.0:.1f} mm not in '
                f'[{config.min_part_elevation_m * 1000.0:.0f}, '
                f'{config.max_part_elevation_m * 1000.0:.0f}] mm).'
            ),
        )

    if not orientation_ok:
        excess = abs(orientation_deg) - config.max_orientation_deg
        conf = _clamp(0.86 + 0.11 * min(1.0, excess / 20.0), 0.86, 0.97)
        return (
            False,
            'MISALIGNED',
            round(conf, 4),
            (
                f'Phase {phase}: workpiece misaligned '
                f'({orientation_deg:+.1f} deg exceeds +/-{config.max_orientation_deg:.1f} deg{depth_note}).'
            ),
        )

    if phase == 'pre_op1':
        valid_ratio = blue_ratio + teal_ratio + green_ratio
        if valid_ratio >= config.expected_color_ratio_threshold:
            conf = _clamp(0.86 + 0.08 * min(1.0, valid_ratio) + 0.03 * align_score + depth_bonus, 0.90, 0.99)
            return (
                True,
                'NONE',
                round(conf, 4),
                (
                    f'Phase pre_op1: raw workpiece present & aligned '
                    f'(blue={blue_ratio * 100.0:.1f}%, angle={orientation_deg:+.1f} deg{depth_note}).'
                ),
            )
        return (
            False,
            'WRONG_STAGE_COLOR',
            0.92,
            f'Phase pre_op1: unexpected workpiece color signature (ratio={valid_ratio * 100.0:.1f}%).',
        )

    if phase == 'post_op1':
        assembled_ratio = teal_ratio + green_ratio
        if assembled_ratio >= config.expected_color_ratio_threshold:
            conf = _clamp(
                0.86 + 0.08 * min(1.0, assembled_ratio) + 0.03 * align_score + depth_bonus,
                0.90,
                0.99,
            )
            return (
                True,
                'NONE',
                round(conf, 4),
                (
                    f'Phase post_op1: Op1 sub-assembly verified '
                    f'(teal={teal_ratio * 100.0:.1f}%, angle={orientation_deg:+.1f} deg{depth_note}).'
                ),
            )
        return (
            False,
            'INCOMPLETE_OP1',
            0.93,
            (
                f'Phase post_op1: Op1 transformation not detected '
                f'(teal={teal_ratio * 100.0:.1f}%, blue={blue_ratio * 100.0:.1f}%).'
            ),
        )

    # op2_qc / post_rework_qc (and default QC mode)
    if green_ratio >= config.ok_green_ratio_threshold:
        conf = _clamp(
            0.86 + 0.08 * min(1.0, green_ratio) + 0.03 * align_score + depth_bonus,
            0.90,
            0.99,
        )
        return (
            True,
            'NONE',
            round(conf, 4),
            (
                f'Phase {phase}: CONFORMING finished workpiece '
                f'(green={green_ratio * 100.0:.1f}%, angle={orientation_deg:+.1f} deg{depth_note}).'
            ),
        )

    return (
        False,
        'SURFACE_COLOR',
        0.91,
        (
            f'Phase {phase}: expected conforming green finish not reached '
            f'(green={green_ratio * 100.0:.1f}%, teal={teal_ratio * 100.0:.1f}%, '
            f'blue={blue_ratio * 100.0:.1f}%).'
        ),
    )


def _draw_corner_brackets(
    canvas: np.ndarray,
    x0: int,
    y0: int,
    x1: int,
    y1: int,
    color: tuple[int, int, int],
    thickness: int = 2,
    length: int = 20,
) -> None:
    cv2.rectangle(canvas, (x0, y0), (x1, y1), (110, 125, 140), 1, cv2.LINE_AA)
    corners = [
        ((x0, y0), (x0 + length, y0), (x0, y0 + length)),
        ((x1, y0), (x1 - length, y0), (x1, y0 + length)),
        ((x0, y1), (x0 + length, y1), (x0, y1 - length)),
        ((x1, y1), (x1 - length, y1), (x1, y1 - length)),
    ]
    for origin, pt_h, pt_v in corners:
        cv2.line(canvas, origin, pt_h, color, thickness, cv2.LINE_AA)
        cv2.line(canvas, origin, pt_v, color, thickness, cv2.LINE_AA)


def _render_hud_overlay(
    rgb_bgr: np.ndarray,
    metrics: dict[str, Any],
    contour_full: np.ndarray | None,
    box_full: np.ndarray | None,
    raw_axis_deg: float | None,
) -> np.ndarray:
    """Render an industrial ZED 2 quality-control HUD overlay onto a BGR frame."""
    annotated = rgb_bgr.copy()
    img_h, img_w = annotated.shape[:2]
    font = cv2.FONT_HERSHEY_SIMPLEX

    x0, y0, x1, y1 = metrics['roi_xyxy']
    conforming = bool(metrics['conforming'])
    part_detected = bool(metrics['part_detected'])
    orientation_ok = bool(metrics['orientation_ok'])

    # 1. ROI bracket frame
    roi_color = (70, 225, 110) if conforming else (60, 140, 255)
    _draw_corner_brackets(annotated, x0, y0, x1, y1, roi_color, thickness=2, length=22)
    cv2.putText(
        annotated,
        'QC ROI',
        (x0 + 6, max(44, y0 + 16)),
        font,
        0.42,
        roi_color,
        1,
        cv2.LINE_AA,
    )

    # 2. Detected workpiece contour, rotated bounding box, centroid & principal axis
    if part_detected and contour_full is not None and box_full is not None:
        cv2.drawContours(annotated, [contour_full], -1, (255, 225, 60), 2, cv2.LINE_AA)
        box_color = (60, 240, 80) if orientation_ok else (40, 75, 255)
        cv2.drawContours(annotated, [np.int32(np.round(box_full))], 0, box_color, 2, cv2.LINE_AA)

        centroid = metrics['centroid_px']
        if centroid is not None:
            cx, cy = int(round(centroid[0])), int(round(centroid[1]))
            cv2.drawMarker(
                annotated,
                (cx, cy),
                (255, 255, 255),
                cv2.MARKER_CROSS,
                16,
                2,
                cv2.LINE_AA,
            )
            if raw_axis_deg is not None:
                rad = math.radians(raw_axis_deg)
                dx = int(round(math.cos(rad) * 44.0))
                dy = int(round(math.sin(rad) * 44.0))
                cv2.arrowedLine(
                    annotated,
                    (cx - dx // 2, cy - dy // 2),
                    (cx + dx, cy + dy),
                    box_color,
                    2,
                    cv2.LINE_AA,
                    tipLength=0.22,
                )

    # 3. Top dark-glass header bar
    header_h = 36
    overlay = annotated.copy()
    cv2.rectangle(overlay, (0, 0), (img_w, header_h), (18, 22, 28), -1)
    cv2.addWeighted(overlay, 0.78, annotated, 0.22, 0.0, annotated)
    cv2.line(annotated, (0, header_h), (img_w, header_h), (70, 85, 100), 1)

    station_tag = str(metrics['station_id']).upper().replace('_', ' ')
    phase_tag = str(metrics['inspection_phase']).upper()
    part_tag = f" | {metrics['part_id']}" if metrics.get('part_id') else ''
    header_text = f'ZED 2 QC | {station_tag} | {phase_tag}{part_tag}'
    cv2.putText(
        annotated,
        header_text,
        (10, 23),
        font,
        0.50,
        (240, 245, 250),
        1,
        cv2.LINE_AA,
    )

    source_badge = f"[{metrics['source_label']}]"
    is_live = 'LIVE' in str(metrics['source_label']).upper()
    badge_color = (90, 235, 150) if is_live else (55, 200, 255)
    (badge_w, _), _ = cv2.getTextSize(source_badge, font, 0.44, 1)
    badge_x = max(10, img_w - badge_w - 14)
    cv2.rectangle(
        annotated,
        (badge_x - 5, 6),
        (img_w - 6, header_h - 6),
        badge_color,
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        annotated,
        source_badge,
        (badge_x, 22),
        font,
        0.44,
        badge_color,
        1,
        cv2.LINE_AA,
    )

    # 4. Left telemetry readout card
    panel_x0, panel_y0 = 10, header_h + 8
    panel_w, panel_h = 250, 126
    overlay = annotated.copy()
    cv2.rectangle(
        overlay,
        (panel_x0, panel_y0),
        (panel_x0 + panel_w, panel_y0 + panel_h),
        (16, 20, 26),
        -1,
    )
    cv2.addWeighted(overlay, 0.72, annotated, 0.28, 0.0, annotated)
    cv2.rectangle(
        annotated,
        (panel_x0, panel_y0),
        (panel_x0 + panel_w, panel_y0 + panel_h),
        (65, 80, 96),
        1,
    )

    if metrics['depth_valid'] and metrics['depth_delta_m'] is not None:
        depth_state = 'OK' if metrics['depth_ok'] else 'NOK'
        depth_line = f"DEPTH : {metrics['depth_delta_m'] * 1000.0:+.1f} mm [{depth_state}]"
    else:
        depth_line = 'DEPTH : N/A (RGB-only)'

    angle_state = 'OK' if orientation_ok else 'NOK'
    part_line = (
        f"PART  : DETECTED ({metrics['area_ratio'] * 100.0:.1f}%)"
        if part_detected
        else 'PART  : ABSENT'
    )
    telemetry_lines = [
        (part_line, (235, 242, 248)),
        (
            f"ANGLE : {metrics['orientation_deg']:+.1f} deg [{angle_state}]",
            (110, 235, 130) if orientation_ok else (90, 110, 255),
        ),
        (
            f"RED/GRN: {metrics['red_ratio'] * 100.0:.1f}% / {metrics['green_ratio'] * 100.0:.1f}%",
            (220, 230, 240),
        ),
        (
            f"TEL/BLU: {metrics['teal_ratio'] * 100.0:.1f}% / {metrics['blue_ratio'] * 100.0:.1f}%",
            (220, 230, 240),
        ),
        (
            depth_line,
            (110, 235, 130) if metrics['depth_ok'] else (90, 110, 255),
        ),
        (
            f"CONF  : {metrics['confidence'] * 100.0:.1f}%  DEFECT: {metrics['defect_type']}",
            (235, 242, 248),
        ),
    ]
    for idx, (text, color) in enumerate(telemetry_lines):
        cv2.putText(
            annotated,
            text,
            (panel_x0 + 8, panel_y0 + 18 + idx * 19),
            font,
            0.41,
            color,
            1,
            cv2.LINE_AA,
        )

    # 5. Prominent bottom CONFORMING / NON-CONFORMING verdict banner
    banner_h = 42
    banner_y0 = max(header_h + 1, img_h - banner_h)
    banner_bgr = (34, 150, 46) if conforming else (34, 34, 204)
    overlay = annotated.copy()
    cv2.rectangle(overlay, (0, banner_y0), (img_w, img_h), banner_bgr, -1)
    cv2.addWeighted(overlay, 0.86, annotated, 0.14, 0.0, annotated)
    cv2.line(annotated, (0, banner_y0), (img_w, banner_y0), (240, 245, 250), 1)

    banner_text = (
        f'CONFORMING [OK]  |  {phase_tag}'
        if conforming
        else f"NON-CONFORMING [NOK]  |  {metrics['defect_type']}"
    )
    (text_w, text_h), _ = cv2.getTextSize(banner_text, font, 0.64, 2)
    text_x = max(12, (img_w - text_w) // 2)
    text_y = banner_y0 + (banner_h + text_h) // 2 - 2
    cv2.putText(
        annotated,
        banner_text,
        (text_x, text_y),
        font,
        0.64,
        (255, 255, 255),
        2,
        cv2.LINE_AA,
    )

    return annotated


def analyze_inspection_frame(
    rgb_bgr: np.ndarray,
    depth_m: np.ndarray | None,
    station_id: str,
    inspection_phase: str,
    config: Zed2QcConfig,
    *,
    source_label: str = 'LIVE GAZEBO ZED2',
    part_id: str = '',
) -> tuple[dict[str, Any], np.ndarray]:
    """Run the full ZED 2 OpenCV visual quality-control pipeline on an RGB(-D) frame.

    Args:
        rgb_bgr: BGR uint8 image (`H x W x 3`).
        depth_m: Optional float32 depth map in meters (`H x W`), or `None`.
        station_id: Station identifier (`poste_a`, `poste_b`, `zed2_a`, etc.).
        inspection_phase: One of `pre_op1`, `post_op1`, `op2_qc`, `post_rework_qc`.
        config: Loaded `Zed2QcConfig` instance.
        source_label: HUD badge label (`LIVE GAZEBO ZED2` or `TWIN-SYNTH ZED2`).
        part_id: Optional workpiece identifier stamped on the HUD and metrics.

    Returns:
        Tuple `(metrics_dict, annotated_bgr)` with all inspection fields and the
        rendered BGR HUD frame.
    """
    if rgb_bgr is None:
        raise ValueError('rgb_bgr image must not be None.')
    frame = np.asarray(rgb_bgr)
    if frame.ndim != 3 or frame.shape[2] != 3 or frame.size == 0:
        raise ValueError(f'Expected HxWx3 BGR image, got shape {frame.shape}.')
    if frame.dtype != np.uint8:
        frame = np.clip(frame, 0, 255).astype(np.uint8)

    norm_station = normalize_station_id(station_id)
    phase = normalize_inspection_phase(inspection_phase)
    station_cfg = config.get_station(norm_station)

    img_h, img_w = frame.shape[:2]
    roi_xyxy = _compute_roi_bounds(img_w, img_h, station_cfg.roi_norm)
    x0, y0, x1, y1 = roi_xyxy
    roi_bgr = frame[y0:y1, x0:x1]
    roi_area = float(max(1, (x1 - x0) * (y1 - y0)))

    hsv_roi = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)

    mask_blue = _clean_binary_mask(
        _compute_hsv_mask(hsv_roi, config.hsv_ranges['raw_blue']),
        config.morph_kernel_size,
    )
    mask_teal = _clean_binary_mask(
        _compute_hsv_mask(hsv_roi, config.hsv_ranges['op1_teal']),
        config.morph_kernel_size,
    )
    mask_green = _clean_binary_mask(
        _compute_hsv_mask(hsv_roi, config.hsv_ranges['ok_green']),
        config.morph_kernel_size,
    )
    mask_red = _clean_binary_mask(
        _compute_hsv_mask(hsv_roi, config.hsv_ranges['defect_red']),
        config.morph_kernel_size,
    )

    fg_mask = cv2.bitwise_or(
        cv2.bitwise_or(mask_blue, mask_teal),
        cv2.bitwise_or(mask_green, mask_red),
    )
    fg_mask = _clean_binary_mask(fg_mask, config.morph_kernel_size)

    contours, _ = cv2.findContours(fg_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    # Prepare aligned ROI depth plane for optional overhead robot-arm rejection.
    depth_roi_aligned: np.ndarray | None = None
    approx_table_depth = float(config.nominal_table_depth_m)
    if depth_m is not None:
        depth_arr = np.asarray(depth_m, dtype=np.float32)
        if depth_arr.ndim == 3 and depth_arr.shape[2] == 1:
            depth_arr = depth_arr[:, :, 0]
        if depth_arr.ndim == 2 and depth_arr.size > 0:
            if depth_arr.shape[0] != img_h or depth_arr.shape[1] != img_w:
                depth_arr = cv2.resize(depth_arr, (img_w, img_h), interpolation=cv2.INTER_NEAREST)
            depth_roi_aligned = depth_arr[y0:y1, x0:x1]
            valid_roi_d = depth_roi_aligned[
                np.isfinite(depth_roi_aligned)
                & (depth_roi_aligned > config.min_valid_depth_m)
                & (depth_roi_aligned < config.max_valid_depth_m)
            ]
            if valid_roi_d.size >= config.min_table_depth_pixels:
                approx_table_depth = float(np.percentile(valid_roi_d, 75))

    non_blue_mask = cv2.bitwise_or(cv2.bitwise_or(mask_teal, mask_green), mask_red)
    candidates: list[tuple[bool, float, np.ndarray]] = []
    for contour in contours:
        area = float(cv2.contourArea(contour))
        ratio = area / roi_area
        if (
            area < float(config.min_contour_area_px)
            or ratio < config.min_part_area_ratio
            or ratio > config.max_part_area_ratio
        ):
            continue

        cand_mask = np.zeros(roi_bgr.shape[:2], dtype=np.uint8)
        cv2.drawContours(cand_mask, [contour], -1, 255, thickness=-1)

        if depth_roi_aligned is not None:
            cand_d = depth_roi_aligned[
                (cand_mask > 0)
                & np.isfinite(depth_roi_aligned)
                & (depth_roi_aligned > config.min_valid_depth_m)
                & (depth_roi_aligned < config.max_valid_depth_m)
            ]
            if cand_d.size >= config.min_part_depth_pixels:
                elev = approx_table_depth - float(np.median(cand_d))
                if elev > config.max_robot_filter_elevation_m:
                    continue

        cand_px = float(max(1, int(np.count_nonzero(cand_mask))))
        non_blue_ratio = float(np.count_nonzero(cv2.bitwise_and(non_blue_mask, cand_mask))) / cand_px
        prefer_non_blue = phase in {'post_op1', 'op2_qc', 'post_rework_qc'} and non_blue_ratio >= 0.30
        candidates.append((prefer_non_blue, area, contour))

    best_contour: np.ndarray | None = None
    best_area = 0.0
    if candidates:
        preferred = [item for item in candidates if item[0]]
        pool = preferred if preferred else candidates
        _, best_area, best_contour = max(pool, key=lambda item: item[1])

    area_ratio = best_area / roi_area
    part_detected = best_contour is not None

    orientation_deg = 0.0
    raw_axis_deg: float | None = None
    orientation_ok = False
    centroid_px: tuple[float, float] | None = None
    bbox_xywh: tuple[int, int, int, int] | None = None
    contour_full: np.ndarray | None = None
    box_full: np.ndarray | None = None
    part_mask_roi: np.ndarray | None = None
    red_ratio = 0.0
    green_ratio = 0.0
    blue_ratio = 0.0
    teal_ratio = 0.0

    if part_detected and best_contour is not None:
        part_mask_roi = np.zeros(roi_bgr.shape[:2], dtype=np.uint8)
        cv2.drawContours(part_mask_roi, [best_contour], -1, 255, thickness=-1)
        part_pixels = float(max(1, int(np.count_nonzero(part_mask_roi))))

        red_ratio = float(np.count_nonzero(cv2.bitwise_and(mask_red, part_mask_roi))) / part_pixels
        green_ratio = (
            float(np.count_nonzero(cv2.bitwise_and(mask_green, part_mask_roi))) / part_pixels
        )
        blue_ratio = (
            float(np.count_nonzero(cv2.bitwise_and(mask_blue, part_mask_roi))) / part_pixels
        )
        teal_ratio = (
            float(np.count_nonzero(cv2.bitwise_and(mask_teal, part_mask_roi))) / part_pixels
        )

        rect = cv2.minAreaRect(best_contour)
        orientation_deg, raw_axis_deg, box_roi = _extract_orientation_deg(
            rect,
            nominal_deg=station_cfg.nominal_orientation_deg,
            symmetry_deg=config.alignment_symmetry_deg,
        )
        orientation_ok = abs(orientation_deg) <= config.max_orientation_deg

        moments = cv2.moments(best_contour)
        if abs(moments['m00']) > 1e-6:
            cx_roi = moments['m10'] / moments['m00']
            cy_roi = moments['m01'] / moments['m00']
        else:
            cx_roi, cy_roi = rect[0]
        centroid_px = (float(cx_roi + x0), float(cy_roi + y0))

        bx, by, bw, bh = cv2.boundingRect(best_contour)
        bbox_xywh = (int(bx + x0), int(by + y0), int(bw), int(bh))

        offset = np.array([[x0, y0]], dtype=np.int32)
        contour_full = best_contour + offset.reshape(1, 1, 2)
        box_full = box_roi + np.array([x0, y0], dtype=np.float32)

    depth_info = _compute_depth_metrics(
        depth_m=depth_m,
        rgb_shape=(img_h, img_w),
        roi_xyxy=roi_xyxy,
        part_mask_roi=part_mask_roi,
        config=config,
    )

    conforming, defect_type, confidence, summary = _evaluate_verdict(
        phase=phase,
        part_detected=part_detected,
        orientation_ok=orientation_ok,
        orientation_deg=orientation_deg,
        depth_valid=bool(depth_info['depth_valid']),
        depth_ok=bool(depth_info['depth_ok']),
        depth_delta_m=depth_info['depth_delta_m'],
        red_ratio=red_ratio,
        green_ratio=green_ratio,
        blue_ratio=blue_ratio,
        teal_ratio=teal_ratio,
        config=config,
    )

    estimated_position = _estimate_world_position(
        centroid_px=centroid_px,
        img_shape=(img_h, img_w),
        part_depth_m=depth_info['part_depth_m'],
        station_cfg=station_cfg,
        config=config,
    )

    metrics: dict[str, Any] = {
        'station_id': norm_station,
        'status_station_id': station_cfg.status_station_id,
        'inspection_phase': phase,
        'part_id': part_id,
        'part_detected': part_detected,
        'orientation_ok': orientation_ok,
        'conforming': conforming,
        'defect_type': defect_type,
        'confidence': float(confidence),
        'orientation_deg': round(float(orientation_deg), 3),
        'red_ratio': round(float(red_ratio), 4),
        'green_ratio': round(float(green_ratio), 4),
        'blue_ratio': round(float(blue_ratio), 4),
        'teal_ratio': round(float(teal_ratio), 4),
        'area_ratio': round(float(area_ratio), 4),
        'contour_area_px': round(float(best_area), 2),
        'centroid_px': centroid_px,
        'bbox_xywh': bbox_xywh,
        'roi_xyxy': roi_xyxy,
        'depth_valid': bool(depth_info['depth_valid']),
        'depth_ok': bool(depth_info['depth_ok']),
        'depth_delta_m': (
            round(float(depth_info['depth_delta_m']), 4)
            if depth_info['depth_delta_m'] is not None
            else None
        ),
        'part_depth_m': (
            round(float(depth_info['part_depth_m']), 4)
            if depth_info['part_depth_m'] is not None
            else None
        ),
        'table_depth_m': (
            round(float(depth_info['table_depth_m']), 4)
            if depth_info['table_depth_m'] is not None
            else None
        ),
        'estimated_position': estimated_position,
        'source_label': source_label,
        'summary': summary,
    }

    annotated_bgr = _render_hud_overlay(
        rgb_bgr=frame,
        metrics=metrics,
        contour_full=contour_full,
        box_full=box_full,
        raw_axis_deg=raw_axis_deg,
    )
    return metrics, annotated_bgr


def _resolve_synthetic_appearance(
    stage: str,
    simulated_defect: bool,
    defect_type: str,
    config: Zed2QcConfig,
) -> tuple[str, float, float, bool]:
    """Choose `(color_key, angle_deg, elevation_m, effective_present)` for twin synthesis."""
    st = (stage or '').strip().lower()
    dtype = (defect_type or '').strip().upper()

    if any(tok in st for tok in ('defect', 'nok', 'non_conforming', 'reject')):
        base_color = 'defect_red'
    elif any(tok in st for tok in ('pre_op1', 'raw', 'stock', 'poste_a_in', 'to_poste_a')):
        base_color = 'raw_blue'
    elif any(
        tok in st
        for tok in ('post_op1', 'op1', 'assem', 'montrac', 'bridge', 'poste_b_in', 'slot_1')
    ):
        base_color = 'op1_teal'
    elif any(
        tok in st
        for tok in ('op2', 'rework', 'finish', 'expedition', 'conform', 'ok', 'done', 'shipped')
    ):
        base_color = 'ok_green'
    else:
        base_color = 'raw_blue'

    angle_deg = 0.0
    elevation_m = WORKPIECE_ELEVATIONS_M[base_color]

    if simulated_defect:
        if 'ABSENT' in dtype:
            return base_color, 0.0, elevation_m, False
        if 'HEIGHT' in dtype or 'DEPTH' in dtype:
            return base_color, 0.0, 0.008, True
        if 'MISALIGN' in dtype and 'COLOR' not in dtype and 'SURFACE' not in dtype:
            return base_color, float(config.synthetic_defect_angle_deg), elevation_m, True
        return (
            'defect_red',
            float(config.synthetic_defect_angle_deg),
            WORKPIECE_ELEVATIONS_M['defect_red'],
            True,
        )

    if base_color == 'defect_red':
        angle_deg = float(config.synthetic_defect_angle_deg)

    return base_color, angle_deg, elevation_m, True


def render_synthetic_zed2_frame(
    station_id: str,
    stage: str,
    simulated_defect: bool,
    defect_type: str,
    part_present: bool,
    config: Zed2QcConfig | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Render a photorealistic 640x480 top-down simulated ZED 2 RGB + depth frame.

    Used ONLY as an explicit headless fallback when `allow_synthetic_fallback:=true`
    and no live Gazebo Ogre2 camera frames have arrived yet. Output frames are fed
    directly into the exact same `analyze_inspection_frame()` OpenCV pipeline.

    Returns:
        `(rgb_bgr, depth_m)` where `rgb_bgr` is `(H, W, 3)` uint8 BGR and
        `depth_m` is `(H, W)` float32 in meters.
    """
    cfg = config if config is not None else Zed2QcConfig.default()
    width = int(cfg.synthetic_width)
    height = int(cfg.synthetic_height)
    norm_station = normalize_station_id(station_id)

    # Deterministic PRNG keeps headless fallback visually natural and unit tests repeatable.
    rng = np.random.default_rng(seed=31501 if norm_station == 'poste_a' else 31502)

    # 1. Brushed aluminum / dark industrial steel table (strictly low saturation -> S <= 8)
    yy, xx = np.mgrid[0:height, 0:width].astype(np.float32)
    dist_norm = np.hypot((xx - width * 0.5) / (width * 0.5), (yy - height * 0.5) / (height * 0.5))
    vignette = np.clip(1.0 - 0.16 * (dist_norm ** 2), 0.78, 1.0)
    brushed = rng.normal(0.0, 2.2, size=(height, 1)).astype(np.float32)
    grain = rng.normal(0.0, 1.5, size=(height, width)).astype(np.float32)
    base_luma = np.clip(92.0 * vignette + brushed + grain, 48.0, 128.0).astype(np.uint8)
    rgb_bgr = np.stack([base_luma, base_luma, base_luma], axis=-1)

    # Industrial table surface depth plane (~1.13 m from overhead ZED 2)
    table_depth = float(cfg.nominal_table_depth_m)
    depth_m = (table_depth + rng.normal(0.0, 0.001, size=(height, width))).astype(np.float32)

    # Subtle T-slot table grooves and fixture nest (neutral grey)
    for gy in range(60, height, 60):
        cv2.line(rgb_bgr, (0, gy), (width, gy), (64, 64, 64), 2)
        cv2.line(rgb_bgr, (0, gy + 2), (width, gy + 2), (112, 112, 112), 1)

    cx, cy = width // 2, height // 2
    nest_w, nest_h = 210, 150
    nx0, ny0 = cx - nest_w // 2, cy - nest_h // 2
    nx1, ny1 = cx + nest_w // 2, cy + nest_h // 2
    cv2.rectangle(rgb_bgr, (nx0 - 10, ny0 - 10), (nx1 + 10, ny1 + 10), (54, 54, 54), -1)
    cv2.rectangle(rgb_bgr, (nx0, ny0), (nx1, ny1), (72, 72, 72), -1)
    cv2.rectangle(rgb_bgr, (nx0, ny0), (nx1, ny1), (118, 118, 118), 2)

    # Fixture mounting bolts (neutral metallic grey)
    for bx, by in [
        (nx0 - 4, ny0 - 4),
        (nx1 + 4, ny0 - 4),
        (nx0 - 4, ny1 + 4),
        (nx1 + 4, ny1 + 4),
    ]:
        cv2.circle(rgb_bgr, (bx, by), 5, (128, 128, 128), -1, cv2.LINE_AA)
        cv2.circle(rgb_bgr, (bx, by), 2, (48, 48, 48), -1, cv2.LINE_AA)

    # Slight elevation for fixture surround lip
    depth_m[ny0 - 10:ny1 + 10, nx0 - 10:nx1 + 10] -= 0.006

    # Station stencil text outside fixture pocket (neutral grey)
    stencil = 'POSTE A - FIXTURE' if norm_station == 'poste_a' else 'POSTE B - QC FIXTURE'
    cv2.putText(
        rgb_bgr,
        stencil,
        (nx0 - 6, ny1 + 32),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (132, 132, 132),
        1,
        cv2.LINE_AA,
    )

    color_key, angle_deg, elevation_m, effective_present = _resolve_synthetic_appearance(
        stage=stage,
        simulated_defect=simulated_defect,
        defect_type=defect_type,
        config=cfg,
    )

    if part_present and effective_present:
        part_w, part_h = 138, 92  # 1.5:1 aspect ratio matching 0.12 m x 0.08 m workpiece
        base_bgr = np.array(WORKPIECE_BGR_COLORS[color_key], dtype=np.float32)

        def _rotated_poly(center_x: float, center_y: float, w: float, h: float, deg: float) -> np.ndarray:
            rect = ((center_x, center_y), (w, h), deg)
            return np.int32(np.round(cv2.boxPoints(rect)))

        # Soft cast shadow on table
        shadow_poly = _rotated_poly(cx + 7.0, cy + 7.0, part_w + 4.0, part_h + 4.0, angle_deg)
        shadow_layer = rgb_bgr.copy()
        cv2.fillConvexPoly(shadow_layer, shadow_poly, (28, 28, 28), cv2.LINE_AA)
        cv2.addWeighted(shadow_layer, 0.55, rgb_bgr, 0.45, 0.0, rgb_bgr)

        # Crisp workpiece body + chamfered top highlight + subtle recessed center feature
        part_poly = _rotated_poly(float(cx), float(cy), float(part_w), float(part_h), angle_deg)
        part_mask = np.zeros((height, width), dtype=np.uint8)
        cv2.fillConvexPoly(part_mask, part_poly, 255)

        # Subtle directional lighting gradient while preserving exact contract HSV hue
        light_grad = (
            0.90
            + 0.14 * ((width - xx) / max(1.0, float(width)))
            + 0.06 * ((height - yy) / max(1.0, float(height)))
        )
        shaded = np.empty((height, width, 3), dtype=np.uint8)
        for ch in range(3):
            shaded[:, :, ch] = np.clip(base_bgr[ch] * light_grad, 12.0, 255.0).astype(np.uint8)

        rgb_bgr[part_mask > 0] = shaded[part_mask > 0]

        # Chamfered inner face & machined pocket (same hue, slightly brighter/darker value)
        inner_poly = _rotated_poly(float(cx), float(cy), float(part_w - 14), float(part_h - 14), angle_deg)
        bright_edge = tuple(int(min(255, round(c * 1.12))) for c in base_bgr)
        dark_edge = tuple(int(max(10, round(c * 0.72))) for c in base_bgr)
        cv2.polylines(rgb_bgr, [part_poly], True, dark_edge, 2, cv2.LINE_AA)
        cv2.polylines(rgb_bgr, [inner_poly], True, bright_edge, 1, cv2.LINE_AA)

        pocket_poly = _rotated_poly(float(cx), float(cy), 38.0, 24.0, angle_deg)
        pocket_color = tuple(int(max(12, round(c * 0.80))) for c in base_bgr)
        cv2.fillConvexPoly(rgb_bgr, pocket_poly, pocket_color, cv2.LINE_AA)

        # Update depth map with true workpiece elevation above table plane
        part_depth = float(table_depth - elevation_m)
        part_noise = rng.normal(0.0, 0.0005, size=(height, width)).astype(np.float32)
        depth_m[part_mask > 0] = (part_depth + part_noise)[part_mask > 0]

    return rgb_bgr, depth_m
