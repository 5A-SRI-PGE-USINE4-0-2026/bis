"""Comprehensive pytest suite for `usine40_perception` (pure-Python, no Gazebo/ROS needed)."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from usine40_perception.vision_qc import (
    Zed2QcConfig,
    analyze_inspection_frame,
    normalize_station_id,
    render_synthetic_zed2_frame,
)
from usine40_perception.zed2_inspection_node import (
    decode_ros_depth_image,
    decode_ros_rgb_image,
    infer_synthetic_scene_from_workpiece,
)

CONFIG_PATH = Path(__file__).resolve().parent.parent / 'config' / 'zed2_qc_params.yaml'


@pytest.fixture(scope='module')
def qc_config() -> Zed2QcConfig:
    assert CONFIG_PATH.is_file(), f'Missing YAML config at {CONFIG_PATH}'
    return Zed2QcConfig.from_yaml(CONFIG_PATH)


def test_config_loads_from_yaml(qc_config: Zed2QcConfig) -> None:
    assert set(qc_config.hsv_ranges.keys()) >= {'raw_blue', 'op1_teal', 'ok_green', 'defect_red'}
    assert len(qc_config.hsv_ranges['defect_red']) == 2
    assert 'poste_a' in qc_config.stations
    assert 'poste_b' in qc_config.stations
    assert qc_config.stations['poste_a'].status_station_id == 'zed2_a'
    assert qc_config.stations['poste_b'].status_station_id == 'zed2_b'
    assert qc_config.max_orientation_deg > 0.0
    assert qc_config.min_part_elevation_m < qc_config.max_part_elevation_m


def test_station_id_normalization() -> None:
    assert normalize_station_id('poste_a') == 'poste_a'
    assert normalize_station_id('zed2_a') == 'poste_a'
    assert normalize_station_id('ZED2_POSTE_A') == 'poste_a'
    assert normalize_station_id('poste_b') == 'poste_b'
    assert normalize_station_id('zed2_b') == 'poste_b'
    assert normalize_station_id('zed2_poste_b') == 'poste_b'


def test_phase_pre_op1_raw_blue_conforming(qc_config: Zed2QcConfig) -> None:
    rgb, depth = render_synthetic_zed2_frame(
        station_id='poste_a',
        stage='raw',
        simulated_defect=False,
        defect_type='',
        part_present=True,
        config=qc_config,
    )
    metrics, annotated = analyze_inspection_frame(
        rgb,
        depth,
        station_id='poste_a',
        inspection_phase='pre_op1',
        config=qc_config,
        source_label='TWIN-SYNTH ZED2',
        part_id='PART-001',
    )
    assert metrics['part_detected'] is True
    assert metrics['orientation_ok'] is True
    assert metrics['conforming'] is True
    assert metrics['defect_type'] == 'NONE'
    assert metrics['blue_ratio'] >= 0.85
    assert abs(metrics['orientation_deg']) <= 2.0
    assert metrics['depth_valid'] is True
    assert metrics['depth_ok'] is True
    assert 0.045 <= metrics['depth_delta_m'] <= 0.075
    assert 0.90 <= metrics['confidence'] <= 0.99
    assert annotated.shape == rgb.shape


def test_phase_post_op1_teal_conforming_and_raw_blue_rejected(qc_config: Zed2QcConfig) -> None:
    rgb_teal, depth_teal = render_synthetic_zed2_frame(
        station_id='poste_a',
        stage='op1_ok',
        simulated_defect=False,
        defect_type='',
        part_present=True,
        config=qc_config,
    )
    metrics_ok, _ = analyze_inspection_frame(
        rgb_teal,
        depth_teal,
        station_id='poste_a',
        inspection_phase='post_op1',
        config=qc_config,
    )
    assert metrics_ok['part_detected'] is True
    assert metrics_ok['conforming'] is True
    assert metrics_ok['defect_type'] == 'NONE'
    assert metrics_ok['teal_ratio'] >= 0.85
    assert 0.90 <= metrics_ok['confidence'] <= 0.99

    # Raw blue part that never got processed by Op1 should fail post_op1
    rgb_raw, depth_raw = render_synthetic_zed2_frame(
        station_id='poste_a',
        stage='raw',
        simulated_defect=False,
        defect_type='',
        part_present=True,
        config=qc_config,
    )
    metrics_fail, _ = analyze_inspection_frame(
        rgb_raw,
        depth_raw,
        station_id='poste_a',
        inspection_phase='post_op1',
        config=qc_config,
    )
    assert metrics_fail['part_detected'] is True
    assert metrics_fail['conforming'] is False
    assert metrics_fail['defect_type'] == 'INCOMPLETE_OP1'


def test_phase_op2_qc_conforming_green(qc_config: Zed2QcConfig) -> None:
    rgb, depth = render_synthetic_zed2_frame(
        station_id='poste_b',
        stage='op2_ok',
        simulated_defect=False,
        defect_type='',
        part_present=True,
        config=qc_config,
    )
    metrics, annotated = analyze_inspection_frame(
        rgb,
        depth,
        station_id='poste_b',
        inspection_phase='op2_qc',
        config=qc_config,
        source_label='LIVE GAZEBO ZED2',
        part_id='PART-002',
    )
    assert metrics['part_detected'] is True
    assert metrics['orientation_ok'] is True
    assert metrics['conforming'] is True
    assert metrics['defect_type'] == 'NONE'
    assert metrics['green_ratio'] >= 0.85
    assert metrics['red_ratio'] <= 0.05
    assert abs(metrics['orientation_deg']) <= 2.0
    assert 0.90 <= metrics['confidence'] <= 0.99
    assert metrics['depth_valid'] is True
    assert metrics['depth_ok'] is True
    assert 0.065 <= metrics['depth_delta_m'] <= 0.095

    # Estimated world position should lie near Poste B camera/fixture
    wx, wy, wz = metrics['estimated_position']
    assert -15.5 <= wx <= -14.2
    assert -3.6 <= wy <= -2.3
    assert 0.45 <= wz <= 0.90
    assert annotated.shape == (480, 640, 3)


def test_phase_op2_qc_defective_red_and_misaligned(qc_config: Zed2QcConfig) -> None:
    rgb, depth = render_synthetic_zed2_frame(
        station_id='poste_b',
        stage='op2_qc',
        simulated_defect=True,
        defect_type='SURFACE_COLOR',
        part_present=True,
        config=qc_config,
    )
    metrics, annotated = analyze_inspection_frame(
        rgb,
        depth,
        station_id='poste_b',
        inspection_phase='op2_qc',
        config=qc_config,
    )
    assert metrics['part_detected'] is True
    assert metrics['conforming'] is False
    assert metrics['defect_type'] == 'SURFACE_COLOR'
    assert metrics['red_ratio'] >= 0.85
    assert metrics['green_ratio'] <= 0.05
    assert metrics['orientation_ok'] is False
    assert abs(metrics['orientation_deg']) >= 20.0
    assert annotated.shape == rgb.shape


def test_phase_op2_qc_misaligned_only_defect(qc_config: Zed2QcConfig) -> None:
    rgb, depth = render_synthetic_zed2_frame(
        station_id='poste_b',
        stage='op2_ok',
        simulated_defect=True,
        defect_type='MISALIGNED',
        part_present=True,
        config=qc_config,
    )
    metrics, _ = analyze_inspection_frame(
        rgb,
        depth,
        station_id='poste_b',
        inspection_phase='op2_qc',
        config=qc_config,
    )
    assert metrics['part_detected'] is True
    assert metrics['green_ratio'] >= 0.85
    assert metrics['red_ratio'] <= 0.05
    assert metrics['orientation_ok'] is False
    assert abs(metrics['orientation_deg']) >= 20.0
    assert metrics['conforming'] is False
    assert metrics['defect_type'] == 'MISALIGNED'


def test_phase_post_rework_qc_conforming_after_staubli_rework(qc_config: Zed2QcConfig) -> None:
    rgb, depth = render_synthetic_zed2_frame(
        station_id='poste_b',
        stage='reworked',
        simulated_defect=False,
        defect_type='',
        part_present=True,
        config=qc_config,
    )
    metrics, _ = analyze_inspection_frame(
        rgb,
        depth,
        station_id='poste_b',
        inspection_phase='post_rework_qc',
        config=qc_config,
        part_id='PART-003',
    )
    assert metrics['part_detected'] is True
    assert metrics['orientation_ok'] is True
    assert metrics['conforming'] is True
    assert metrics['defect_type'] == 'NONE'
    assert metrics['green_ratio'] >= 0.85
    assert 0.90 <= metrics['confidence'] <= 0.99


@pytest.mark.parametrize('phase', ['pre_op1', 'post_op1', 'op2_qc', 'post_rework_qc'])
def test_empty_table_absent_all_phases(qc_config: Zed2QcConfig, phase: str) -> None:
    station = 'poste_a' if 'op1' in phase else 'poste_b'
    rgb, depth = render_synthetic_zed2_frame(
        station_id=station,
        stage=phase,
        simulated_defect=False,
        defect_type='',
        part_present=False,
        config=qc_config,
    )
    metrics, annotated = analyze_inspection_frame(
        rgb,
        depth,
        station_id=station,
        inspection_phase=phase,
        config=qc_config,
    )
    assert metrics['part_detected'] is False
    assert metrics['orientation_ok'] is False
    assert metrics['conforming'] is False
    assert metrics['defect_type'] == 'ABSENT'
    assert metrics['red_ratio'] == 0.0
    assert metrics['green_ratio'] == 0.0
    assert metrics['estimated_position'] == (0.0, 0.0, 0.0)
    assert annotated.shape == rgb.shape


def test_depth_anomalies_low_and_high_elevation(qc_config: Zed2QcConfig) -> None:
    # 1. Flat / too low elevation (e.g. painted sticker on table, 8 mm)
    rgb_low, depth_low = render_synthetic_zed2_frame(
        station_id='poste_b',
        stage='op2_ok',
        simulated_defect=True,
        defect_type='HEIGHT_ANOMALY',
        part_present=True,
        config=qc_config,
    )
    metrics_low, _ = analyze_inspection_frame(
        rgb_low,
        depth_low,
        station_id='poste_b',
        inspection_phase='op2_qc',
        config=qc_config,
    )
    assert metrics_low['part_detected'] is True
    assert metrics_low['depth_valid'] is True
    assert metrics_low['depth_ok'] is False
    assert metrics_low['depth_delta_m'] < qc_config.min_part_elevation_m
    assert metrics_low['conforming'] is False
    assert metrics_low['defect_type'] == 'HEIGHT_ANOMALY'

    # 2. Stacked / too tall elevation (~250 mm above table)
    rgb_ok, depth_ok = render_synthetic_zed2_frame(
        station_id='poste_b',
        stage='op2_ok',
        simulated_defect=False,
        defect_type='',
        part_present=True,
        config=qc_config,
    )
    depth_tall = depth_ok.copy()
    depth_tall[depth_tall < qc_config.nominal_table_depth_m - 0.04] -= 0.17
    metrics_tall, _ = analyze_inspection_frame(
        rgb_ok,
        depth_tall,
        station_id='poste_b',
        inspection_phase='op2_qc',
        config=qc_config,
    )
    assert metrics_tall['depth_valid'] is True
    assert metrics_tall['depth_ok'] is False
    assert metrics_tall['depth_delta_m'] > qc_config.max_part_elevation_m
    assert metrics_tall['conforming'] is False
    assert metrics_tall['defect_type'] == 'HEIGHT_ANOMALY'


def test_rgb_only_graceful_when_depth_none_or_nan(qc_config: Zed2QcConfig) -> None:
    rgb, _ = render_synthetic_zed2_frame(
        station_id='poste_b',
        stage='op2_ok',
        simulated_defect=False,
        defect_type='',
        part_present=True,
        config=qc_config,
    )
    metrics_none, _ = analyze_inspection_frame(
        rgb,
        None,
        station_id='poste_b',
        inspection_phase='op2_qc',
        config=qc_config,
    )
    assert metrics_none['depth_valid'] is False
    assert metrics_none['depth_ok'] is True
    assert metrics_none['conforming'] is True

    nan_depth = np.full(rgb.shape[:2], np.nan, dtype=np.float32)
    metrics_nan, _ = analyze_inspection_frame(
        rgb,
        nan_depth,
        station_id='poste_b',
        inspection_phase='op2_qc',
        config=qc_config,
    )
    assert metrics_nan['depth_valid'] is False
    assert metrics_nan['conforming'] is True


def test_hud_annotation_shape_dtype_non_mutation_and_banner_colors(qc_config: Zed2QcConfig) -> None:
    rgb_ok, depth_ok = render_synthetic_zed2_frame(
        station_id='poste_b',
        stage='op2_ok',
        simulated_defect=False,
        defect_type='',
        part_present=True,
        config=qc_config,
    )
    rgb_before = rgb_ok.copy()
    _, hud_ok = analyze_inspection_frame(
        rgb_ok,
        depth_ok,
        station_id='poste_b',
        inspection_phase='op2_qc',
        config=qc_config,
        source_label='LIVE GAZEBO ZED2',
        part_id='PART-HUD-OK',
    )
    assert np.array_equal(rgb_ok, rgb_before), 'Input RGB frame must not be mutated in place.'
    assert hud_ok.shape == (480, 640, 3)
    assert hud_ok.dtype == np.uint8
    assert not np.array_equal(hud_ok, rgb_ok), 'HUD overlay must draw onto the output frame.'

    # Bottom banner should be green-dominant for CONFORMING
    banner_ok = hud_ok[-28:, 40:-40, :]
    mean_b_ok, mean_g_ok, mean_r_ok = banner_ok.mean(axis=(0, 1))
    assert mean_g_ok > mean_r_ok + 40.0

    rgb_nok, depth_nok = render_synthetic_zed2_frame(
        station_id='poste_b',
        stage='op2_qc',
        simulated_defect=True,
        defect_type='SURFACE_COLOR',
        part_present=True,
        config=qc_config,
    )
    _, hud_nok = analyze_inspection_frame(
        rgb_nok,
        depth_nok,
        station_id='poste_b',
        inspection_phase='op2_qc',
        config=qc_config,
        source_label='TWIN-SYNTH ZED2',
        part_id='PART-HUD-NOK',
    )
    assert hud_nok.shape == (480, 640, 3)
    assert hud_nok.dtype == np.uint8

    # Bottom banner should be red-dominant for NON-CONFORMING
    banner_nok = hud_nok[-28:, 40:-40, :]
    mean_b_nok, mean_g_nok, mean_r_nok = banner_nok.mean(axis=(0, 1))
    assert mean_r_nok > mean_g_nok + 40.0


def test_ros_image_pure_numpy_decoders() -> None:
    # RGB8 with padded row stride
    rgb_orig = np.zeros((16, 20, 3), dtype=np.uint8)
    rgb_orig[:, :, 0] = 200  # R
    rgb_orig[:, :, 1] = 40   # G
    rgb_orig[:, :, 2] = 10   # B
    padded = np.zeros((16, 64), dtype=np.uint8)
    padded[:, :60] = rgb_orig.reshape((16, 60))
    rgb_msg = SimpleNamespace(
        height=16,
        width=20,
        step=64,
        encoding='rgb8',
        is_bigendian=0,
        data=padded.tobytes(),
    )
    bgr_dec = decode_ros_rgb_image(rgb_msg)
    assert bgr_dec is not None
    assert bgr_dec.shape == (16, 20, 3)
    assert tuple(int(v) for v in bgr_dec[0, 0]) == (10, 40, 200)

    # 32FC1 depth
    depth_orig = np.full((12, 16), 1.07, dtype=np.float32)
    depth_msg = SimpleNamespace(
        height=12,
        width=16,
        step=16 * 4,
        encoding='32FC1',
        is_bigendian=0,
        data=depth_orig.tobytes(),
    )
    depth_dec = decode_ros_depth_image(depth_msg)
    assert depth_dec is not None
    assert depth_dec.shape == (12, 16)
    assert np.allclose(depth_dec, 1.07, atol=1e-5)

    # 16UC1 depth in millimeters (0 -> NaN)
    depth_mm = np.full((10, 10), 1130, dtype=np.uint16)
    depth_mm[0, 0] = 0
    depth_u16_msg = SimpleNamespace(
        height=10,
        width=10,
        step=10 * 2,
        encoding='16UC1',
        is_bigendian=0,
        data=depth_mm.tobytes(),
    )
    depth_u16 = decode_ros_depth_image(depth_u16_msg)
    assert depth_u16 is not None
    assert np.isnan(depth_u16[0, 0])
    assert abs(float(depth_u16[5, 5]) - 1.13) < 1e-4


def test_workpiece_scene_inference_for_synthetic_fallback(qc_config: Zed2QcConfig) -> None:
    wp_at_a = SimpleNamespace(
        part_id='WP-10',
        stage='raw',
        holder='poste_a_fixture',
        quality_status='PENDING',
        simulated_defect=True,  # Scheduled for Op2 defect later
        defect_type='SURFACE_COLOR',
        pose=SimpleNamespace(position=SimpleNamespace(x=-10.85, y=-2.95, z=0.66)),
    )
    present_a, stage_a, defect_a, _, pid_a = infer_synthetic_scene_from_workpiece(
        'poste_a', 'pre_op1', wp_at_a, qc_config, explicit_inspect=True
    )
    assert present_a is True
    assert stage_a == 'raw'
    assert defect_a is False
    assert pid_a == 'WP-10'

    present_b, _, _, _, _ = infer_synthetic_scene_from_workpiece(
        'poste_b', 'op2_qc', wp_at_a, qc_config, explicit_inspect=False
    )
    assert present_b is False

    wp_at_b = SimpleNamespace(
        part_id='WP-10',
        stage='op2_qc',
        holder='poste_b_fixture',
        quality_status='PENDING',
        simulated_defect=True,
        defect_type='SURFACE_COLOR',
        pose=SimpleNamespace(position=SimpleNamespace(x=-14.75, y=-2.95, z=0.66)),
    )
    present_b2, stage_b2, defect_b2, dtype_b2, pid_b2 = infer_synthetic_scene_from_workpiece(
        'poste_b', 'op2_qc', wp_at_b, qc_config, explicit_inspect=True
    )
    assert present_b2 is True
    assert stage_b2 == 'op2_qc'
    assert defect_b2 is True
    assert dtype_b2 == 'SURFACE_COLOR'
    assert pid_b2 == 'WP-10'


def test_vertical_aligned_part_accepted_by_90deg_symmetry(qc_config: Zed2QcConfig) -> None:
    """Verify a workpiece oriented vertically (camera yaw=0 in Gazebo) still passes alignment."""
    rgb, depth = render_synthetic_zed2_frame(
        station_id='poste_b',
        stage='op2_ok',
        simulated_defect=False,
        defect_type='',
        part_present=True,
        config=qc_config,
    )
    # Rotate center crop 90 deg to simulate Gazebo camera with yaw=0 vs yaw=pi/2
    rgb_rot = cv2.rotate(rgb, cv2.ROTATE_90_CLOCKWISE)
    depth_rot = cv2.rotate(depth, cv2.ROTATE_90_CLOCKWISE)
    metrics, _ = analyze_inspection_frame(
        rgb_rot,
        depth_rot,
        station_id='poste_b',
        inspection_phase='op2_qc',
        config=qc_config,
    )
    assert metrics['part_detected'] is True
    assert metrics['orientation_ok'] is True
    assert abs(metrics['orientation_deg']) <= 2.0
    assert metrics['conforming'] is True


def test_overhead_yaskawa_blue_arm_filtered_by_depth(qc_config: Zed2QcConfig) -> None:
    """Verify tall blue Yaskawa HC10 arm links (>0.38 m above table) are ignored."""
    # Case 1: Empty table + blue Yaskawa arm link hovering 0.55 m above table
    rgb_empty, depth_empty = render_synthetic_zed2_frame(
        station_id='poste_b',
        stage='op2_qc',
        simulated_defect=False,
        defect_type='',
        part_present=False,
        config=qc_config,
    )
    # Draw large Yaskawa blue (RGB [0.10, 0.22, 0.62] -> BGR (158, 56, 26)) arm link in ROI
    cv2.rectangle(rgb_empty, (90, 90), (220, 210), (158, 56, 26), -1)
    depth_empty[90:210, 90:220] = qc_config.nominal_table_depth_m - 0.55

    metrics_empty, _ = analyze_inspection_frame(
        rgb_empty,
        depth_empty,
        station_id='poste_b',
        inspection_phase='op2_qc',
        config=qc_config,
    )
    assert metrics_empty['part_detected'] is False
    assert metrics_empty['defect_type'] == 'ABSENT'

    # Case 2: Conforming green part on fixture + blue Yaskawa arm in ROI corner
    rgb_ok, depth_ok = render_synthetic_zed2_frame(
        station_id='poste_b',
        stage='op2_ok',
        simulated_defect=False,
        defect_type='',
        part_present=True,
        config=qc_config,
    )
    cv2.rectangle(rgb_ok, (80, 80), (220, 210), (158, 56, 26), -1)
    depth_ok[80:210, 80:220] = qc_config.nominal_table_depth_m - 0.55

    metrics_ok, _ = analyze_inspection_frame(
        rgb_ok,
        depth_ok,
        station_id='poste_b',
        inspection_phase='op2_qc',
        config=qc_config,
    )
    assert metrics_ok['part_detected'] is True
    assert metrics_ok['conforming'] is True
    assert metrics_ok['defect_type'] == 'NONE'
    assert metrics_ok['green_ratio'] >= 0.85

