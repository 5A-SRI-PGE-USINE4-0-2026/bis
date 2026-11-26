#!/usr/bin/env python3
"""Record a synchronized 1920x1080 H.264 MP4 E2E video of Usine 4.0 Salle 315 (Live IHM + Live Sim).

Simultaneously captures and composites in a strict-minimum ISA-101 graphite layout (#141517):
  - Top bar    (1920x36)  : Single slim 36px graphite header ('Salle 315 · IHM' | phase | 'Gazebo 3D · ZED 2' + safety LED)
  - Left half  (960x1044) : Live Playwright Chromium 1:1 capture of the strict-minimum React IHM
                            (http://localhost:8080/ihm/ connected over ws://localhost:9090)
  - Right top  (944x684)  : Live Gazebo Harmonic 3D Ogre2 overview camera of Salle 315
                            (1:1 mirror with the CAD synoptic: KUKA/Staubli top, Montrac DZI1..4 mid,
                            PAL TIAGo central bay with zero A-B conveyor, Stock/Expedition bottom)
  - Right bot  (2x468x344): Live ZED 2 Poste A & Poste B OpenCV Vision QC streams

Supports both automated full-use-case choreography (default) and passive external stop-file
recording (--passive --stop-file /tmp/stop_usine40_rec).
"""

from __future__ import annotations

import argparse
import math
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from PIL import Image as PilImage, ImageDraw, ImageFont
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import DeleteEntity, SpawnEntity
from sensor_msgs.msg import Image
from usine40_interfaces.action import TiagoTransport
from usine40_interfaces.msg import CellKpi, SafetyStatus, StationStatus, WorkpieceState


def _load_ui_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = (
        [
            '/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf',
            '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
        ]
        if bold
        else [
            '/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf',
            '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
        ]
    )
    for path in candidates:
        if os.path.isfile(path):
            try:
                return ImageFont.truetype(path, size)
            except Exception:
                pass
    return ImageFont.load_default()


def _load_mono_font(size: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    for path in (
        '/usr/share/fonts/truetype/liberation/LiberationMono-Bold.ttf',
        '/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf',
        '/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf',
    ):
        if os.path.isfile(path):
            try:
                return ImageFont.truetype(path, size)
            except Exception:
                pass
    return _load_ui_font(size, bold=True)


def _rpy_to_quat(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return x, y, z, w


def _build_overview_sdf(
    hfov: float = 1.62,
    width: int = 768,
    height: int = 468,
    update_rate: int = 5,
) -> str:
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="usine40_overview_cam">
    <static>true</static>
    <pose>0 0 0 0 0 0</pose>
    <link name="cam_link">
      <sensor name="overview_camera" type="camera">
        <always_on>true</always_on>
        <update_rate>{update_rate}</update_rate>
        <visualize>false</visualize>
        <topic>/usine40/overview_cam/image</topic>
        <camera>
          <horizontal_fov>{hfov:.3f}</horizontal_fov>
          <image>
            <width>{width}</width>
            <height>{height}</height>
            <format>R8G8B8</format>
          </image>
          <clip>
            <near>0.2</near>
            <far>30.0</far>
          </clip>
        </camera>
      </sensor>
    </link>
  </model>
</sdf>
"""


def _decode_image(msg: Image) -> np.ndarray | None:
    if msg.height <= 0 or msg.width <= 0 or not msg.data:
        return None
    enc = msg.encoding.lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ('rgb8', 'bgr8'):
        expected = msg.height * msg.width * 3
        if raw.size < expected:
            return None
        arr = raw[:expected].reshape((msg.height, msg.width, 3))
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR) if enc == 'rgb8' else arr.copy()
    return None


def _fit_cover_bgr(img: np.ndarray, dst_w: int, dst_h: int) -> np.ndarray:
    """Resize preserving aspect ratio via subtle center-crop if aspect differs slightly."""
    src_h, src_w = img.shape[:2]
    if src_w <= 0 or src_h <= 0:
        return np.zeros((dst_h, dst_w, 3), dtype=np.uint8)
    src_ar = src_w / float(src_h)
    dst_ar = dst_w / float(dst_h)
    if abs(src_ar - dst_ar) < 0.025:
        interp = cv2.INTER_AREA if src_w >= dst_w else cv2.INTER_LINEAR
        return cv2.resize(img, (dst_w, dst_h), interpolation=interp)
    if src_ar > dst_ar:
        crop_w = max(1, int(round(src_h * dst_ar)))
        x0 = (src_w - crop_w) // 2
        cropped = img[:, x0 : x0 + crop_w]
    else:
        crop_h = max(1, int(round(src_w / dst_ar)))
        y0 = (src_h - crop_h) // 2
        cropped = img[y0 : y0 + crop_h, :]
    interp = cv2.INTER_AREA if cropped.shape[1] >= dst_w else cv2.INTER_LINEAR
    return cv2.resize(cropped, (dst_w, dst_h), interpolation=interp)


class VideoRecorderNode(Node):
    """ROS 2 subscriber & Gazebo camera spawner feeding the 1920x1080 compositor."""

    def __init__(
        self,
        cam_pose: tuple[float, float, float, float, float, float],
        cam_hfov: float,
    ) -> None:
        super().__init__('usine40_video_recorder')
        self._lock = threading.Lock()
        self._cam_pose = cam_pose
        self._cam_hfov = cam_hfov

        self._font_brand = _load_ui_font(13, bold=True)
        self._font_phase = _load_ui_font(13, bold=False)
        self._font_mono = _load_mono_font(11)

        self.overview_bgr: np.ndarray | None = None
        self.zed_a_bgr: np.ndarray | None = None
        self.zed_b_bgr: np.ndarray | None = None
        self.kpi: CellKpi | None = None
        self.safety: SafetyStatus | None = None
        self.workpiece: WorkpieceState | None = None
        self.tiago_xy: tuple[float, float] | None = None
        self.station_states: dict[str, str] = {}

        self.spawn_cli = self.create_client(SpawnEntity, '/world/usine40_room315/create')
        self.delete_cli = self.create_client(DeleteEntity, '/world/usine40_room315/remove')
        self.tiago_cli = ActionClient(self, TiagoTransport, '/usine40/tiago/transport')
        self.create_subscription(Image, '/usine40/overview_cam/image_raw', self._on_overview, 5)
        self.create_subscription(
            Image, '/usine40/perception/poste_a/annotated_image', self._on_zed_a, 5
        )
        self.create_subscription(
            Image, '/usine40/perception/poste_b/annotated_image', self._on_zed_b, 5
        )
        self.create_subscription(CellKpi, '/usine40/kpi', self._on_kpi, 10)
        self.create_subscription(SafetyStatus, '/usine40/safety/status', self._on_safety, 10)
        self.create_subscription(
            WorkpieceState, '/usine40/workpieces/active_state', self._on_wp, 10
        )
        self.create_subscription(StationStatus, '/usine40/stations/status', self._on_station, 20)
        self.create_subscription(PoseStamped, '/usine40/tiago/world_pose', self._on_tiago_pose, 10)

    def _on_overview(self, msg: Image) -> None:
        img = _decode_image(msg)
        if img is not None:
            with self._lock:
                self.overview_bgr = img

    def _on_zed_a(self, msg: Image) -> None:
        img = _decode_image(msg)
        if img is not None:
            with self._lock:
                self.zed_a_bgr = img

    def _on_zed_b(self, msg: Image) -> None:
        img = _decode_image(msg)
        if img is not None:
            with self._lock:
                self.zed_b_bgr = img

    def _on_kpi(self, msg: CellKpi) -> None:
        with self._lock:
            self.kpi = msg

    def _on_safety(self, msg: SafetyStatus) -> None:
        with self._lock:
            self.safety = msg

    def _on_wp(self, msg: WorkpieceState) -> None:
        with self._lock:
            self.workpiece = msg

    def _on_station(self, msg: StationStatus) -> None:
        with self._lock:
            self.station_states[msg.station_id] = msg.state

    def _on_tiago_pose(self, msg: PoseStamped) -> None:
        with self._lock:
            self.tiago_xy = (float(msg.pose.position.x), float(msg.pose.position.y))

    def send_tiago_home_async(self) -> None:
        if not self.tiago_cli.wait_for_server(timeout_sec=3.0):
            return
        goal = TiagoTransport.Goal()
        goal.mission = 'GO_HOME'
        goal.waypoint_name = 'home'
        self.tiago_cli.send_goal_async(goal)

    def snapshot_state(self) -> tuple[
        np.ndarray | None,
        np.ndarray | None,
        np.ndarray | None,
        CellKpi | None,
        SafetyStatus | None,
        WorkpieceState | None,
        tuple[float, float] | None,
    ]:
        with self._lock:
            return (
                self.overview_bgr.copy() if self.overview_bgr is not None else None,
                self.zed_a_bgr.copy() if self.zed_a_bgr is not None else None,
                self.zed_b_bgr.copy() if self.zed_b_bgr is not None else None,
                self.kpi,
                self.safety,
                self.workpiece,
                self.tiago_xy,
            )

    def spawn_overview_camera(self) -> bool:
        if not self.spawn_cli.wait_for_service(timeout_sec=20.0):
            return False
        if self.delete_cli.wait_for_service(timeout_sec=2.0):
            dreq = DeleteEntity.Request()
            dreq.entity.name = 'usine40_overview_cam'
            dreq.entity.type = Entity.MODEL
            dfut = self.delete_cli.call_async(dreq)
            td = time.monotonic()
            while not dfut.done() and time.monotonic() - td < 2.0:
                time.sleep(0.05)
            time.sleep(0.15)
        x, y, z, roll, pitch, yaw = self._cam_pose
        qx, qy, qz, qw = _rpy_to_quat(roll, pitch, yaw)
        sdf_xml = _build_overview_sdf(hfov=self._cam_hfov)
        req = SpawnEntity.Request()
        req.entity_factory.name = 'usine40_overview_cam'
        req.entity_factory.sdf = sdf_xml
        req.entity_factory.allow_renaming = False
        req.entity_factory.pose.position.x = x
        req.entity_factory.pose.position.y = y
        req.entity_factory.pose.position.z = z
        req.entity_factory.pose.orientation.x = qx
        req.entity_factory.pose.orientation.y = qy
        req.entity_factory.pose.orientation.z = qz
        req.entity_factory.pose.orientation.w = qw
        fut = self.spawn_cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 8.0:
            time.sleep(0.05)
        time.sleep(0.6)
        return bool(fut.done() and fut.result() is not None and fut.result().success)

    def _render_top_bar_bgr(
        self,
        phase_banner: str,
        saf: SafetyStatus | None,
        kpi: CellKpi | None,
    ) -> np.ndarray:
        """Render slim 36px ISA-101 graphite top header (#1b1c1f + 1px #2e3136 hairline)."""
        bar = PilImage.new('RGB', (1920, 36), (27, 28, 31))
        draw = ImageDraw.Draw(bar)

        # Bottom structural 1px hairline (#2e3136) + center column divider at x=960
        draw.line([(0, 35), (1919, 35)], fill=(46, 49, 54), width=1)
        draw.line([(960, 0), (960, 35)], fill=(46, 49, 54), width=1)

        # Left label: 'Salle 315 · IHM' + compact batch counter
        left_title = 'Salle 315 · IHM'
        draw.text((14, 10), left_title, font=self._font_brand, fill=(228, 230, 235))
        if kpi is not None and kpi.target_quantity > 0:
            lot_tag = f'{kpi.parts_completed}/{kpi.target_quantity} pcs'
            draw.rectangle([136, 8, 198, 27], fill=(34, 36, 40), outline=(58, 62, 69), width=1)
            draw.text((144, 11), lot_tag, font=self._font_mono, fill=(178, 184, 194))

        # Center concise phase label (anchored cleanly in middle / left-of-divider or centered)
        bbox = draw.textbbox((0, 0), phase_banner, font=self._font_phase)
        tw = bbox[2] - bbox[0]
        cx = max(215, min(944 - tw, 580 - tw // 2))
        draw.text((cx, 10), phase_banner, font=self._font_phase, fill=(212, 216, 224))

        # Right pane title: 'Gazebo 3D · ZED 2'
        draw.text((974, 10), 'Gazebo 3D · ZED 2', font=self._font_brand, fill=(228, 230, 235))

        # Compact sharp ISA-101 rectangular safety tag on top-right (6x6 LED, 0 rounded pills)
        if saf is not None and saf.estop_active:
            led_rgb = (239, 68, 68)
            border_rgb = (185, 28, 28)
            bg_rgb = (48, 22, 24)
            txt_rgb = (252, 165, 165)
            saf_txt = 'E-STOP VERROUILLÉ'
        elif saf is not None and (saf.human_in_collab_zone or saf.tiago_speed_scale < 1.0):
            led_rgb = (245, 158, 11)
            border_rgb = (180, 110, 12)
            bg_rgb = (46, 35, 18)
            txt_rgb = (253, 211, 106)
            if saf.tiago_speed_scale <= 0.0:
                saf_txt = f'ISO 15066 ARRÊT · {saf.human_distance_m:.2f} m'
            else:
                saf_txt = (
                    f'ISO 15066 · {saf.human_distance_m:.2f} m · '
                    f'{saf.tiago_speed_scale * 100:.0f}%'
                )
        else:
            dist_m = saf.human_distance_m if saf is not None else 3.20
            led_rgb = (34, 197, 94)
            border_rgb = (46, 88, 60)
            bg_rgb = (26, 36, 30)
            txt_rgb = (168, 230, 188)
            saf_txt = f'NOMINAL · {dist_m:.2f} m'

        sb = draw.textbbox((0, 0), saf_txt, font=self._font_mono)
        sw = (sb[2] - sb[0]) + 26
        x1 = 1910
        x0 = x1 - sw
        draw.rectangle([x0, 7, x1, 28], fill=bg_rgb, outline=border_rgb, width=1)
        draw.rectangle([x0 + 8, 15, x0 + 13, 20], fill=led_rgb)
        draw.text((x0 + 19, 11), saf_txt, font=self._font_mono, fill=txt_rgb)

        arr_rgb = np.asarray(bar, dtype=np.uint8)
        return cv2.cvtColor(arr_rgb, cv2.COLOR_RGB2BGR)

    def render_composite_1080p(
        self,
        ihm_bgr: np.ndarray | None,
        phase_banner: str,
        elapsed_wall: float,
    ) -> np.ndarray:
        del elapsed_wall
        # Pure achromatic neutral graphite (#141517 -> BGR 23, 21, 20)
        canvas = np.full((1080, 1920, 3), (23, 21, 20), dtype=np.uint8)
        hairline = (54, 49, 46)  # #2e3136

        ov, za, zb, kpi, saf, _, _ = self.snapshot_state()

        # 1. Slim 36px Top Bar (y=0..36)
        canvas[0:36, 0:1920] = self._render_top_bar_bgr(phase_banner, saf, kpi)

        # 2. Left Half (960x1044 at x=0..960, y=36..1080): Live React IHM
        if ihm_bgr is not None:
            if ihm_bgr.shape[1] == 960 and ihm_bgr.shape[0] == 1044:
                canvas[36:1080, 0:960] = ihm_bgr
            else:
                canvas[36:1080, 0:960] = cv2.resize(
                    ihm_bgr, (960, 1044), interpolation=cv2.INTER_AREA
                )
        else:
            cv2.rectangle(canvas, (0, 36), (960, 1080), (27, 28, 31), -1)

        # Vertical 1px structural divider between Left IHM (0..960) and Right Sim (960..1920)
        cv2.line(canvas, (960, 36), (960, 1079), hairline, 1)

        # 3. Right Top (944x684 at x=968..1912, y=42..726): Live Gazebo Harmonic 3D Salle 315
        if ov is not None:
            canvas[42:726, 968:1912] = _fit_cover_bgr(ov, 944, 684)
        else:
            cv2.rectangle(canvas, (968, 42), (1912, 726), (31, 28, 27), -1)
        cv2.rectangle(canvas, (967, 41), (1912, 726), hairline, 1)

        # 4. Right Bottom (2 x 468x344 at y=732..1076): Live ZED 2 Poste A & Poste B
        if za is not None:
            canvas[732:1076, 968:1436] = _fit_cover_bgr(za, 468, 344)
        else:
            cv2.rectangle(canvas, (968, 732), (1436, 1076), (31, 28, 27), -1)
        cv2.rectangle(canvas, (967, 731), (1436, 1076), hairline, 1)

        if zb is not None:
            canvas[732:1076, 1444:1912] = _fit_cover_bgr(zb, 468, 344)
        else:
            cv2.rectangle(canvas, (1444, 732), (1912, 1076), (31, 28, 27), -1)
        cv2.rectangle(canvas, (1443, 731), (1912, 1076), hairline, 1)

        return canvas


def _parse_cam_pose(raw: str) -> tuple[float, float, float, float, float, float]:
    parts = [float(x) for x in raw.replace(',', ' ').split()]
    if len(parts) != 6:
        raise ValueError(f'Expected 6 pose floats (x y z r p y), got: {raw!r}')
    return (parts[0], parts[1], parts[2], parts[3], parts[4], parts[5])


def _grab_playwright_bgr(page) -> np.ndarray | None:
    try:
        jpg_bytes = page.screenshot(type='jpeg', quality=94)
        buf = np.frombuffer(jpg_bytes, dtype=np.uint8)
        return cv2.imdecode(buf, cv2.IMREAD_COLOR)
    except Exception as exc:
        print(f'[REC][WARN] Playwright screenshot failed: {exc}', flush=True)
        return None


def _set_live_cams(page, enabled: bool) -> None:
    btn = page.locator('[data-testid="btn-toggle-mjpeg"]')
    if btn.count() > 0:
        is_open = btn.get_attribute('aria-pressed') == 'true'
        if is_open != enabled:
            btn.click()


def _run_storyboard(
    node: VideoRecorderNode,
    page,
    write_frame,
    t0: float,
    max_duration: float,
) -> None:
    """Drive all 5 mandatory E2E storyboard phases live through the strict-minimum React IHM."""

    def capture_for(duration_sec: float, sample_period: float, banner: str) -> None:
        t_end = time.monotonic() + duration_sec
        while time.monotonic() < t_end:
            t_step = time.monotonic()
            ihm_bgr = _grab_playwright_bgr(page)
            write_frame(ihm_bgr, banner, time.monotonic() - t0)
            rem = sample_period - (time.monotonic() - t_step)
            if rem > 0.005:
                time.sleep(rem)

    def capture_until(pred, timeout_sec: float, sample_period: float, banner: str) -> bool:
        t_end = time.monotonic() + timeout_sec
        while time.monotonic() < t_end:
            t_step = time.monotonic()
            ihm_bgr = _grab_playwright_bgr(page)
            write_frame(ihm_bgr, banner, time.monotonic() - t0)
            if pred():
                return True
            rem = sample_period - (time.monotonic() - t_step)
            if rem > 0.005:
                time.sleep(rem)
        return False

    # ------------------------------------------------------------------
    # PHASE 1: En ligne + Flux direct + Lot 8 NL Fail-Closed & Valid PDDL
    # ------------------------------------------------------------------
    print('[REC] Phase 1/5: En ligne + Flux direct + Lot 8 NL validation...', flush=True)

    page.locator('[data-testid="tab-cell"]').click()
    if node.kpi is not None and (node.kpi.parts_completed > 0 or node.kpi.parts_scrapped > 0):
        page.locator('[data-testid="btn-reset-cell"]').click()
        page.wait_for_timeout(800)
    _set_live_cams(page, True)
    capture_for(2.0, 0.085, '1/5 · Synoptique CAO 1:1 & Flux direct ZED 2')

    # Switch to Superviseur tab for forbidden Montrac A->B rejection test
    page.locator('[data-testid="tab-supervisor"]').click()
    capture_for(0.9, 0.085, '1/5 · Superviseur · Consigne langage naturel → PDDL')

    page.locator('[data-testid="btn-nl-preset-reject"]').click()
    capture_for(0.6, 0.085, '1/5 · Test garde-fou · Convoyeur A→B interdit')
    page.locator('[data-testid="btn-nl-submit"]').click()
    capture_until(
        lambda: page.locator('.verdict-panel.rejected').count() > 0,
        timeout_sec=5.0,
        sample_period=0.085,
        banner='1/5 · Test garde-fou · Convoyeur A→B interdit',
    )
    capture_for(2.6, 0.085, '1/5 · Rejeté fail-closed · Aucun convoyeur Bloc A ↔ Bloc B')

    # Submit valid 2-part TIAGo A->B + ZED 2 QC + Staubli rework prompt
    page.locator('[data-testid="btn-nl-preset-fr"]').click()
    capture_for(0.6, 0.085, '1/5 · Consigne valide · Transfert TIAGo A→B + QC + Stäubli')
    page.locator('[data-testid="btn-nl-submit"]').click()
    capture_until(
        lambda: page.locator('.verdict-panel.validated').count() > 0,
        timeout_sec=6.0,
        sample_period=0.085,
        banner='1/5 · Validation PDDL · Transfert exclusif TIAGo',
    )
    capture_for(2.6, 0.085, '1/5 · Plan PDDL autorisé · 2 pièces · TIAGo A→B')

    # Return to Cellule view, collapse duplicate mini MJPEG thumbs so 200Hz DART physics runs at 1.00x RTF, and launch 2-part batch
    page.locator('[data-testid="tab-cell"]').click()
    page.wait_for_timeout(150)
    _set_live_cams(page, False)
    capture_for(0.8, 0.085, '1/5 · Lancement ordre · 2 pièces (défaut Pièce #2 + reprise TX2)')
    page.locator('[data-testid="input-order-qty"]').fill('2')
    page.locator('[data-testid="select-order-defect"]').select_option('2')
    if not page.locator('[data-testid="chk-order-qc"]').is_checked():
        page.locator('[data-testid="chk-order-qc"]').check()
    if not page.locator('[data-testid="chk-order-rework"]').is_checked():
        page.locator('[data-testid="chk-order-rework"]').check()
    capture_for(0.7, 0.085, '1/5 · Lancement ordre · 2 pièces (défaut Pièce #2 + reprise TX2)')
    page.locator('[data-testid="btn-launch-order"]').click()

    # Wait for batch to enter RUNNING
    capture_until(
        lambda: node.kpi is not None and node.kpi.line_state == 'RUNNING',
        timeout_sec=10.0,
        sample_period=0.10,
        banner='2/5 · Démarrage lot · Pièce #1 nominale',
    )

    # ------------------------------------------------------------------
    # PHASES 2 & 3: Part 1 (Nominal) & Part 2 (Injected Defect + Staubli TX2 Rework)
    # ------------------------------------------------------------------
    print('[REC] Phases 2 & 3: Capturing live 2-part batch (Nominal + Staubli Rework)...', flush=True)
    shown_zed_modal = False
    modal_opened_at = 0.0
    batch_deadline = time.monotonic() + max(320.0, max_duration - (time.monotonic() - t0) - 30.0)
    while time.monotonic() < batch_deadline:
        t_step = time.monotonic()
        _, _, _, kpi, _, wp, _ = node.snapshot_state()

        done_cnt = int(kpi.parts_completed) if kpi is not None else 0
        scrapped_cnt = int(kpi.parts_scrapped) if kpi is not None else 0
        line_state = (kpi.line_state or '') if kpi is not None else ''
        step_low = (kpi.current_step_description or '').lower() if kpi is not None else ''
        holder_low = (wp.holder or '').lower() if wp is not None else ''
        stage_up = (wp.stage or '').upper() if wp is not None else ''
        qual_up = (wp.quality_status or '').upper() if wp is not None else ''

        if line_state in ('ABORTED', 'FAULT') or (
            (done_cnt + scrapped_cnt) >= 2 and line_state in ('IDLE', 'COMPLETED')
        ):
            break

        # Close native <dialog> lightbox cleanly with Escape after ~1.8s video showcase
        if modal_opened_at > 0.0 and (time.monotonic() - modal_opened_at) >= 3.2:
            try:
                page.keyboard.press('Escape')
            except Exception:
                pass
            modal_opened_at = 0.0

        if (done_cnt + scrapped_cnt) == 0:
            if (
                ('tiago' in holder_low and stage_up == 'OP1_DONE')
                or 'poste_b_in' in step_low
                or 'poste a -> poste b' in step_low
                or 'bloc b' in step_low
                or 'corridor' in step_low
            ):
                banner = '2/5 · Pièce #1 · Transfert TIAGo Bloc A → Bloc B'
                period = 0.34
            elif 'zed' in step_low or 'qc' in step_low or 'inspect' in step_low:
                banner = '2/5 · Pièce #1 · Contrôle ZED 2 [Conforme OK]'
                period = 0.28
            else:
                banner = '2/5 · Pièce #1 · Stock → Poste A → TIAGo → Poste B → Expédition'
                period = 0.38
        else:
            if (
                qual_up in ('DEFECTIVE', 'NON_CONFORMING')
                or 'staubli' in holder_low
                or 'staubli' in step_low
                or 'rework' in step_low
                or 'reprise' in step_low
                or 'montrac' in step_low
                or 'slot_3' in step_low
            ):
                banner = '3/5 · Pièce #2 · Défaut ZED 2 [NOK] → Montrac B → Reprise Stäubli TX2'
                period = 0.32
                if (
                    not shown_zed_modal
                    and qual_up in ('DEFECTIVE', 'NON_CONFORMING')
                    and ('montrac' in step_low or 'slot_3' in step_low)
                ):
                    try:
                        zbtn = page.locator('[data-testid="btn-zoom-cam-b"]')
                        if zbtn.count() > 0:
                            zbtn.click()
                            shown_zed_modal = True
                            modal_opened_at = time.monotonic()
                    except Exception:
                        pass
            elif (
                ('tiago' in holder_low and stage_up == 'OP1_DONE')
                or 'poste a -> poste b' in step_low
            ):
                banner = '3/5 · Pièce #2 · Transfert TIAGo Bloc A → Bloc B'
                period = 0.34
            else:
                banner = '3/5 · Pièce #2 · Re-contrôle ZED 2 [OK] & Expédition (2/2)'
                period = 0.38

        ihm_bgr = _grab_playwright_bgr(page)
        write_frame(ihm_bgr, banner, time.monotonic() - t0)

        rem = period - (time.monotonic() - t_step)
        if rem > 0.005:
            time.sleep(rem)

    if modal_opened_at > 0.0:
        try:
            page.keyboard.press('Escape')
        except Exception:
            pass

    capture_for(1.4, 0.080, '3/5 · Lot 2/2 terminé · 1 reprise Stäubli TX2')

    # ------------------------------------------------------------------
    # PHASE 4: Safety - ISO/TS 15066 Operator Zone + Global E-Stop Latch & Reset
    # ------------------------------------------------------------------
    print('[REC] Phase 4/5: Demonstrating ISO/TS 15066 human zone & Global E-Stop...', flush=True)
    node.send_tiago_home_async()
    capture_until(
        lambda: node.tiago_xy is not None and abs(node.tiago_xy[0] - (-12.80)) < 0.85,
        timeout_sec=28.0,
        sample_period=0.18,
        banner='4/5 · Retour TIAGo en zone collaborative centrale',
    )
    page.locator('[data-testid="btn-human-toggle"]').click()
    capture_until(
        lambda: node.safety is not None and node.safety.human_in_collab_zone,
        timeout_sec=3.0,
        sample_period=0.080,
        banner='4/5 · Sécurité ISO/TS 15066 · Opérateur en zone collaborative',
    )
    capture_for(2.6, 0.080, '4/5 · Sécurité ISO/TS 15066 · Arrêt collaboratif TIAGo')

    page.locator('[data-testid="btn-human-toggle"]').click()
    capture_for(1.3, 0.080, '4/5 · Zone collaborative dégagée · Reprise nominale')

    page.locator('[data-testid="btn-estop-toggle"]').click()
    capture_until(
        lambda: node.safety is not None and node.safety.estop_active,
        timeout_sec=3.0,
        sample_period=0.080,
        banner="4/5 · Arrêt d'urgence global verrouillé (IHM + Simulation)",
    )
    capture_for(2.6, 0.080, "4/5 · Arrêt d'urgence global verrouillé (IHM + Simulation)")

    page.locator('[data-testid="btn-estop-toggle"]').click()
    capture_until(
        lambda: node.safety is not None and not node.safety.estop_active,
        timeout_sec=3.0,
        sample_period=0.080,
        banner="4/5 · Réarmement arrêt d'urgence · Cellule nominale",
    )
    capture_for(1.2, 0.080, '4/5 · Cellule opérationnelle')

    # ------------------------------------------------------------------
    # PHASE 5: Finale - Superviseur View (2/2 Parts, 100% Conformity, 1 Rework + Light Theme)
    # ------------------------------------------------------------------
    print('[REC] Phase 5/5: Switching to Superviseur KPIs finale + ISA-101 Light preview...', flush=True)
    page.locator('[data-testid="tab-supervisor"]').click()
    capture_for(2.8, 0.080, '5/5 · Bilan Superviseur · 2/2 pièces · 100 % conformité · 1 reprise')

    # Briefly showcase crisp ISA-101 Light Engineering Paper theme on Cellule + Superviseur (~2.2s)
    page.locator('[data-testid="tab-cell"]').click()
    page.wait_for_timeout(120)
    theme_btn = page.locator('[data-testid="btn-theme-toggle"]')
    if theme_btn.count() > 0:
        theme_btn.click()
        capture_for(2.0, 0.080, '5/5 · Thème Clair ISA-101 · Synoptique CAO 1:1 & Bilan 2/2')
        theme_btn.click()
        page.locator('[data-testid="tab-supervisor"]').click()
        capture_for(1.2, 0.080, '5/5 · Bilan Superviseur · 2/2 pièces · 100 % conformité · 1 reprise')


def main() -> int:
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    default_out = os.path.join(repo_root, 'docs', 'media', 'usine40_ihm_sim_e2e_demo.mp4')

    parser = argparse.ArgumentParser(
        description='Record synchronized 1920x1080 side-by-side Live React IHM + ROS 2 / Gazebo E2E video.'
    )
    parser.add_argument('--output', default=default_out)
    parser.add_argument('--ihm-url', default='http://localhost:8080/ihm/')
    parser.add_argument('--gz-partition', default=os.environ.get('GZ_PARTITION', 'usine40_room315'))
    parser.add_argument(
        '--cam-pose',
        default='-12.80 0.15 5.30 0.0 0.82 -1.5708',
        help='Overview camera pose "x y z roll pitch yaw" in world frame.',
    )
    parser.add_argument('--cam-hfov', type=float, default=1.62)
    parser.add_argument('--fps', type=int, default=20)
    parser.add_argument(
        '--passive',
        action='store_true',
        help='Do not drive the UI storyboard automatically; record until --stop-file appears.',
    )
    parser.add_argument('--stop-file', default='/tmp/stop_usine40_rec')
    parser.add_argument(
        '--sample-period',
        type=float,
        default=0.20,
        help='Wall seconds between frames in --passive mode.',
    )
    parser.add_argument('--max-duration', type=float, default=1200.0)
    args = parser.parse_args()

    os.environ['GZ_PARTITION'] = args.gz_partition
    cam_pose = _parse_cam_pose(args.cam_pose)

    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    if os.path.exists(args.stop_file):
        os.remove(args.stop_file)

    rclpy.init()
    node = VideoRecorderNode(cam_pose=cam_pose, cam_hfov=args.cam_hfov)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    bridge_env = os.environ.copy()
    bridge_env['GZ_PARTITION'] = args.gz_partition
    bridge_proc = subprocess.Popen(
        [
            'ros2',
            'run',
            'ros_gz_bridge',
            'parameter_bridge',
            '/usine40/overview_cam/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '--ros-args',
            '-r',
            '/usine40/overview_cam/image:=/usine40/overview_cam/image_raw',
            '-r',
            '__node:=usine40_overview_cam_bridge',
        ],
        env=bridge_env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )

    t_pre = time.monotonic()
    while node.overview_bgr is None and time.monotonic() - t_pre < 4.0:
        time.sleep(0.20)
    if node.overview_bgr is None or float(node.overview_bgr.std()) < 12.0:
        print('[REC] Spawning Gazebo 3D overview camera...', flush=True)
        ok_spawn = node.spawn_overview_camera()
        print(f'[REC] Overview camera spawn={ok_spawn}', flush=True)
    else:
        print('[REC] Using embedded Gazebo 3D overview camera stream!', flush=True)

    print('[REC] Waiting for live Gazebo 3D overview & ZED 2 camera streams...', flush=True)
    t_wait = time.monotonic()
    last_respawn = time.monotonic()
    while (
        node.overview_bgr is None
        or float(node.overview_bgr.std()) < 12.0
        or node.zed_a_bgr is None
        or node.zed_b_bgr is None
    ) and time.monotonic() - t_wait < 25.0:
        if (
            node.overview_bgr is None or float(node.overview_bgr.std()) < 12.0
        ) and time.monotonic() - last_respawn > 6.0:
            node.spawn_overview_camera()
            last_respawn = time.monotonic()
        time.sleep(0.25)
    ov_std = float(node.overview_bgr.std()) if node.overview_bgr is not None else 0.0
    print(
        f'[REC] Streams ready: overview={node.overview_bgr is not None} (std={ov_std:.1f}), '
        f'zed_a={node.zed_a_bgr is not None}, zed_b={node.zed_b_bgr is not None}',
        flush=True,
    )

    # Stage MP4 inside local /tmp filesystem to avoid WSL 9P / bind-mount EIO muxing stalls,
    # then copy atomically to args.output upon completion.
    stage_out = os.path.join(tempfile.gettempdir(), f'usine40_e2e_stage_{os.getpid()}.mp4')

    ffmpeg_cmd = [
        'ffmpeg',
        '-y',
        '-f',
        'rawvideo',
        '-vcodec',
        'rawvideo',
        '-pix_fmt',
        'bgr24',
        '-s',
        '1920x1080',
        '-r',
        str(args.fps),
        '-i',
        '-',
        '-c:v',
        'libx264',
        '-preset',
        'medium',
        '-crf',
        '20',
        '-pix_fmt',
        'yuv420p',
        '-movflags',
        '+faststart',
        stage_out,
    ]
    ff_log = open('/tmp/usine40_ffmpeg.log', 'w', encoding='utf-8')
    ff = subprocess.Popen(
        ffmpeg_cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=ff_log
    )

    frames = 0
    t0 = time.monotonic()

    def write_frame(ihm_bgr: np.ndarray | None, banner: str, elapsed_s: float) -> None:
        nonlocal frames
        frame = node.render_composite_1080p(ihm_bgr, banner, elapsed_s)
        assert ff.stdin is not None
        ff.stdin.write(frame.tobytes())
        frames += 1

    from playwright.sync_api import sync_playwright

    try:
        with sync_playwright() as pw:
            browser = pw.chromium.launch(headless=True)
            # Native 1:1 960x1044 viewport (>= 840px split threshold -> side-by-side CAD + rail, zero scaling blur)
            page = browser.new_page(viewport={'width': 960, 'height': 1044})
            print(f'[REC] Opening live React IHM at {args.ihm_url} ...', flush=True)
            page.goto(args.ihm_url, wait_until='domcontentloaded', timeout=30000)
            page.wait_for_selector('.top-status-cluster .scada-tag.ok', timeout=25000)
            page.wait_for_function(
                '() => !document.querySelector(\'[data-testid="btn-launch-order"]\')?.disabled',
                timeout=15000,
            )
            page.wait_for_timeout(500)
            print('[REC] IHM connected ("En ligne" active)!', flush=True)

            if args.passive:
                while time.monotonic() - t0 < args.max_duration:
                    if os.path.exists(args.stop_file):
                        print('[REC] Stop file detected, finalizing video...', flush=True)
                        break
                    t_step = time.monotonic()
                    ihm_bgr = _grab_playwright_bgr(page)
                    write_frame(
                        ihm_bgr,
                        'Salle 315 · Simulation ROS 2 + Gazebo Harmonic en ligne',
                        time.monotonic() - t0,
                    )
                    rem = args.sample_period - (time.monotonic() - t_step)
                    if rem > 0.005:
                        time.sleep(rem)
            else:
                _run_storyboard(node, page, write_frame, t0, args.max_duration)

            browser.close()
    finally:
        if ff.stdin:
            ff.stdin.close()
        ff.wait(timeout=45)
        ff_log.close()
        bridge_proc.terminate()
        try:
            bridge_proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            bridge_proc.kill()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    raw_dur = frames / float(args.fps)
    out_fps = args.fps
    if not args.passive and os.path.exists(stage_out) and (raw_dur > 98.0 or args.fps != 20):
        target_dur = 90.0 if raw_dur > 98.0 else raw_dur
        pts_scale = min(1.0, target_dur / max(1.0, raw_dur))
        tmp_raw = stage_out + '.raw.mp4'
        os.replace(stage_out, tmp_raw)
        print(
            f'[REC] Normalizing {frames} raw frames ({raw_dur:.1f}s @ {args.fps}fps) -> '
            f'{raw_dur * pts_scale:.1f}s @ 20fps H.264...',
            flush=True,
        )
        subprocess.run(
            [
                'ffmpeg',
                '-y',
                '-i',
                tmp_raw,
                '-filter:v',
                f'setpts={pts_scale:.5f}*PTS,fps=20',
                '-c:v',
                'libx264',
                '-preset',
                'medium',
                '-crf',
                '20',
                '-pix_fmt',
                'yuv420p',
                '-movflags',
                '+faststart',
                stage_out,
            ],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        if os.path.exists(tmp_raw):
            os.remove(tmp_raw)
        out_fps = 20
        vid_dur = raw_dur * pts_scale
        frames = int(round(vid_dur * out_fps))
    else:
        vid_dur = raw_dur

    if os.path.exists(stage_out):
        shutil.copyfile(stage_out, args.output)
        os.remove(stage_out)

    size_mb = os.path.getsize(args.output) / (1024 * 1024) if os.path.exists(args.output) else 0.0
    print(
        f'[REC] Saved {frames} frames ({vid_dur:.1f}s @ {out_fps}fps) '
        f'to {args.output} ({size_mb:.2f} MB)',
        flush=True,
    )
    return 0


if __name__ == '__main__':
    sys.exit(main())
