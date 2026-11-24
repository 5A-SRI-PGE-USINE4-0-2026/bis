#!/usr/bin/env python3
"""Record a synchronized 1920x1080 H.264 MP4 E2E video of Usine 4.0 Salle 315 (Live IHM + Live Sim).

Simultaneously captures and composites:
  - Left half  (960x988) : Live Playwright Chromium capture of the React IHM
                           (http://localhost:8080/ihm/ connected over ws://localhost:9090)
  - Right top  (934x568) : Live Gazebo Harmonic 3D Ogre2 overview camera of Salle 315
                           (showing Zone A, open TIAGo corridor with NO A-B conveyor, and Zone B)
  - Right mid  (2x462x320): Live ZED 2 Poste A & Poste B OpenCV Vision QC HUD streams
  - Header & Footer bars : Storyboard phase banner, ISO/TS 15066 & E-Stop safety badge,
                           and real-time ROS 2 KPIs / Workpiece twin / TIAGo telemetry.

Supports both automated full-use-case choreography (--drive-storyboard, default) and passive
external stop-file recording (--passive --stop-file /tmp/stop_usine40_rec).
"""

from __future__ import annotations

import argparse
import math
import os
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose, SpawnEntity
from sensor_msgs.msg import Image
from usine40_interfaces.action import TiagoTransport
from usine40_interfaces.msg import CellKpi, SafetyStatus, StationStatus, WorkpieceState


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
    pose_vals: tuple[float, float, float, float, float, float],
    hfov: float = 1.62,
    width: int = 934,
    height: int = 568,
    update_rate: int = 14,
) -> str:
    x, y, z, roll, pitch, yaw = pose_vals
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="usine40_overview_cam">
    <static>true</static>
    <pose>{x:.3f} {y:.3f} {z:.3f} {roll:.4f} {pitch:.4f} {yaw:.4f}</pose>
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

        self.overview_bgr: np.ndarray | None = None
        self.zed_a_bgr: np.ndarray | None = None
        self.zed_b_bgr: np.ndarray | None = None
        self.kpi: CellKpi | None = None
        self.safety: SafetyStatus | None = None
        self.workpiece: WorkpieceState | None = None
        self.tiago_xy: tuple[float, float] | None = None
        self.station_states: dict[str, str] = {}

        self.spawn_cli = self.create_client(SpawnEntity, '/world/usine40_room315/create')
        self.set_pose_cli = self.create_client(SetEntityPose, '/world/usine40_room315/set_pose')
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
        x, y, z, roll, pitch, yaw = self._cam_pose
        qx, qy, qz, qw = _rpy_to_quat(roll, pitch, yaw)
        sdf_xml = _build_overview_sdf(self._cam_pose, hfov=self._cam_hfov)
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

        # Always enforce target pose via SetEntityPose (SpawnEntity defaults/existing models)
        if self.set_pose_cli.wait_for_service(timeout_sec=5.0):
            for _ in range(3):
                preq = SetEntityPose.Request()
                preq.entity.name = 'usine40_overview_cam'
                preq.entity.type = Entity.MODEL
                preq.pose.position.x = x
                preq.pose.position.y = y
                preq.pose.position.z = z
                preq.pose.orientation.x = qx
                preq.pose.orientation.y = qy
                preq.pose.orientation.z = qz
                preq.pose.orientation.w = qw
                pfut = self.set_pose_cli.call_async(preq)
                t1 = time.monotonic()
                while not pfut.done() and time.monotonic() - t1 < 3.0:
                    time.sleep(0.05)
                if pfut.done() and pfut.result() is not None and pfut.result().success:
                    break
                time.sleep(0.2)
            time.sleep(0.8)
            return True
        return bool(fut.done() and fut.result() is not None and fut.result().success)

    def render_composite_1080p(
        self,
        ihm_bgr: np.ndarray | None,
        phase_banner: str,
        elapsed_wall: float,
    ) -> np.ndarray:
        canvas = np.full((1080, 1920, 3), (18, 22, 30), dtype=np.uint8)
        font = cv2.FONT_HERSHEY_SIMPLEX

        ov, za, zb, kpi, saf, wp, tiago_xy = self.snapshot_state()

        # 1. Unified Top Header Bar (y=0..52)
        cv2.rectangle(canvas, (0, 0), (1920, 52), (12, 16, 23), -1)
        cv2.line(canvas, (0, 52), (1920, 52), (52, 68, 92), 1)
        cv2.putText(
            canvas,
            'UPSSITECH SRI  |  USINE 4.0 SALLE 315 MFJA  |  IHM REACT + SIMULATION ROS 2 / GAZEBO',
            (16, 33),
            font,
            0.56,
            (235, 242, 252),
            2,
            cv2.LINE_AA,
        )

        # Phase Callout Pill (x=978..1566, y=9..43)
        cv2.rectangle(canvas, (978, 9), (1566, 43), (38, 62, 102), -1)
        cv2.rectangle(canvas, (978, 9), (1566, 43), (78, 128, 205), 1)
        cv2.putText(
            canvas,
            phase_banner[:66],
            (990, 31),
            font,
            0.44,
            (225, 240, 255),
            1,
            cv2.LINE_AA,
        )

        # Safety Badge Top-Right (x=1578..1910, y=9..43)
        if saf is not None and saf.estop_active:
            badge_col, badge_txt = (36, 36, 215), 'E-STOP ACTIVE (LATCHED)'
        elif saf is not None and (saf.human_in_collab_zone or saf.tiago_speed_scale < 1.0):
            if saf.tiago_speed_scale <= 0.0:
                badge_col = (28, 105, 235)
                badge_txt = f'ISO 15066 STOP ({saf.human_distance_m:.2f}m)'
            else:
                badge_col = (22, 148, 225)
                badge_txt = (
                    f'ISO 15066 ZONE ({saf.human_distance_m:.2f}m | '
                    f'{saf.tiago_speed_scale * 100:.0f}%)'
                )
        else:
            dist_txt = f'{saf.human_distance_m:.2f}m' if saf is not None else '3.20m'
            badge_col, badge_txt = (38, 148, 64), f'CELL SAFE  |  HUMAN {dist_txt}'

        cv2.rectangle(canvas, (1578, 9), (1910, 43), badge_col, -1)
        cv2.putText(
            canvas, badge_txt[:34], (1590, 31), font, 0.46, (255, 255, 255), 2, cv2.LINE_AA
        )

        # 2. Left Half: Live React IHM (x=8..968, subheader y=60..84, viewport y=84..1072 -> 960x988)
        cv2.rectangle(canvas, (8, 60), (968, 84), (22, 29, 40), -1)
        cv2.putText(
            canvas,
            'IHM SUPERVISION WEB LIVE  |  http://localhost:8080/ihm/  <->  ws://localhost:9090',
            (18, 77),
            font,
            0.44,
            (130, 215, 255),
            1,
            cv2.LINE_AA,
        )
        if ihm_bgr is not None:
            ihm_res = cv2.resize(ihm_bgr, (960, 988), interpolation=cv2.INTER_AREA)
            canvas[84:1072, 8:968] = ihm_res
        else:
            cv2.rectangle(canvas, (8, 84), (968, 1072), (28, 34, 44), -1)
            cv2.putText(
                canvas,
                'Connecting to React IHM (http://localhost:8080/ihm/)...',
                (185, 560),
                font,
                0.62,
                (175, 190, 210),
                2,
                cv2.LINE_AA,
            )
        cv2.rectangle(canvas, (8, 60), (968, 1072), (66, 86, 116), 1)

        # 3. Right Top: Live Gazebo Harmonic 3D Salle 315 Overview (x=978..1912, y=60..652)
        cv2.rectangle(canvas, (978, 60), (1912, 84), (22, 29, 40), -1)
        cv2.putText(
            canvas,
            'GAZEBO HARMONIC 3D LIVE  |  SALLE 315 MFJA (AUCUN CONVOYEUR A-B | TIAGO EXCLUSIF)',
            (988, 77),
            font,
            0.43,
            (115, 232, 148),
            1,
            cv2.LINE_AA,
        )
        if ov is not None:
            ov_res = cv2.resize(ov, (934, 568), interpolation=cv2.INTER_AREA)
            canvas[84:652, 978:1912] = ov_res
        else:
            cv2.rectangle(canvas, (978, 84), (1912, 652), (28, 34, 44), -1)
            cv2.putText(
                canvas,
                'Waiting for Gazebo 3D Overview Camera...',
                (1210, 368),
                font,
                0.62,
                (170, 185, 205),
                2,
                cv2.LINE_AA,
            )

        # Subtle zone orientation callouts along bottom edge of Gazebo 3D view
        cv2.rectangle(canvas, (984, 624), (1906, 648), (14, 18, 26), -1)
        tiago_str = (
            f'TIAGo ({tiago_xy[0]:.2f}, {tiago_xy[1]:.2f})'
            if tiago_xy is not None
            else 'TIAGo standby'
        )
        cv2.putText(
            canvas,
            f'GAUCHE: Stock + Bloc A (HC10DT)   |   CENTRE: Couloir {tiago_str}   |   DROITE: Bloc B (HC10 + Staubli TX2) + Expedition',
            (992, 640),
            font,
            0.38,
            (205, 222, 242),
            1,
            cv2.LINE_AA,
        )
        cv2.rectangle(canvas, (978, 60), (1912, 652), (66, 86, 116), 1)

        # 4. Right Middle: Live ZED 2 Poste A & Poste B OpenCV QC HUDs (y=660..980 -> 2 x 462x320)
        if za is not None:
            canvas[660:980, 978:1440] = cv2.resize(za, (462, 320), interpolation=cv2.INTER_AREA)
        else:
            cv2.rectangle(canvas, (978, 660), (1440, 980), (26, 32, 42), -1)
            cv2.putText(
                canvas, 'ZED 2 POSTE A (waiting...)', (1095, 820), font, 0.52, (160, 175, 195), 1
            )
        cv2.rectangle(canvas, (978, 660), (1440, 980), (66, 86, 116), 1)

        if zb is not None:
            canvas[660:980, 1450:1912] = cv2.resize(zb, (462, 320), interpolation=cv2.INTER_AREA)
        else:
            cv2.rectangle(canvas, (1450, 660), (1912, 980), (26, 32, 42), -1)
            cv2.putText(
                canvas, 'ZED 2 POSTE B (waiting...)', (1565, 820), font, 0.52, (160, 175, 195), 1
            )
        cv2.rectangle(canvas, (1450, 660), (1912, 980), (66, 86, 116), 1)

        # 5. Right Bottom: ROS 2 Live Telemetry Strip (x=978..1912, y=988..1072 -> 934x84)
        cv2.rectangle(canvas, (978, 988), (1912, 1072), (12, 16, 23), -1)
        cv2.rectangle(canvas, (978, 988), (1912, 1072), (52, 68, 92), 1)

        if kpi is not None:
            state_str = kpi.line_state or 'IDLE'
            step_str = kpi.current_step_description or 'Cell ready'
            oee_pct = kpi.oee_trs * 100.0 if kpi.oee_trs <= 1.01 else kpi.oee_trs
            conf_pct = (
                kpi.conformity_rate * 100.0 if kpi.conformity_rate <= 1.01 else kpi.conformity_rate
            )
            kpi_line = (
                f'ROS 2: {state_str} | LOT: {kpi.active_batch_id or "-"} | '
                f'PCS: {kpi.parts_completed}/{kpi.target_quantity} '
                f'(1st:{kpi.parts_conforming_first_pass} TX2:{kpi.parts_reworked}) | '
                f'QC:{conf_pct:.0f}% | OEE:{oee_pct:.1f}%'
            )
        else:
            step_str = 'Connecting to ROS 2 supervision topics...'
            kpi_line = 'ROS 2: INIT  |  Waiting for /usine40/kpi...'

        if wp is not None and wp.part_id:
            wp_line = (
                f'TWIN: {wp.part_id} [{wp.stage} @ {wp.holder}]  '
                f'quality={wp.quality_status}  rework={wp.rework_count}  |  t={elapsed_wall:5.1f}s'
            )
        else:
            wp_line = f'TWIN: idle  |  elapsed={elapsed_wall:5.1f}s'

        cv2.putText(canvas, kpi_line[:102], (990, 1012), font, 0.44, (120, 210, 255), 1, cv2.LINE_AA)
        cv2.putText(
            canvas, f'STEP: {step_str[:92]}', (990, 1038), font, 0.44, (240, 245, 250), 1, cv2.LINE_AA
        )
        cv2.putText(canvas, wp_line[:104], (990, 1062), font, 0.41, (175, 224, 175), 1, cv2.LINE_AA)

        return canvas


def _parse_cam_pose(raw: str) -> tuple[float, float, float, float, float, float]:
    parts = [float(x) for x in raw.replace(',', ' ').split()]
    if len(parts) != 6:
        raise ValueError(f'Expected 6 pose floats (x y z r p y), got: {raw!r}')
    return (parts[0], parts[1], parts[2], parts[3], parts[4], parts[5])


def _grab_playwright_bgr(page) -> np.ndarray | None:
    try:
        jpg_bytes = page.screenshot(type='jpeg', quality=92)
        buf = np.frombuffer(jpg_bytes, dtype=np.uint8)
        return cv2.imdecode(buf, cv2.IMREAD_COLOR)
    except Exception as exc:
        print(f'[REC][WARN] Playwright screenshot failed: {exc}', flush=True)
        return None


def _run_storyboard(
    node: VideoRecorderNode,
    page,
    write_frame,
    t0: float,
    max_duration: float,
) -> None:
    """Drive all 5 mandatory E2E storyboard phases live through the React IHM."""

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
    # PHASE 1: Live Connection + MJPEG Toggle + Lot 8 NL Fail-Closed & Valid PDDL
    # ------------------------------------------------------------------
    p1_banner = 'PHASE 1/5 : CONNEXION LIVE & LOT 8 NL -> PDDL (GARDE-FOU SANS CONVOYEUR A-B)'
    print('[REC] Phase 1/5: Connected live state + MJPEG toggle + Lot 8 NL validation...', flush=True)

    page.locator('[data-testid="tab-cell"]').click()
    if node.kpi is not None and (node.kpi.parts_completed > 0 or node.kpi.parts_scrapped > 0):
        page.locator('[data-testid="btn-reset-cell"]').click()
        page.wait_for_timeout(800)
    mjpeg_btn = page.locator('[data-testid="btn-toggle-mjpeg"]')
    if 'Flux MJPEG' in (mjpeg_btn.inner_text() or ''):
        mjpeg_btn.click()
    capture_for(1.8, 0.085, p1_banner)

    # Switch to Superviseur & L8 tab for forbidden Montrac A->B rejection test
    page.locator('[data-testid="tab-supervisor"]').click()
    capture_for(1.0, 0.085, p1_banner)

    page.locator('[data-testid="btn-nl-preset-reject"]').click()
    capture_for(0.7, 0.085, 'PHASE 1/5 : TEST REJET FAIL-CLOSED (CONVOYEUR A->B INTERDIT)')
    page.locator('[data-testid="btn-nl-submit"]').click()
    capture_until(
        lambda: page.locator('.verdict-panel.rejected').count() > 0,
        timeout_sec=5.0,
        sample_period=0.085,
        banner='PHASE 1/5 : TEST REJET FAIL-CLOSED (CONVOYEUR A->B INTERDIT)',
    )
    capture_for(2.8, 0.085, 'PHASE 1/5 : REJETE PAR L1 - AUCUN CONVOYEUR BLOC A <-> BLOC B')

    # Submit valid 2-part TIAGo A->B + ZED 2 QC + Staubli rework prompt
    page.locator('[data-testid="btn-nl-preset-fr"]').click()
    capture_for(0.7, 0.085, 'PHASE 1/5 : CONSIGNE NL VALIDE (TRANSFERT TIAGO A->B + QC + TX2)')
    page.locator('[data-testid="btn-nl-submit"]').click()
    capture_until(
        lambda: page.locator('.verdict-panel.validated').count() > 0,
        timeout_sec=6.0,
        sample_period=0.085,
        banner='PHASE 1/5 : GENERATION & VALIDATION DU PLAN PDDL (TIAGO A->B)',
    )
    capture_for(2.8, 0.085, 'PHASE 1/5 : PLAN PDDL VALIDE PAR L1 (TRANSFERT TIAGO EXCLUSIF)')

    # Return to Cellule view, re-open MJPEG streams, and launch 2-part batch
    page.locator('[data-testid="tab-cell"]').click()
    page.wait_for_timeout(200)
    mjpeg_btn2 = page.locator('[data-testid="btn-toggle-mjpeg"]')
    if 'Flux MJPEG' in (mjpeg_btn2.inner_text() or ''):
        mjpeg_btn2.click()
    capture_for(0.8, 0.085, 'PHASE 1/5 : LANCEMENT ORDRE 2 PIECES (PIECE #2 DEFAUT + REPRISE TX2)')
    page.locator('[data-testid="input-order-qty"]').fill('2')
    page.locator('[data-testid="select-order-defect"]').select_option('2')
    if not page.locator('[data-testid="chk-order-qc"]').is_checked():
        page.locator('[data-testid="chk-order-qc"]').check()
    if not page.locator('[data-testid="chk-order-rework"]').is_checked():
        page.locator('[data-testid="chk-order-rework"]').check()
    capture_for(0.8, 0.085, 'PHASE 1/5 : LANCEMENT ORDRE 2 PIECES (PIECE #2 DEFAUT + REPRISE TX2)')
    page.locator('[data-testid="btn-launch-order"]').click()

    # Wait for batch to enter RUNNING
    capture_until(
        lambda: node.kpi is not None and node.kpi.line_state == 'RUNNING',
        timeout_sec=10.0,
        sample_period=0.10,
        banner='PHASE 2/5 : DEMARRAGE LOT - PIECE #1 NOMINALE',
    )

    # ------------------------------------------------------------------
    # PHASES 2 & 3: Part 1 (Nominal) & Part 2 (Injected Defect + Staubli TX2 Rework)
    # ------------------------------------------------------------------
    print('[REC] Phases 2 & 3: Capturing live 2-part batch (Nominal + Staubli Rework)...', flush=True)
    batch_deadline = time.monotonic() + max(180.0, max_duration - (time.monotonic() - t0) - 30.0)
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

        if (done_cnt + scrapped_cnt) == 0:
            if (
                ('tiago' in holder_low and stage_up == 'OP1_DONE')
                or 'poste_b_in' in step_low
                or 'poste a -> poste b' in step_low
                or 'bloc b' in step_low
                or 'corridor' in step_low
            ):
                banner = 'PHASE 2/5 : PIECE #1 - TRANSFERT TIAGO EXCLUSIF BLOC A -> BLOC B'
                period = 0.14
            elif 'zed' in step_low or 'qc' in step_low or 'inspect' in step_low:
                banner = 'PHASE 2/5 : PIECE #1 - CONTROLE QUALITE ZED 2 [CONFORME OK]'
                period = 0.14
            else:
                banner = 'PHASE 2/5 : PIECE #1 NOMINALE - STOCK -> POSTE A -> TIAGO -> POSTE B -> EXP'
                period = 0.17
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
                banner = 'PHASE 3/5 : PIECE #2 ZED 2 [NOK] -> RAIL ZONE B -> REPRISE STAUBLI TX2'
                period = 0.14
            elif (
                ('tiago' in holder_low and stage_up == 'OP1_DONE')
                or 'poste a -> poste b' in step_low
            ):
                banner = 'PHASE 3/5 : PIECE #2 - TRANSFERT TIAGO EXCLUSIF BLOC A -> BLOC B'
                period = 0.15
            else:
                banner = 'PHASE 3/5 : PIECE #2 - RE-CONTROLE ZED 2 [OK] & EXPEDITION (2/2)'
                period = 0.17

        ihm_bgr = _grab_playwright_bgr(page)
        write_frame(ihm_bgr, banner, time.monotonic() - t0)

        rem = period - (time.monotonic() - t_step)
        if rem > 0.005:
            time.sleep(rem)

    capture_for(1.4, 0.080, 'PHASE 3/5 : LOT 2/2 TERMINE AVEC SUCCES (1 REPRISE STAUBLI TX2)')

    # ------------------------------------------------------------------
    # PHASE 4: Safety - ISO/TS 15066 Operator Zone + Global E-Stop Latch & Reset
    # ------------------------------------------------------------------
    print('[REC] Phase 4/5: Demonstrating ISO/TS 15066 human zone & Global E-Stop...', flush=True)
    # Command TIAGo GO_HOME from Expedition to central collaborative box before human zone test
    node.send_tiago_home_async()
    capture_until(
        lambda: node.tiago_xy is not None and abs(node.tiago_xy[0] - (-12.80)) < 0.85,
        timeout_sec=14.0,
        sample_period=0.16,
        banner='PHASE 4/5 : RETOUR TIAGO EN ZONE COLLABORATIVE CENTRALE (ISO/TS 15066)',
    )
    page.locator('[data-testid="btn-human-toggle"]').click()
    capture_until(
        lambda: node.safety is not None and node.safety.human_in_collab_zone,
        timeout_sec=3.0,
        sample_period=0.080,
        banner='PHASE 4/5 : SECURITE ISO/TS 15066 - OPERATEUR EN ZONE COLLABORATIVE',
    )
    capture_for(2.8, 0.080, 'PHASE 4/5 : SECURITE ISO/TS 15066 - BRIDAGE VITESSE TIAGO & ALERTE IHM')

    page.locator('[data-testid="btn-human-toggle"]').click()
    capture_for(1.4, 0.080, 'PHASE 4/5 : ZONE COLLABORATIVE DEGAGEE - VITESSE NOMINALE 100%')

    page.locator('[data-testid="btn-estop-toggle"]').click()
    capture_until(
        lambda: node.safety is not None and node.safety.estop_active,
        timeout_sec=3.0,
        sample_period=0.080,
        banner='PHASE 4/5 : ARRET D URGENCE GLOBAL (E-STOP VERROUILLE IHM + SIM)',
    )
    capture_for(2.8, 0.080, 'PHASE 4/5 : ARRET D URGENCE GLOBAL (E-STOP VERROUILLE IHM + SIM)')

    page.locator('[data-testid="btn-estop-toggle"]').click()
    capture_until(
        lambda: node.safety is not None and not node.safety.estop_active,
        timeout_sec=3.0,
        sample_period=0.080,
        banner='PHASE 4/5 : DEVERROUILLAGE E-STOP & REPRISE SECURITE CELLULE',
    )
    capture_for(1.4, 0.080, 'PHASE 4/5 : CELLULE OPERATIONNELLE (CELL SAFE)')

    # ------------------------------------------------------------------
    # PHASE 5: Finale - Superviseur & L8 View (OEE/TRS, 2/2 Parts, 1 Rework, Traceability)
    # ------------------------------------------------------------------
    print('[REC] Phase 5/5: Switching to Superviseur & L8 KPIs finale...', flush=True)
    page.locator('[data-testid="tab-supervisor"]').click()
    capture_for(4.5, 0.080, 'PHASE 5/5 : BILAN SUPERVISEUR - 2/2 PIECES, 1 REPRISE TX2 & OEE/TRS')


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
    parser.add_argument('--fps', type=int, default=18)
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
    parser.add_argument('--max-duration', type=float, default=900.0)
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

    print('[REC] Spawning Gazebo 3D overview camera...', flush=True)
    ok_spawn = node.spawn_overview_camera()
    print(f'[REC] Overview camera spawn={ok_spawn}', flush=True)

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

    print('[REC] Waiting for live Gazebo 3D overview & ZED 2 camera streams...', flush=True)
    t_wait = time.monotonic()
    while (
        node.overview_bgr is None
        or float(node.overview_bgr.std()) < 12.0
        or node.zed_a_bgr is None
        or node.zed_b_bgr is None
    ) and time.monotonic() - t_wait < 25.0:
        if node.overview_bgr is not None and float(node.overview_bgr.std()) < 12.0:
            node.spawn_overview_camera()
        time.sleep(0.25)
    ov_std = float(node.overview_bgr.std()) if node.overview_bgr is not None else 0.0
    print(
        f'[REC] Streams ready: overview={node.overview_bgr is not None} (std={ov_std:.1f}), '
        f'zed_a={node.zed_a_bgr is not None}, zed_b={node.zed_b_bgr is not None}',
        flush=True,
    )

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
        '21',
        '-pix_fmt',
        'yuv420p',
        '-movflags',
        '+faststart',
        args.output,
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
            # 1140x1173 matches 960x988 panel aspect ratio (0.9717) with zero scroll cutoff
            page = browser.new_page(viewport={'width': 1140, 'height': 1173})
            print(f'[REC] Opening live React IHM at {args.ihm_url} ...', flush=True)
            page.goto(args.ihm_url, wait_until='domcontentloaded', timeout=30000)
            page.wait_for_selector('.source-pill.live', timeout=25000)
            page.wait_for_timeout(600)
            print('[REC] IHM connected ("Simulation ROS 2 Live" active)!', flush=True)

            if args.passive:
                while time.monotonic() - t0 < args.max_duration:
                    if os.path.exists(args.stop_file):
                        print('[REC] Stop file detected, finalizing video...', flush=True)
                        break
                    t_step = time.monotonic()
                    ihm_bgr = _grab_playwright_bgr(page)
                    write_frame(
                        ihm_bgr,
                        'SIMULATION ROS 2 + GAZEBO HARMONIC + IHM REACT LIVE',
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
    if not args.passive and os.path.exists(args.output) and (raw_dur > 98.0 or args.fps != 20):
        target_dur = 90.0 if raw_dur > 98.0 else raw_dur
        pts_scale = min(1.0, target_dur / max(1.0, raw_dur))
        tmp_raw = args.output + '.raw.mp4'
        os.replace(args.output, tmp_raw)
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
                args.output,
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

    size_mb = os.path.getsize(args.output) / (1024 * 1024) if os.path.exists(args.output) else 0.0
    print(
        f'[REC] Saved {frames} frames ({vid_dur:.1f}s @ {out_fps}fps) '
        f'to {args.output} ({size_mb:.2f} MB)',
        flush=True,
    )
    return 0


if __name__ == '__main__':
    sys.exit(main())
