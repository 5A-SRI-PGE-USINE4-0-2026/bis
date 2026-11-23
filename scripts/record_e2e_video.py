#!/usr/bin/env python3
"""Record a complete 1280x720 H.264 MP4 video of the Usine 4.0 Room 315 E2E simulation.

Composites:
  - Main panel (840x546): Live Gazebo Harmonic 3D Ogre2 overview camera of Room 315
  - Right top  (416x268): Live ZED 2 Poste A OpenCV HUD feed
  - Right bot  (416x268): Live ZED 2 Poste B OpenCV HUD feed
  - Top/Bottom bars     : Real-time PlanSys2 step, OEE/TRS KPIs, Workpiece twin,
                          ISO/TS 15066 distance/scale, and Global E-Stop status.

Spawns the temporary Gazebo overview camera via /world/usine40_room315/create and
bridges it with ros_gz_bridge, then runs until --stop-file appears (or timeout).
"""

from __future__ import annotations

import argparse
import os
import signal
import subprocess
import sys
import threading
import time
from typing import Any

import cv2
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose, SpawnEntity
from sensor_msgs.msg import Image
from usine40_interfaces.msg import CellKpi, SafetyStatus, StationStatus, WorkpieceState


OVERVIEW_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="usine40_overview_cam">
    <static>true</static>
    <pose>-12.80 1.35 2.75 0 0.36 -1.5708</pose>
    <link name="cam_link">
      <sensor name="overview_camera" type="camera">
        <always_on>true</always_on>
        <update_rate>2</update_rate>
        <visualize>false</visualize>
        <topic>/usine40/overview_cam/image</topic>
        <camera>
          <horizontal_fov>1.62</horizontal_fov>
          <image>
            <width>840</width>
            <height>546</height>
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
    def __init__(self) -> None:
        super().__init__('usine40_video_recorder')
        self._lock = threading.Lock()
        self.overview_bgr: np.ndarray | None = None
        self.zed_a_bgr: np.ndarray | None = None
        self.zed_b_bgr: np.ndarray | None = None
        self.kpi: CellKpi | None = None
        self.safety: SafetyStatus | None = None
        self.workpiece: WorkpieceState | None = None
        self.station_states: dict[str, str] = {}

        self.spawn_cli = self.create_client(SpawnEntity, '/world/usine40_room315/create')
        self.set_pose_cli = self.create_client(SetEntityPose, '/world/usine40_room315/set_pose')
        self.create_subscription(Image, '/usine40/overview_cam/image_raw', self._on_overview, 5)
        self.create_subscription(Image, '/usine40/perception/poste_a/annotated_image', self._on_zed_a, 5)
        self.create_subscription(Image, '/usine40/perception/poste_b/annotated_image', self._on_zed_b, 5)
        self.create_subscription(CellKpi, '/usine40/kpi', self._on_kpi, 10)
        self.create_subscription(SafetyStatus, '/usine40/safety/status', self._on_safety, 10)
        self.create_subscription(WorkpieceState, '/usine40/workpieces/active_state', self._on_wp, 10)
        self.create_subscription(StationStatus, '/usine40/stations/status', self._on_station, 20)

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

    def spawn_overview_camera(self) -> bool:
        if not self.spawn_cli.wait_for_service(timeout_sec=15.0):
            return False
        req = SpawnEntity.Request()
        req.entity_factory.name = 'usine40_overview_cam'
        req.entity_factory.sdf = OVERVIEW_SDF
        req.entity_factory.allow_renaming = False
        fut = self.spawn_cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 8.0:
            time.sleep(0.05)
        if fut.done() and fut.result() is not None and fut.result().success:
            return True
        if self.set_pose_cli.wait_for_service(timeout_sec=3.0):
            preq = SetEntityPose.Request()
            preq.entity.name = 'usine40_overview_cam'
            preq.entity.type = Entity.MODEL
            preq.pose.position.x = -12.80
            preq.pose.position.y = 1.35
            preq.pose.position.z = 2.75
            preq.pose.orientation.x = 0.127
            preq.pose.orientation.y = 0.127
            preq.pose.orientation.z = -0.696
            preq.pose.orientation.w = 0.696
            pfut = self.set_pose_cli.call_async(preq)
            t1 = time.monotonic()
            while not pfut.done() and time.monotonic() - t1 < 5.0:
                time.sleep(0.05)
            return True
        return False

    def render_composite(self, elapsed_wall: float) -> np.ndarray:
        canvas = np.full((720, 1280, 3), (20, 24, 32), dtype=np.uint8)
        font = cv2.FONT_HERSHEY_SIMPLEX

        with self._lock:
            ov = self.overview_bgr.copy() if self.overview_bgr is not None else None
            za = self.zed_a_bgr.copy() if self.zed_a_bgr is not None else None
            zb = self.zed_b_bgr.copy() if self.zed_b_bgr is not None else None
            kpi = self.kpi
            saf = self.safety
            wp = self.workpiece

        # Top header bar (0..56)
        cv2.rectangle(canvas, (0, 0), (1280, 56), (14, 18, 25), -1)
        cv2.line(canvas, (0, 56), (1280, 56), (55, 70, 95), 1)
        cv2.putText(
            canvas,
            'UPSSITECH SRI  |  USINE 4.0 COLLABORATIVE (SALLE 315 MFJA)  |  ROS 2 JAZZY + GAZEBO HARMONIC',
            (18, 35),
            font,
            0.58,
            (235, 242, 252),
            2,
            cv2.LINE_AA,
        )

        # Safety badge top-right
        if saf is not None and saf.estop_active:
            badge_col, badge_txt = (40, 40, 220), 'E-STOP ACTIVE'
        elif saf is not None and saf.tiago_speed_scale <= 0.0:
            badge_col, badge_txt = (30, 110, 235), f'ISO/TS 15066 STOP ({saf.human_distance_m:.2f}m)'
        elif saf is not None and saf.tiago_speed_scale < 1.0:
            badge_col, badge_txt = (25, 165, 220), f'ISO/TS 15066 SLOW ({saf.tiago_speed_scale*100:.0f}%)'
        else:
            dist_txt = f'{saf.human_distance_m:.2f}m' if saf is not None else '3.20m'
            badge_col, badge_txt = (40, 155, 65), f'CELL SAFE  |  HUMAN {dist_txt}'
        cv2.rectangle(canvas, (980, 10), (1264, 46), badge_col, -1)
        cv2.putText(canvas, badge_txt, (992, 34), font, 0.50, (255, 255, 255), 2, cv2.LINE_AA)

        # Main Gazebo 3D Overview (x=12..852, y=68..614 -> 840x546)
        if ov is not None:
            ov_res = cv2.resize(ov, (840, 546), interpolation=cv2.INTER_AREA)
            canvas[68:614, 12:852] = ov_res
        else:
            cv2.rectangle(canvas, (12, 68), (852, 614), (30, 36, 46), -1)
            cv2.putText(canvas, 'Connecting to Gazebo 3D Overview Camera...', (210, 340), font, 0.7, (170, 185, 205), 2)
        cv2.rectangle(canvas, (12, 68), (852, 614), (70, 90, 120), 1)
        cv2.rectangle(canvas, (14, 70), (315, 96), (14, 18, 25), -1)
        cv2.putText(canvas, 'GAZEBO 3D  |  SALLE 315 LIVE', (22, 88), font, 0.48, (110, 230, 140), 1, cv2.LINE_AA)

        # Right ZED 2 Poste A (x=864..1268, y=68..336 -> 404x268)
        if za is not None:
            canvas[68:336, 864:1268] = cv2.resize(za, (404, 268), interpolation=cv2.INTER_AREA)
        else:
            cv2.rectangle(canvas, (864, 68), (1268, 336), (28, 34, 44), -1)
            cv2.putText(canvas, 'ZED 2 POSTE A (waiting...)', (945, 205), font, 0.52, (160, 175, 195), 1)
        cv2.rectangle(canvas, (864, 68), (1268, 336), (70, 90, 120), 1)

        # Right ZED 2 Poste B (x=864..1268, y=346..614 -> 404x268)
        if zb is not None:
            canvas[346:614, 864:1268] = cv2.resize(zb, (404, 268), interpolation=cv2.INTER_AREA)
        else:
            cv2.rectangle(canvas, (864, 346), (1268, 614), (28, 34, 44), -1)
            cv2.putText(canvas, 'ZED 2 POSTE B (waiting...)', (945, 483), font, 0.52, (160, 175, 195), 1)
        cv2.rectangle(canvas, (864, 346), (1268, 614), (70, 90, 120), 1)

        # Bottom Telemetry & KPI Bar (624..712)
        cv2.rectangle(canvas, (12, 624), (1268, 710), (14, 18, 25), -1)
        cv2.rectangle(canvas, (12, 624), (1268, 710), (55, 70, 95), 1)

        if kpi is not None:
            state_str = kpi.line_state or 'IDLE'
            step_str = kpi.current_step_description or 'Ready'
            done_str = f'{kpi.parts_completed}/{kpi.target_quantity} (1stPass:{kpi.parts_conforming_first_pass} ReworkTX2:{kpi.parts_reworked} Scrap:{kpi.parts_scrapped})'
            oee_pct = kpi.oee_trs * 100.0 if kpi.oee_trs <= 1.01 else kpi.oee_trs
            conf_pct = kpi.conformity_rate * 100.0 if kpi.conformity_rate <= 1.01 else kpi.conformity_rate
            kpi_line = (
                f'STATE: {state_str}  |  BATCH: {kpi.active_batch_id or "-"}  |  '
                f'PROD: {done_str}  |  CONFORMITY: {conf_pct:.0f}%  |  OEE/TRS: {oee_pct:.1f}%'
            )
        else:
            step_str = 'Initializing ROS 2 + Gazebo...'
            kpi_line = 'STATE: INIT  |  Waiting for telemetry...'

        wp_line = ''
        if wp is not None and wp.part_id:
            wp_line = f'WORKPIECE: {wp.part_id}  [{wp.stage} @ {wp.holder}]  quality={wp.quality_status}'
        else:
            wp_line = f'REC TIME: {elapsed_wall:5.1f}s (5x timelapse)'

        cv2.putText(canvas, kpi_line, (24, 650), font, 0.50, (120, 210, 255), 1, cv2.LINE_AA)
        cv2.putText(canvas, f'STEP: {step_str[:88]}', (24, 676), font, 0.50, (240, 245, 250), 1, cv2.LINE_AA)
        cv2.putText(canvas, wp_line[:95], (24, 700), font, 0.44, (175, 220, 175), 1, cv2.LINE_AA)

        return canvas


def main() -> int:
    default_out = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        'docs',
        'media',
        'usine40_e2e_demo.mp4',
    )
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', default=default_out)
    parser.add_argument('--stop-file', default='/tmp/stop_usine40_rec')
    parser.add_argument('--sample-period', type=float, default=0.5, help='Wall seconds between captured frames (0.5s @ 10fps = 5x speed)')
    parser.add_argument('--fps', type=int, default=10)
    parser.add_argument('--max-duration', type=float, default=1200.0)
    args = parser.parse_args()

    os.makedirs(os.path.dirname(args.output), exist_ok=True)
    if os.path.exists(args.stop_file):
        os.remove(args.stop_file)

    rclpy.init()
    node = VideoRecorderNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    print('[REC] Spawning Gazebo 3D overview camera...')
    ok_spawn = node.spawn_overview_camera()
    print(f'[REC] Overview camera spawn={ok_spawn}')

    bridge_proc = subprocess.Popen(
        [
            'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
            '/usine40/overview_cam/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '--ros-args', '-r', '/usine40/overview_cam/image:=/usine40/overview_cam/image_raw',
            '-r', '__node:=usine40_overview_cam_bridge',
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )

    # Wait briefly for first overview frame
    t_wait = time.monotonic()
    while node.overview_bgr is None and time.monotonic() - t_wait < 10.0:
        time.sleep(0.2)
    print(f'[REC] Overview frame ready={node.overview_bgr is not None}')

    ffmpeg_cmd = [
        'ffmpeg', '-y',
        '-f', 'rawvideo',
        '-vcodec', 'rawvideo',
        '-pix_fmt', 'bgr24',
        '-s', '1280x720',
        '-r', str(args.fps),
        '-i', '-',
        '-c:v', 'libx264',
        '-preset', 'medium',
        '-crf', '23',
        '-pix_fmt', 'yuv420p',
        '-movflags', '+faststart',
        args.output,
    ]
    ff_log = open('/tmp/usine40_ffmpeg.log', 'w', encoding='utf-8')
    ff = subprocess.Popen(ffmpeg_cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=ff_log)

    t0 = time.monotonic()
    frames = 0
    try:
        while time.monotonic() - t0 < args.max_duration:
            if os.path.exists(args.stop_file):
                print('[REC] Stop file detected, finalizing video...')
                break
            frame = node.render_composite(time.monotonic() - t0)
            assert ff.stdin is not None
            ff.stdin.write(frame.tobytes())
            frames += 1
            time.sleep(args.sample_period)
    finally:
        if ff.stdin:
            ff.stdin.close()
        ff.wait(timeout=30)
        bridge_proc.terminate()
        try:
            bridge_proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            bridge_proc.kill()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    size_mb = os.path.getsize(args.output) / (1024 * 1024) if os.path.exists(args.output) else 0.0
    print(f'[REC] Saved {frames} frames ({frames/args.fps:.1f}s video) to {args.output} ({size_mb:.2f} MB)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
