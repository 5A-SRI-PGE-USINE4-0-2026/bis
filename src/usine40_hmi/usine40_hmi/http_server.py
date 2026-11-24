"""Zero-dependency stdlib ThreadingHTTPServer for Usine 4.0 Web HMI (Lot 7).

Exposes REST telemetry/control endpoints, live JPEG snapshots, and MJPEG streams
for ZED 2 Poste A & Poste B cameras alongside the static French SCADA dashboard.
"""

from __future__ import annotations

from dataclasses import dataclass
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
import time
from typing import Any, Callable, Dict, Optional
from urllib.parse import parse_qs, urlparse

from usine40_hmi.hmi_state import HmiStateStore, make_placeholder_svg


CommandResult = Dict[str, Any]


@dataclass
class HmiCommandCallbacks:
    """Injectable callbacks bridging HTTP POST routes to ROS 2 services (or test mocks)."""

    start_order: Optional[Callable[[Dict[str, Any]], CommandResult]] = None
    set_pause: Optional[Callable[[bool], CommandResult]] = None
    reset_cell: Optional[Callable[[], CommandResult]] = None
    set_estop: Optional[Callable[[bool], CommandResult]] = None
    set_human_presence: Optional[Callable[[bool], CommandResult]] = None
    parse_nl: Optional[Callable[[str, bool], CommandResult]] = None
    approve_nl: Optional[Callable[[str, bool], CommandResult]] = None


class _Usine40HttpServer(ThreadingHTTPServer):
    """ThreadingHTTPServer carrying shared HMI state, callbacks, and shutdown event."""

    allow_reuse_address = True
    daemon_threads = True

    def __init__(
        self,
        server_address: tuple[str, int],
        state_store: HmiStateStore,
        callbacks: HmiCommandCallbacks,
        static_dir: Path,
        mjpeg_fps: float = 10.0,
    ) -> None:
        self.state_store = state_store
        self.callbacks = callbacks
        self.static_dir = Path(static_dir)
        self.react_dist_dir = self._discover_react_dist(Path(static_dir))
        self.mjpeg_fps = max(1.0, min(30.0, float(mjpeg_fps)))
        self.stop_event = threading.Event()
        super().__init__(server_address, Usine40RequestHandler)

    @staticmethod
    def _discover_react_dist(static_dir: Path) -> Path:
        here = Path(__file__).resolve()
        for parent in [static_dir, *here.parents]:
            cand = parent / 'dist'
            if (cand / 'index.html').is_file():
                return cand
        return here.parents[3] / 'dist' if len(here.parents) > 3 else static_dir / 'dist'


class Usine40RequestHandler(BaseHTTPRequestHandler):
    """HTTP request handler serving static UI, REST API, JPEG frames, and MJPEG streams."""

    protocol_version = 'HTTP/1.1'

    def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
        # Suppress noisy per-poll access logs on stdout; ROS node logs lifecycle & errors.
        return

    def _send_cors_headers(self) -> None:
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
        self.send_header('Access-Control-Allow-Headers', 'Content-Type')

    def _send_json(self, status: int, payload: Dict[str, Any]) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode('utf-8')
        self.send_response(status)
        self._send_cors_headers()
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _send_bytes(self, status: int, content_type: str, body: bytes) -> None:
        self.send_response(status)
        self._send_cors_headers()
        self.send_header('Content-Type', content_type)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _read_json_body(self) -> tuple[Optional[Dict[str, Any]], Optional[str]]:
        raw_len = self.headers.get('Content-Length', '0').strip()
        try:
            length = int(raw_len)
        except ValueError:
            return None, 'Invalid Content-Length header'
        if length <= 0:
            return {}, None
        if length > 1024 * 1024:
            return None, 'Request body too large'
        raw = self.rfile.read(length)
        if not raw.strip():
            return {}, None
        try:
            parsed = json.loads(raw.decode('utf-8'))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            return None, f'Malformed JSON payload: {exc}'
        if not isinstance(parsed, dict):
            return None, 'JSON body must be an object'
        return parsed, None

    def _serve_index(self) -> None:
        server: _Usine40HttpServer = self.server  # type: ignore[assignment]
        index_path = server.static_dir / 'index.html'
        if not index_path.is_file():
            self._send_json(
                HTTPStatus.NOT_FOUND,
                {'error': f'Dashboard index.html not found at {index_path}'},
            )
            return
        body = index_path.read_bytes()
        self._send_bytes(HTTPStatus.OK, 'text/html; charset=utf-8', body)

    def _serve_camera_jpg(self, camera_id: str, query: Dict[str, list[str]]) -> None:
        server: _Usine40HttpServer = self.server  # type: ignore[assignment]
        fmt = (query.get('format') or ['jpg'])[0].strip().lower()
        jpeg_bytes, is_placeholder, _ = server.state_store.get_camera_jpeg(camera_id)
        if fmt == 'svg' and is_placeholder:
            svg = make_placeholder_svg(camera_id).encode('utf-8')
            self._send_bytes(HTTPStatus.OK, 'image/svg+xml; charset=utf-8', svg)
            return
        self._send_bytes(HTTPStatus.OK, 'image/jpeg', jpeg_bytes)

    def _serve_camera_mjpeg(self, camera_id: str, query: Dict[str, list[str]]) -> None:
        server: _Usine40HttpServer = self.server  # type: ignore[assignment]
        max_frames = 0
        if 'max_frames' in query:
            try:
                max_frames = max(0, int(query['max_frames'][0]))
            except ValueError:
                max_frames = 0

        boundary = 'usine40frame'
        self.send_response(HTTPStatus.OK)
        self._send_cors_headers()
        self.send_header('Content-Type', f'multipart/x-mixed-replace; boundary={boundary}')
        self.send_header('Cache-Control', 'no-store, no-cache, must-revalidate, max-age=0')
        self.send_header('Pragma', 'no-cache')
        self.send_header('Connection', 'close')
        self.end_headers()

        interval = 1.0 / server.mjpeg_fps
        sent = 0
        try:
            while not server.stop_event.is_set():
                jpeg_bytes, _, _ = server.state_store.get_camera_jpeg(camera_id)
                chunk = (
                    f'--{boundary}\r\n'
                    f'Content-Type: image/jpeg\r\n'
                    f'Content-Length: {len(jpeg_bytes)}\r\n\r\n'
                ).encode('ascii') + jpeg_bytes + b'\r\n'
                self.wfile.write(chunk)
                self.wfile.flush()
                sent += 1
                if max_frames > 0 and sent >= max_frames:
                    break
                if server.stop_event.wait(interval):
                    break
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            return

    def do_OPTIONS(self) -> None:  # noqa: N802
        self.send_response(HTTPStatus.NO_CONTENT)
        self._send_cors_headers()
        self.send_header('Content-Length', '0')
        self.end_headers()

    def do_GET(self) -> None:  # noqa: N802
        server: _Usine40HttpServer = self.server  # type: ignore[assignment]
        parsed = urlparse(self.path)
        path = parsed.path
        query = parse_qs(parsed.query)

        if path in ('/', '/index.html'):
            self._serve_index()
            return

        if path in ('/ihm', '/ihm/', '/ihm/index.html'):
            react_index = server.react_dist_dir / 'index.html'
            if react_index.is_file():
                self._send_bytes(HTTPStatus.OK, 'text/html; charset=utf-8', react_index.read_bytes())
                return

        if path == '/config.json':
            for cfg_cand in (
                server.react_dist_dir / 'config.json',
                server.react_dist_dir.parent / 'public' / 'config.json',
            ):
                if cfg_cand.is_file():
                    self._send_bytes(
                        HTTPStatus.OK, 'application/json; charset=utf-8', cfg_cand.read_bytes()
                    )
                    return

        if path.startswith('/assets/'):
            rel = path.lstrip('/')
            asset_path = (server.react_dist_dir / rel).resolve()
            if (
                server.react_dist_dir.resolve() in asset_path.parents
                and asset_path.is_file()
            ):
                ext = asset_path.suffix.lower()
                mime = {
                    '.js': 'application/javascript; charset=utf-8',
                    '.css': 'text/css; charset=utf-8',
                    '.svg': 'image/svg+xml',
                    '.json': 'application/json; charset=utf-8',
                    '.png': 'image/png',
                }.get(ext, 'application/octet-stream')
                self._send_bytes(HTTPStatus.OK, mime, asset_path.read_bytes())
                return

        if path == '/api/health':
            snap = server.state_store.snapshot()
            self._send_json(
                HTTPStatus.OK,
                {
                    'status': 'ok',
                    'ros_connected': snap['ros_connected'],
                    'uptime_sec': snap['uptime_sec'],
                    'line_state': snap['kpi']['line_state'],
                },
            )
            return

        if path == '/api/state':
            self._send_json(HTTPStatus.OK, server.state_store.snapshot())
            return

        if path == '/api/camera/poste_a.jpg':
            self._serve_camera_jpg('poste_a', query)
            return

        if path == '/api/camera/poste_b.jpg':
            self._serve_camera_jpg('poste_b', query)
            return

        if path == '/api/camera/poste_a.mjpg':
            self._serve_camera_mjpeg('poste_a', query)
            return

        if path == '/api/camera/poste_b.mjpg':
            self._serve_camera_mjpeg('poste_b', query)
            return

        self._send_json(HTTPStatus.NOT_FOUND, {'error': f'Unknown route: {path}'})

    def _invoke_callback(
        self,
        callback: Optional[Callable[..., CommandResult]],
        *args: Any,
        unavailable_msg: str = 'ROS 2 service backend unavailable',
    ) -> None:
        if callback is None:
            self._send_json(
                HTTPStatus.SERVICE_UNAVAILABLE,
                {'ok': False, 'message': unavailable_msg},
            )
            return
        try:
            result = callback(*args)
            status = HTTPStatus.OK if result.get('ok', True) else HTTPStatus.BAD_REQUEST
            self._send_json(status, result)
        except Exception as exc:
            self._send_json(
                HTTPStatus.INTERNAL_SERVER_ERROR,
                {'ok': False, 'message': f'Internal HMI error: {exc}'},
            )

    def do_POST(self) -> None:  # noqa: N802
        server: _Usine40HttpServer = self.server  # type: ignore[assignment]
        path = urlparse(self.path).path
        body, err = self._read_json_body()
        if err is not None or body is None:
            self._send_json(HTTPStatus.BAD_REQUEST, {'ok': False, 'message': err or 'Bad request'})
            return

        cb = server.callbacks

        if path == '/api/order':
            order_payload = {
                'batch_id': str(body.get('batch_id', '')),
                'quantity': max(1, int(body.get('quantity', 1))),
                'enable_qc': bool(body.get('enable_qc', True)),
                'enable_rework': bool(body.get('enable_rework', True)),
                'inject_defect_on_index': max(0, int(body.get('inject_defect_on_index', 0))),
                'source': str(body.get('source', 'hmi')),
            }
            self._invoke_callback(cb.start_order, order_payload)
            return

        if path == '/api/pause':
            paused = bool(body.get('paused', body.get('data', True)))
            self._invoke_callback(cb.set_pause, paused)
            return

        if path == '/api/reset':
            self._invoke_callback(cb.reset_cell)
            return

        if path == '/api/estop':
            active = bool(body.get('active', body.get('data', True)))
            self._invoke_callback(cb.set_estop, active)
            return

        if path == '/api/human':
            present = bool(body.get('present', body.get('data', True)))
            self._invoke_callback(cb.set_human_presence, present)
            return

        if path == '/api/nl/parse':
            instruction = str(body.get('instruction', '')).strip()
            if not instruction:
                self._send_json(
                    HTTPStatus.BAD_REQUEST,
                    {'ok': False, 'message': 'Champ "instruction" vide.'},
                )
                return
            auto_confirm = bool(body.get('auto_confirm', False))
            self._invoke_callback(cb.parse_nl, instruction, auto_confirm)
            return

        if path == '/api/nl/approve':
            proposal_id = str(body.get('proposal_id', '')).strip()
            approve = bool(body.get('approve', True))
            if not proposal_id:
                self._send_json(
                    HTTPStatus.BAD_REQUEST,
                    {'ok': False, 'message': 'Champ "proposal_id" requis.'},
                )
                return
            self._invoke_callback(cb.approve_nl, proposal_id, approve)
            return

        self._send_json(HTTPStatus.NOT_FOUND, {'ok': False, 'message': f'Unknown route: {path}'})


class HmiHttpServer:
    """Lifecycle wrapper running `_Usine40HttpServer` in a background thread."""

    def __init__(
        self,
        host: str,
        port: int,
        state_store: HmiStateStore,
        callbacks: Optional[HmiCommandCallbacks] = None,
        static_dir: Optional[Path] = None,
        mjpeg_fps: float = 10.0,
    ) -> None:
        self._host = host
        self._requested_port = int(port)
        self._state_store = state_store
        self._callbacks = callbacks or HmiCommandCallbacks()
        self._static_dir = Path(static_dir) if static_dir else Path(__file__).resolve().parent / 'static'
        self._mjpeg_fps = float(mjpeg_fps)
        self._httpd: Optional[_Usine40HttpServer] = None
        self._thread: Optional[threading.Thread] = None

    @property
    def port(self) -> int:
        if self._httpd is not None:
            return int(self._httpd.server_address[1])
        return self._requested_port

    @property
    def address(self) -> str:
        return f'http://{self._host}:{self.port}'

    def start(self) -> None:
        if self._httpd is not None:
            return
        self._httpd = _Usine40HttpServer(
            (self._host, self._requested_port),
            state_store=self._state_store,
            callbacks=self._callbacks,
            static_dir=self._static_dir,
            mjpeg_fps=self._mjpeg_fps,
        )
        self._thread = threading.Thread(
            target=self._httpd.serve_forever,
            kwargs={'poll_interval': 0.2},
            name='usine40_hmi_http',
            daemon=True,
        )
        self._thread.start()

    def stop(self) -> None:
        if self._httpd is None:
            return
        self._httpd.stop_event.set()
        self._httpd.shutdown()
        self._httpd.server_close()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._httpd = None
        self._thread = None
