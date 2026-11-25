"""Unit and integration tests for usine40_hmi (pure Python, zero ROS 2 required)."""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

# Ensure package import works both under pytest and direct invocation
_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from usine40_hmi.hmi_state import (  # noqa: E402
    HmiStateStore,
    encode_ros_image_to_jpeg,
    make_placeholder_jpeg,
    quaternion_to_yaw,
)
from usine40_hmi.http_server import HmiCommandCallbacks, HmiHttpServer  # noqa: E402


class TestHmiStateStore(unittest.TestCase):
    """Tests for thread-safe telemetry aggregation and serialization."""

    def test_initial_snapshot_is_json_serializable(self) -> None:
        store = HmiStateStore()
        snap = store.snapshot()
        encoded = json.dumps(snap, ensure_ascii=False)
        decoded = json.loads(encoded)
        self.assertEqual(decoded['kpi']['line_state'], 'IDLE')
        self.assertIn('poste_a', decoded['stations'])
        self.assertIn('poste_b', decoded['stations'])
        self.assertIn('staubli', decoded['stations'])
        self.assertIn('left', decoded['shuttles'])
        self.assertIn('right', decoded['shuttles'])
        self.assertFalse(decoded['safety']['estop_active'])
        self.assertAlmostEqual(decoded['tiago_pose']['x'], -12.80, places=2)

    def test_kpi_and_active_plan_parsing(self) -> None:
        store = HmiStateStore()
        plan_steps = [
            {'action': 'tiago_transport(stock, poste_a)', 'status': 'done', 'part_id': 'P001'},
            {'action': 'yaskawa_op1(poste_a)', 'status': 'active', 'part_id': 'P001'},
        ]
        store.update_kpi({
            'line_state': 'RUNNING',
            'active_batch_id': 'BATCH-01',
            'target_quantity': 2,
            'parts_started': 1,
            'parts_completed': 1,
            'parts_conforming_first_pass': 1,
            'oee_trs': 0.87,
            'conformity_rate': 100.0,
            'cadence_parts_per_hour': 48.0,
            'active_plan_json': json.dumps(plan_steps),
        })
        snap = store.snapshot()
        self.assertTrue(snap['ros_connected'])
        self.assertEqual(snap['kpi']['active_batch_id'], 'BATCH-01')
        self.assertEqual(len(snap['active_plan']), 2)
        self.assertEqual(snap['active_plan'][1]['status'], 'active')

        # Also supports production_orchestrator_node schema (action_name + completed_steps)
        store.update_kpi({
            'line_state': 'RUNNING',
            'active_plan_json': json.dumps({
                'steps': [
                    {'index': 0, 'action_name': 'tiago_deliver_poste_a', 'duration': 8.0},
                    {'index': 1, 'action_name': 'tiago_transfer_a_to_b', 'duration': 10.0},
                ],
                'completed_steps': 1,
                'total_steps': 2,
            }),
        })
        parsed_plan = store.snapshot()['active_plan']
        self.assertEqual(parsed_plan[0]['action'], 'tiago_deliver_poste_a')
        self.assertEqual(parsed_plan[0]['status'], 'done')
        self.assertEqual(parsed_plan[1]['action'], 'tiago_transfer_a_to_b')
        self.assertEqual(parsed_plan[1]['status'], 'active')

        # Malformed plan JSON must never crash
        store.update_kpi({'active_plan_json': '{not-valid-json'})
        self.assertEqual(store.snapshot()['active_plan'], [])

    def test_safety_poses_shuttles_workpieces_and_inspections(self) -> None:
        store = HmiStateStore()
        store.update_safety({
            'estop_active': False,
            'human_in_collab_zone': True,
            'human_distance_m': 1.65,
            'tiago_speed_scale': 0.35,
            'active_veto_reason': 'ISO15066_SLOW_ZONE',
            'active_locks': ['tiago_corridor'],
        })
        yaw = quaternion_to_yaw(0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0))
        self.assertAlmostEqual(yaw, math.pi / 2.0, places=4)
        store.update_pose('tiago', -11.66, -2.98, 0.0, 0.0)
        store.update_tiago_cmd_vel(0.55, -0.22)
        store.update_tiago_joints(
            ['torso_lift_joint', 'arm_1_joint', 'gripper_left_finger_joint', 'gripper_right_finger_joint'],
            [0.0624, 0.7696, 0.032, 0.032],
        )
        store.update_pose('human', -12.80, -1.60, 0.0, 0.0)
        store.update_robot_joints('poste_a', [0.0, -0.5, 1.0, 0.0, -0.8, 0.2])
        store.update_shuttle_state('left', {
            'name': 'L1',
            'mode': 'MOVING',
            'current_segment': 'DZI1L',
            'x': -10.50,
            'y': -3.86,
            'speed': 0.25,
        })
        store.update_workpieces_json(json.dumps([
            {'part_id': 'P001', 'stage': 'POSTE_B_QC', 'quality_status': 'NON_CONFORMING', 'simulated_defect': True, 'pose': {'x': -14.75, 'y': -2.95, 'z': 0.66}},
        ]))
        store.update_inspection('poste_b', {
            'inspection_phase': 'op2_qc',
            'part_id': 'P001',
            'part_detected': True,
            'orientation_ok': False,
            'conforming': False,
            'defect_type': 'MISALIGNED_RED',
            'confidence': 0.96,
            'orientation_deg': 25.8,
            'red_ratio': 0.72,
            'green_ratio': 0.04,
            'summary': 'Défaut détecté: pièce rouge mal orientée',
        })
        snap = store.snapshot()
        self.assertTrue(snap['safety']['human_in_collab_zone'])
        self.assertAlmostEqual(snap['safety']['tiago_speed_scale'], 0.35, places=2)
        self.assertAlmostEqual(snap['tiago_pose']['x'], -11.66, places=2)
        self.assertAlmostEqual(snap['tiago_pose']['y'], -2.98, places=2)
        self.assertAlmostEqual(snap['tiago_cmd_vel']['linear_x'], 0.55, places=2)
        self.assertIn('PAL', snap['tiago_model'])
        self.assertAlmostEqual(snap['robot_joints']['tiago']['torso_lift_m'], 0.0624, places=3)
        self.assertNotIn('bridge_pose', snap)
        self.assertEqual(snap['inter_bloc_link'], 'tiago')
        self.assertEqual(len(snap['robot_joints']['poste_a']['joints_deg']), 6)
        self.assertEqual(snap['shuttles']['left']['mode'], 'MOVING')
        self.assertEqual(len(snap['workpieces']), 1)
        self.assertFalse(snap['inspections']['poste_b']['conforming'])

    def test_traceability_ring_buffer_and_nl_proposal(self) -> None:
        store = HmiStateStore(traceability_max_events=100)
        for i in range(125):
            store.add_traceability_event(json.dumps({
                'source': 'ORCH',
                'part_id': f'P{i:03d}',
                'message': f'Event #{i}',
            }))
        snap = store.snapshot()
        self.assertEqual(len(snap['traceability']), 100)
        self.assertEqual(snap['traceability'][0]['part_id'], 'P025')
        self.assertEqual(snap['traceability'][-1]['part_id'], 'P124')

        store.update_nl_proposal({
            'proposal_id': 'PROP-42',
            'raw_instruction': 'Assemble 2 pièces',
            'detected_language': 'fr',
            'quantity': 2,
            'enable_qc': True,
            'enable_rework': True,
            'pddl_actions': ['(tiago-fetch stock poste_a)', '(hc10dt-op1 poste_a)'],
            'supervisor_valid': True,
            'supervisor_reason': 'OK',
            'status': 'PROPOSED',
        })
        self.assertEqual(store.snapshot()['latest_nl_proposal']['proposal_id'], 'PROP-42')

    def test_image_encoding_and_placeholders(self) -> None:
        from usine40_hmi import hmi_state as _hs

        ph = make_placeholder_jpeg('Poste A')
        self.assertTrue(ph.startswith(b'\xff\xd8'))
        self.assertTrue(ph.endswith(b'\xff\xd9'))

        # Synthesize 32x24 rgb8, bgr8, and mono8 images
        w, h = 32, 24
        rgb_bytes = bytes([20, 200, 40] * (w * h))
        has_encoder = (_hs.cv2 is not None and _hs.np is not None) or (_hs.PilImage is not None)
        jpg_rgb = encode_ros_image_to_jpeg(w, h, 'rgb8', rgb_bytes, step=w * 3, quality=80)
        if not has_encoder:
            self.assertIsNone(jpg_rgb)
            return

        self.assertIsNotNone(jpg_rgb)
        assert jpg_rgb is not None
        self.assertTrue(jpg_rgb.startswith(b'\xff\xd8'))

        jpg_bgr = encode_ros_image_to_jpeg(w, h, 'bgr8', rgb_bytes, step=w * 3, quality=80)
        self.assertIsNotNone(jpg_bgr)

        mono_bytes = bytes([128] * (w * h))
        jpg_mono = encode_ros_image_to_jpeg(w, h, 'mono8', mono_bytes, step=w, quality=75)
        self.assertIsNotNone(jpg_mono)


class TestHmiHttpServer(unittest.TestCase):
    """End-to-end HTTP tests against ThreadingHTTPServer bound to an ephemeral port."""

    def setUp(self) -> None:
        self.store = HmiStateStore()
        self.calls: list[tuple[str, object]] = []

        def on_order(payload: dict) -> dict:
            self.calls.append(('order', payload))
            return {'ok': True, 'accepted': True, 'batch_id': 'B-100', 'message': 'Order started'}

        def on_pause(paused: bool) -> dict:
            self.calls.append(('pause', paused))
            return {'ok': True, 'paused': paused, 'message': 'Paused updated'}

        def on_reset() -> dict:
            self.calls.append(('reset', None))
            return {'ok': True, 'message': 'Reset done'}

        def on_estop(active: bool) -> dict:
            self.calls.append(('estop', active))
            return {'ok': True, 'estop_active': active, 'message': 'E-Stop updated'}

        def on_human(present: bool) -> dict:
            self.calls.append(('human', present))
            return {'ok': True, 'present': present, 'message': 'Human updated'}

        def on_nl_parse(instruction: str, auto_confirm: bool) -> dict:
            self.calls.append(('nl_parse', (instruction, auto_confirm)))
            proposal = {
                'proposal_id': 'PROP-1',
                'raw_instruction': instruction,
                'detected_language': 'fr',
                'quantity': 2,
                'enable_qc': True,
                'enable_rework': True,
                'inject_defect_count': 1,
                'pddl_actions': ['(tiago-fetch stock poste_a)'],
                'supervisor_valid': True,
                'supervisor_reason': 'Validation déterministe OK',
                'status': 'PROPOSED',
            }
            self.store.update_nl_proposal(proposal)
            return {'ok': True, 'success': True, 'proposal': proposal}

        def on_nl_approve(proposal_id: str, approve: bool) -> dict:
            self.calls.append(('nl_approve', (proposal_id, approve)))
            return {'ok': True, 'accepted': True, 'message': 'Approved'}

        callbacks = HmiCommandCallbacks(
            start_order=on_order,
            set_pause=on_pause,
            reset_cell=on_reset,
            set_estop=on_estop,
            set_human_presence=on_human,
            parse_nl=on_nl_parse,
            approve_nl=on_nl_approve,
        )
        static_dir = _PKG_ROOT / 'usine40_hmi' / 'static'
        self.server = HmiHttpServer(
            host='127.0.0.1',
            port=0,
            state_store=self.store,
            callbacks=callbacks,
            static_dir=static_dir,
            mjpeg_fps=20.0,
        )
        self.server.start()
        self.base_url = f'http://127.0.0.1:{self.server.port}'

    def tearDown(self) -> None:
        self.server.stop()

    def _get(self, path: str) -> tuple[int, str, bytes]:
        with urlopen(f'{self.base_url}{path}', timeout=5.0) as resp:
            return resp.status, resp.headers.get('Content-Type', ''), resp.read()

    def _post(self, path: str, body: dict) -> tuple[int, dict]:
        req = Request(
            f'{self.base_url}{path}',
            data=json.dumps(body).encode('utf-8'),
            headers={'Content-Type': 'application/json'},
            method='POST',
        )
        with urlopen(req, timeout=5.0) as resp:
            return resp.status, json.loads(resp.read().decode('utf-8'))

    def test_static_dashboard_and_health_and_state(self) -> None:
        status, ctype, html = self._get('/')
        self.assertEqual(status, 200)
        self.assertIn('text/html', ctype)
        text = html.decode('utf-8')
        self.assertIn('Usine 4.0 Collaborative', text)
        self.assertIn('Synoptique Temps Réel', text)
        self.assertIn('PlanSys2', text)
        self.assertIn('tiagoInterBlocRoute', text)
        self.assertIn('carterGaucheWalls', text)
        self.assertIn('carterDroitWalls', text)
        self.assertIn('DZI1', text)
        self.assertIn('TIAGo', text)
        self.assertIn('scrollbar-color:', text)
        self.assertIn('toReversed()', text)
        self.assertNotIn('montracBridge', text)
        self.assertNotIn('PONT INTER-CELLULES', text)

        status, _, body = self._get('/api/health')
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(body)['status'], 'ok')

        status, _, body = self._get('/api/state')
        self.assertEqual(status, 200)
        state = json.loads(body)
        self.assertIn('kpi', state)
        self.assertIn('safety', state)
        self.assertIn('traceability', state)
        self.assertNotIn('bridge_pose', state)
        self.assertEqual(state['inter_bloc_link'], 'tiago')

        status, ctype, cfg_raw = self._get('/config.json')
        self.assertEqual(status, 200)
        self.assertIn('application/json', ctype)
        cfg = json.loads(cfg_raw.decode('utf-8'))
        self.assertEqual(cfg['rosbridgeUrl'], 'ws://localhost:9090')
        self.assertFalse(cfg['readOnly'])

    def test_camera_jpeg_and_mjpeg_endpoints(self) -> None:
        for cam in ('poste_a', 'poste_b'):
            status, ctype, raw = self._get(f'/api/camera/{cam}.jpg')
            self.assertEqual(status, 200)
            self.assertEqual(ctype, 'image/jpeg')
            self.assertTrue(raw.startswith(b'\xff\xd8'))

        status, ctype, raw = self._get('/api/camera/poste_a.mjpg?max_frames=2')
        self.assertEqual(status, 200)
        self.assertIn('multipart/x-mixed-replace', ctype)
        self.assertGreaterEqual(raw.count(b'--usine40frame'), 2)

    def test_all_post_control_endpoints(self) -> None:
        code, resp = self._post('/api/order', {
            'quantity': 2,
            'enable_qc': True,
            'enable_rework': True,
            'inject_defect_on_index': 2,
        })
        self.assertEqual(code, 200)
        self.assertTrue(resp['accepted'])

        code, resp = self._post('/api/pause', {'paused': True})
        self.assertEqual(code, 200)
        self.assertTrue(resp['paused'])

        code, resp = self._post('/api/reset', {})
        self.assertEqual(code, 200)
        self.assertTrue(resp['ok'])

        code, resp = self._post('/api/estop', {'active': True})
        self.assertEqual(code, 200)
        self.assertTrue(resp['estop_active'])

        code, resp = self._post('/api/human', {'present': True})
        self.assertEqual(code, 200)
        self.assertTrue(resp['present'])

        code, resp = self._post('/api/nl/parse', {
            'instruction': 'Assemble 2 pièces avec reprise Stäubli',
            'auto_confirm': False,
        })
        self.assertEqual(code, 200)
        self.assertEqual(resp['proposal']['proposal_id'], 'PROP-1')

        code, resp = self._post('/api/nl/approve', {'proposal_id': 'PROP-1', 'approve': True})
        self.assertEqual(code, 200)
        self.assertTrue(resp['accepted'])

        self.assertEqual(
            [name for name, _ in self.calls],
            ['order', 'pause', 'reset', 'estop', 'human', 'nl_parse', 'nl_approve'],
        )

    def test_malformed_json_returns_400(self) -> None:
        req = Request(
            f'{self.base_url}/api/order',
            data=b'{bad-json',
            headers={'Content-Type': 'application/json'},
            method='POST',
        )
        with self.assertRaises(HTTPError) as ctx:
            urlopen(req, timeout=5.0)
        self.assertEqual(ctx.exception.code, 400)


if __name__ == '__main__':
    unittest.main()
