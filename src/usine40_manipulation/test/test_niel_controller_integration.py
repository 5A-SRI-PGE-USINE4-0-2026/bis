"""Offline verification tests for Niel's unmodified mfja_yaskawa ros2_control integration."""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import importlib.util
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

from usine40_manipulation.niel_yaskawa_adapter import (
    NIEL_ARM_PROFILES,
    NIEL_GRIPPER_REQUESTS,
    NIEL_YASKAWA_JOINTS,
    extract_gripper_states,
    fk_niel_yaskawa_tool0,
    gripper_command_vector,
    is_gripper_flag_set,
    niel_to_scenario_joints,
    scenario_to_niel_joints,
)
from usine40_manipulation.trajectory_utils import load_station_trajectories


REPO_ROOT = Path(__file__).resolve().parents[3]
PGE_YASKAWA_DIR = REPO_ROOT / 'src' / 'PGE' / 'yaskawa'
TRAJECTORIES_YAML = REPO_ROOT / 'src' / 'usine40_manipulation' / 'config' / 'station_trajectories.yaml'
EEF_BRIDGE_PY = REPO_ROOT / 'src' / 'usine40_bringup' / 'launch' / 'niel_yaskawa_eef_bridge.py'


UPSTREAM_NIEL_SHA256 = {
    'mfja_yaskawa_bringup/config/yaskawa_controllers.yaml': 'c487d43605e2702691d1e0a35d0865d285c077676ee52d5fde20c0c41766ade9',
    'mfja_yaskawa_gz_hardware/src/yaskawa_gazebo_system.cpp': 'e4dd5b45618e10d6716a4a4a3d4c7aa4126c57e421de3a47ec9df98ea37665fa',
    'mfja_yaskawa_gz_hardware/include/mfja_yaskawa_gz_hardware/yaskawa_gazebo_system.hpp': '47c5799c95fff97f1ca89fe0bf7a176bdd1a0cfed43daa4430d0c6dc4ab3a71a',
    'mfja_yaskawa_gz_hardware/include/mfja_yaskawa_gz_hardware/velocity_command.hpp': 'bcea9fa6e9e2c7d240611321e882bb727b1f49ee54e73b29439bcfc657166e89',
    'mfja_yaskawa_motoros2_sim/mfja_yaskawa_motoros2_sim/motoros2_sim_node.py': '536d2959d1663cfd24cc5985b2c34566d6931dd28095e9dcdc826c38a494eac8',
    'mfja_yaskawa_gazebo/launch/yaskawa_gazebo.launch.py': 'ff630d7b23b618c87fb932bedb87b54a6b7a73123950e2a65a6f6cfc0268257c',
    'mfja_yaskawa_gazebo/launch/yaskawa_spawn.launch.py': 'f2449db960562a450a36bc0de216b67d7e126ccf9d78796d5ec85899a0843a8f',
    'mfja_yaskawa_gazebo/config/yaskawa_cell.yaml': 'a4ca45ec9a8516b61fe67f03add8e843e4a429a0e3562083c34a49bc9110f1a2',
    'mfja_yaskawa_description/robots/hc10_robot.urdf.xacro': '935146ff4bb14093e1d768f0db769bfc7e0fc0d98a38e02ac020fabc300da4e0',
    'mfja_yaskawa_description/robots/hc10dt_robot.urdf.xacro': '430a5536a5182c6c3b8c94bb94b0024028490069988862750ed128f773e30c58',
    'mfja_yaskawa_bringup/launch/yaskawa_real.launch.py': 'b6164c27b57e36eb32069c25dcce67f59f629aec994afa50804d0ab9d83cecf0',
    'mfja_yaskawa_bringup/launch/yaskawa_mock.launch.py': '5b34d8ff3f0596bcd3d969ad5f0854d665b19f6d0b0891d8e57d6bfe2618acaa',
    'mfja_yaskawa_bringup/scripts/move_joint.py': 'bcf1c9949e1aa8f97a39a02b71658f374dd63d7c4f54ab97cdf42556a2738873',
    'mfja_yaskawa_bringup/scripts/gripper.py': '72453cad1841cc1450fdcc9bdbaf17ee7c5d6b325a5748bc42a32474f0823a6b',
}


def _matmul4(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [
        [sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
        for i in range(4)
    ]


def _rot_axis(axis: tuple[float, float, float], theta: float) -> list[list[float]]:
    x, y, z = axis
    c, s = math.cos(theta), math.sin(theta)
    t = 1.0 - c
    return [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0.0],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0.0],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _trans(x: float, y: float, z: float) -> list[list[float]]:
    return [
        [1.0, 0.0, 0.0, x],
        [0.0, 1.0, 0.0, y],
        [0.0, 0.0, 1.0, z],
        [0.0, 0.0, 0.0, 1.0],
    ]


def _fk_ali_tcp(
    base_xyzyaw: tuple[float, float, float, float],
    q: tuple[float, ...],
    tool_z: float,
) -> tuple[float, float, float]:
    bx, by, bz, byaw = base_xyzyaw
    t = _matmul4(_trans(bx, by, bz), _rot_axis((0.0, 0.0, 1.0), byaw))
    t = _matmul4(t, _matmul4(_trans(0.0, 0.0, 0.275), _rot_axis((0.0, 0.0, 1.0), q[0])))
    t = _matmul4(t, _rot_axis((0.0, 1.0, 0.0), q[1]))
    t = _matmul4(t, _matmul4(_trans(0.0, 0.0, 0.700), _rot_axis((0.0, -1.0, 0.0), q[2])))
    t = _matmul4(t, _matmul4(_trans(0.0, 0.0, -0.500), _rot_axis((0.0, 0.0, 1.0), q[3])))
    t = _matmul4(t, _matmul4(_trans(0.0, 0.162, 0.0), _rot_axis((0.0, -1.0, 0.0), q[4])))
    t = _matmul4(t, _rot_axis((0.0, 0.0, 1.0), q[5]))
    t = _matmul4(t, _matmul4(_trans(0.0, 0.0, -tool_z), _rot_axis((1.0, 0.0, 0.0), math.pi)))
    return (t[0][3], t[1][3], t[2][3])


class TestNielControllerIntegrityAndKinematics:
    def test_niel_controller_files_byte_for_byte_unmodified(self) -> None:
        assert PGE_YASKAWA_DIR.is_dir(), f'Missing vendored PGE yaskawa directory at {PGE_YASKAWA_DIR}'
        for rel_path, expected_sha in UPSTREAM_NIEL_SHA256.items():
            fpath = PGE_YASKAWA_DIR / rel_path
            assert fpath.is_file(), f'Missing unmodified Niel file: {fpath}'
            actual_sha = hashlib.sha256(fpath.read_bytes()).hexdigest()
            assert actual_sha == expected_sha, (
                f'Unmodified constraint violated on src/PGE/yaskawa/{rel_path}: '
                f'expected SHA-256 {expected_sha}, got {actual_sha}'
            )

    def test_all_scenario_waypoints_match_niel_urdf_fk_exact(self) -> None:
        stations = load_station_trajectories(TRAJECTORIES_YAML)

        for sid, total_tool_z in (('poste_a', 0.170 + 0.1515), ('poste_b', 0.130 + 0.1182)):
            profile = NIEL_ARM_PROFILES[sid]
            for wp_name, q_scen in stations[sid].waypoints.items():
                q_niel = scenario_to_niel_joints(sid, q_scen)
                assert niel_to_scenario_joints(sid, q_niel) == pytest.approx(q_scen, abs=1e-12)

                for jval, (lo, hi) in zip(q_niel, profile.joint_limits, strict=True):
                    assert lo + 0.03 < jval < hi - 0.03, (
                        f'{sid}.{wp_name} mapped Niel joint {jval} close to limits [{lo}, {hi}]'
                    )

                # Compute TCP by walking +tcp_offset_m along tool0 +Z from fk_niel_yaskawa_tool0
                tx, ty, tz, r, p, yw = fk_niel_yaskawa_tool0(
                    profile.model, profile.base_pose, q_niel
                )
                cr, sr = math.cos(r), math.sin(r)
                cp, sp = math.cos(p), math.sin(p)
                cy, sy = math.cos(yw), math.sin(yw)
                z_axis_x = cy * sp * cr + sy * sr
                z_axis_y = sy * sp * cr - cy * sr
                z_axis_z = cp * cr
                tcp_niel = (
                    tx + profile.tcp_offset_m * z_axis_x,
                    ty + profile.tcp_offset_m * z_axis_y,
                    tz + profile.tcp_offset_m * z_axis_z,
                )
                tcp_ali = _fk_ali_tcp(profile.base_pose, q_scen, total_tool_z)
                err = math.dist(tcp_niel, tcp_ali)
                assert err < 1e-11, f'{sid}.{wp_name} FK mismatch {err:.3e} m'

    def test_gripper_pulse_and_dynamic_state_helpers(self) -> None:
        assert NIEL_YASKAWA_JOINTS == ('joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6')
        assert NIEL_GRIPPER_REQUESTS == ('init', 'open', 'close')
        assert gripper_command_vector(None) == [0.0, 0.0, 0.0]
        assert gripper_command_vector('init') == [1.0, 0.0, 0.0]
        assert gripper_command_vector('open') == [0.0, 1.0, 0.0]
        assert gripper_command_vector('close') == [0.0, 0.0, 1.0]

        @dataclass
        class _IV:
            interface_names: list[str]
            values: list[float]

        assert extract_gripper_states(['other'], [_IV(['open'], [1.0])]) is None
        parsed = extract_gripper_states(
            ['joint_1', 'gripper'],
            [_IV(['position'], [0.0]), _IV(['init', 'open', 'close'], [0.0, 1.0, 0.0])],
        )
        assert parsed == {'init': 0.0, 'open': 1.0, 'close': 0.0}
        assert is_gripper_flag_set(parsed, 'open') is True
        assert is_gripper_flag_set(parsed, 'close') is False

    def test_standalone_dart_gripper_sdf_generation(self) -> None:
        for mod_name in ('launch', 'launch.actions', 'launch.event_handlers', 'launch_ros', 'launch_ros.actions'):
            if mod_name not in sys.modules:
                from unittest.mock import MagicMock

                sys.modules[mod_name] = MagicMock()
        spec = importlib.util.spec_from_file_location('niel_eef_bridge_test', str(EEF_BRIDGE_PY))
        assert spec is not None and spec.loader is not None
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)

        for model_name, offset, axis in (
            ('usine40_yaskawa_left_gripper', 0.1515, 'y'),
            ('usine40_yaskawa_right_gripper', 0.1182, 'x'),
        ):
            xml_text = mod.build_niel_gripper_sdf(
                model_name=model_name,
                tcp_offset_m=offset,
                base_pose=(-10.4366, -3.0, 0.62, 1.57),
                jaw_axis=axis,
            )
            root = ET.fromstring(xml_text)
            model = root.find('model')
            assert model is not None and model.get('name') == model_name
            joints = {j.get('name'): j for j in model.findall('joint')}
            assert {'world_fix', 'jx', 'jy', 'jz', 'jyaw', 'jpitch', 'jroll', 'jaw_left_joint', 'jaw_right_joint'} == set(joints.keys())

            noop_col = model.find(".//collision[@name='eef_body_noop_col']")
            assert noop_col is not None
            assert noop_col.findtext('surface/contact/collide_bitmask') == '0x0000'

            for jname in ('jaw_left', 'jaw_right'):
                col = model.find(f".//collision[@name='{jname}_pad_col']")
                assert col is not None
                assert col.findtext('surface/contact/collide_bitmask') == '0xffff'
                assert float(col.findtext('surface/friction/ode/mu', '0')) == pytest.approx(3.5)
                jnt = joints[f'{jname}_joint']
                pose_vals = [float(v) for v in jnt.findtext('pose', '').split()]
                assert pose_vals[2] == pytest.approx(offset)

    def test_niel_gripper_sdf_acyclic_roll_offset_and_twin_joints(self) -> None:
        for mod_name in ('launch', 'launch.actions', 'launch.event_handlers', 'launch_ros', 'launch_ros.actions'):
            if mod_name not in sys.modules:
                from unittest.mock import MagicMock

                sys.modules[mod_name] = MagicMock()
        spec = importlib.util.spec_from_file_location('niel_eef_bridge_test', str(EEF_BRIDGE_PY))
        assert spec is not None and spec.loader is not None
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)

        for model_name, offset, axis, roll_off in (
            ('usine40_yaskawa_left_gripper', 0.1515, 'y', 0.0),
            ('usine40_yaskawa_right_gripper', 0.1182, 'x', math.pi),
        ):
            xml_text = mod.build_niel_gripper_sdf(
                model_name=model_name,
                tcp_offset_m=offset,
                base_pose=(-10.4366, -3.0, 0.62, 1.57),
                jaw_axis=axis,
                roll_offset_rad=roll_off,
            )
            assert 'relative_to="jroll"' not in xml_text
            root = ET.fromstring(xml_text)
            model = root.find('model')
            assert model is not None

            body_pose = model.find("link[@name='gripper_body']/pose")
            assert body_pose is not None
            assert body_pose.get('relative_to') == 'rot_y'
            body_pose_vals = [float(v) for v in (body_pose.text or '').split()]
            assert body_pose_vals == pytest.approx([0.0, 0.0, 0.0, roll_off, 0.0, 0.0])

            jroll_pose = model.find("joint[@name='jroll']/pose")
            assert jroll_pose is not None
            assert jroll_pose.get('relative_to') == 'rot_y'

            ixx_val = float(model.findtext("link[@name='gripper_body']/inertial/inertia/ixx", '0'))
            assert ixx_val >= 0.10

        sup_dir = str(REPO_ROOT / 'src' / 'usine40_supervision')
        if sup_dir not in sys.path:
            sys.path.insert(0, sup_dir)
        from usine40_supervision.workpiece_twin_logic import NIEL_YASKAWA_JOINT_NAMES, WorkpieceTwinEngine

        engine = WorkpieceTwinEngine()
        assert engine.update_poste_a_joints(
            NIEL_YASKAWA_JOINT_NAMES, [0.1, 0.2, 0.0, 0.0, -1.57, 0.0]
        )
        assert engine.poste_a_joints is not None
        assert engine.poste_a_joints[2] == pytest.approx(0.5 * math.pi)

        assert engine.update_poste_b_joints(
            NIEL_YASKAWA_JOINT_NAMES, [0.1, 0.2, 1.57, 0.0, -1.57, 0.0]
        )
        assert engine.poste_b_joints is not None
        assert engine.poste_b_joints[2] == pytest.approx(1.57)
