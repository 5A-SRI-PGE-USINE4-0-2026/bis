#!/usr/bin/env python3
"""Unit tests validating usine40_description Gazebo Harmonic world, models, and robot configs."""

from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def _import_yaml():
    """Import PyYAML, falling back to system dist-packages inside isolated venvs."""
    try:
        import yaml  # type: ignore

        return yaml
    except ImportError:
        dist_packages = '/usr/lib/python3/dist-packages'
        if Path(dist_packages).is_dir() and dist_packages not in sys.path:
            sys.path.append(dist_packages)
        import yaml  # type: ignore

        return yaml


PKG_ROOT = Path(__file__).resolve().parents[1]
WORLD_PATH = PKG_ROOT / 'worlds' / 'usine40_room315.world'
MODELS_DIR = PKG_ROOT / 'models'
FULL_ROBOT_CONFIG = PKG_ROOT / 'config' / 'robots_usine40_room315.yaml'
MVP_ROBOT_CONFIG = PKG_ROOT / 'config' / 'robots_usine40_mvp.yaml'
PACKAGE_XML = PKG_ROOT / 'package.xml'


def _parse_pose(text: str) -> list[float]:
    values = [float(token) for token in text.strip().split()]
    assert len(values) == 6, f'Expected 6 pose components, got {values!r}'
    return values


def _assert_pose_close(actual: list[float], expected: tuple[float, ...], tol: float = 1e-4) -> None:
    assert len(actual) == 6
    for idx, (a, e) in enumerate(zip(actual, expected)):
        assert abs(a - e) <= tol, f'Pose index {idx}: {a} != {e} (tol={tol})'


def _get_world_root() -> ET.Element:
    root = ET.parse(WORLD_PATH).getroot()
    world = root.find('world')
    assert world is not None, 'Missing <world> root element'
    return world


def _models_by_name(world: ET.Element) -> dict[str, ET.Element]:
    return {
        model.get('name', '').strip(): model
        for model in world.findall('model')
    }


def _includes_by_name(world: ET.Element) -> dict[str, ET.Element]:
    result = {}
    for include in world.findall('include'):
        name = include.findtext('name', default='').strip()
        uri = include.findtext('uri', default='').strip()
        key = name or uri
        result[key] = include
    return result


def test_package_and_world_xml_well_formed():
    pkg_root = ET.parse(PACKAGE_XML).getroot()
    assert pkg_root.findtext('name', default='').strip() == 'usine40_description'

    world = _get_world_root()
    assert world.get('name') == 'usine40_room315'

    # Lightweight physics & Gazebo Harmonic system plugins preserved
    assert world.findtext('physics/max_step_size', default='').strip() == '0.005'
    assert world.findtext('physics/real_time_factor', default='').strip() == '1.0'

    plugins = {plugin.get('name') for plugin in world.findall('plugin')}
    assert {
        'gz::sim::systems::Physics',
        'gz::sim::systems::UserCommands',
        'gz::sim::systems::SceneBroadcaster',
        'gz::sim::systems::Sensors',
        'gz::sim::systems::Imu',
    } <= plugins

    sensors_plugin = next(
        plugin for plugin in world.findall('plugin')
        if plugin.get('name') == 'gz::sim::systems::Sensors'
    )
    assert sensors_plugin.findtext('render_engine', default='').strip() == 'ogre2'


def test_zero_duplicate_model_or_element_names_and_valid_poses():
    world = _get_world_root()

    seen_entities: list[str] = []
    for include in world.findall('include'):
        name = include.findtext('name', default='').strip()
        uri = include.findtext('uri', default='').strip()
        seen_entities.append(name or uri)
    for model in world.findall('model'):
        model_name = model.get('name', '').strip()
        assert model_name, 'Found <model> with empty name attribute'
        seen_entities.append(model_name)

        link_names = [link.get('name', '').strip() for link in model.findall('link')]
        assert len(link_names) == len(set(link_names)), (
            f'Duplicate link names in model {model_name}: {link_names}'
        )
        for link in model.findall('link'):
            visual_names = [v.get('name', '').strip() for v in link.findall('visual')]
            assert len(visual_names) == len(set(visual_names)), (
                f'Duplicate visual names in {model_name}/{link.get("name")}: {visual_names}'
            )
            collision_names = [c.get('name', '').strip() for c in link.findall('collision')]
            assert len(collision_names) == len(set(collision_names)), (
                f'Duplicate collision names in {model_name}/{link.get("name")}: {collision_names}'
            )

    duplicates = {name for name in seen_entities if seen_entities.count(name) > 1}
    assert not duplicates, f'Duplicate entity names found in world: {sorted(duplicates)}'

    for pose_el in world.findall('.//pose'):
        if pose_el.text and pose_el.text.strip():
            _parse_pose(pose_el.text)


def test_preserved_room315_fixtures_shuttles_and_clear_rails():
    world = _get_world_root()
    includes = _includes_by_name(world)

    expected_preserved = {
        'model://sun',
        'model://ground_plane',
        'room_315_1',
        'room315_kuka_table_1',
        'room315_staubli_table_1',
        'room315_yaskawa_table_1',
        'room315_yaskawa_table_2',
        'room315_carter_droit_1',
        'room315_carter_gauche_1',
        'cell_static_gauche_final_1',
        'room315_cell_static_droit_final_1',
        'room315_cell_path_left_1',
        'room315_cell_path_right_1',
        'room315_right_shuttle_1',
        'room315_right_shuttle_2',
        'room315_right_shuttle_3',
        'room315_right_shuttle_4',
        'room315_left_shuttle_1',
        'room315_left_shuttle_2',
        'room315_left_shuttle_3',
        'room315_left_shuttle_4',
        'static_droit_switch_1',
        'static_droit_switch_2',
        'static_gauche_switch_1',
        'static_gauche_switch_2',
        'A1_droit_switch',
        'A2_droit_switch',
        'A3_droit_switch',
        'A4_droit_switch',
        'A1_gauche_switch',
        'A2_gauche_switch',
        'A3_gauche_switch',
        'A4_gauche_switch',
        'room315_visual_observation_rig_1',
    }
    missing = expected_preserved - set(includes.keys())
    assert not missing, f'Missing preserved Room 315 entities: {sorted(missing)}'

    # Removable visual obstacle markers should not block rails by default
    assert 'room315_visual_right_obstacle_marker' not in includes
    assert 'room315_visual_left_obstacle_marker' not in includes


def test_stock_expedition_and_no_interbloc_conveyor():
    world = _get_world_root()
    models = _models_by_name(world)
    includes = _includes_by_name(world)

    stock = models['usine40_stock_table']
    assert stock.findtext('static', default='').strip().lower() == 'true'
    _assert_pose_close(_parse_pose(stock.findtext('pose', '')), (-9.00, -0.80, 0.0, 0.0, 0.0, 0.0))

    expedition = models['usine40_expedition_table']
    assert expedition.findtext('static', default='').strip().lower() == 'true'
    _assert_pose_close(
        _parse_pose(expedition.findtext('pose', '')),
        (-16.60, -0.80, 0.0, 0.0, 0.0, 0.0),
    )

    # Bloc A (Poste A) and Bloc B (Poste B) must NOT be linked by any Montrac bridge or conveyor;
    # TIAGo is the sole physical transporter connecting Bloc A and Bloc B.
    forbidden_interbloc_entities = {
        'usine40_montrac_bridge',
        'usine40_transfer_carriage',
        'montrac_bridge',
        'transfer_carriage',
    }
    assert forbidden_interbloc_entities.isdisjoint(models.keys()), (
        f'Forbidden inter-bloc A-B conveyor/bridge models remain: '
        f'{sorted(forbidden_interbloc_entities & set(models.keys()))}'
    )
    assert forbidden_interbloc_entities.isdisjoint(includes.keys()), (
        f'Forbidden inter-bloc A-B conveyor/bridge includes remain: '
        f'{sorted(forbidden_interbloc_entities & set(includes.keys()))}'
    )
    for entity_name in (*models.keys(), *includes.keys()):
        low = entity_name.lower()
        assert 'bridge' not in low and 'transfer_carriage' not in low, (
            f'Unexpected bridge/transfer entity in world: {entity_name}'
        )

    # Ensure no collidable box obstacle intersects TIAGo's north corridor spine
    # (X in [-16.90, -8.80], Y in [-1.85, -1.25]) or central collaborative A-B bay
    # (X in [-14.15, -11.45], Y in [-3.40, -1.55]).
    clear_zones = (
        ('north_corridor_spine', -16.90, -8.80, -1.85, -1.25),
        ('central_collab_bay_ab', -14.15, -11.45, -3.40, -1.55),
    )
    for model_name, model in models.items():
        mpose = _parse_pose(model.findtext('pose', '0 0 0 0 0 0'))
        if mpose[2] < -1.0:
            continue
        for col in model.findall('.//collision'):
            bm = col.findtext('surface/contact/collide_bitmask', '').strip().lower()
            if bm == '0x0000':
                continue
            box_size_txt = col.findtext('geometry/box/size', '').strip()
            if not box_size_txt:
                continue
            cpose = _parse_pose(col.findtext('pose', '0 0 0 0 0 0'))
            sx, sy, _sz = (float(v) for v in box_size_txt.split())
            yaw = mpose[5] + cpose[5]
            eff_sx = abs(sx * abs(round(1.0 if abs(yaw) < 0.5 else 0.0))) or sx
            if abs(abs(yaw) - 1.5708) < 0.2:
                eff_sx, eff_sy = sy, sx
            else:
                eff_sx, eff_sy = sx, sy
            cx = mpose[0] + cpose[0]
            cy = mpose[1] + cpose[1]
            xmin, xmax = cx - 0.5 * eff_sx, cx + 0.5 * eff_sx
            ymin, ymax = cy - 0.5 * eff_sy, cy + 0.5 * eff_sy
            for zlabel, zxmin, zxmax, zymin, zymax in clear_zones:
                overlaps = (xmin < zxmax and xmax > zxmin) and (ymin < zymax and ymax > zymin)
                assert not overlaps, (
                    f'Collision {model_name}/{col.get("name")} [{xmin:.2f}..{xmax:.2f}, '
                    f'{ymin:.2f}..{ymax:.2f}] obstructs {zlabel}'
                )


def test_zed2_poste_a_and_b_rgbd_cameras():
    world = _get_world_root()
    models = _models_by_name(world)

    expected_cameras = {
        'usine40_zed2_poste_a': (
            'zed2_poste_a',
            '/usine40/zed2_poste_a',
            'zed2_poste_a_optical_frame',
            (-10.65, -2.95, 1.75, 0.0, 1.5708, 0.0),
        ),
        'usine40_zed2_poste_b': (
            'zed2_poste_b',
            '/usine40/zed2_poste_b',
            'zed2_poste_b_optical_frame',
            (-14.85, -2.95, 1.75, 0.0, 1.5708, 0.0),
        ),
    }

    for model_name, (sensor_name, topic, frame_id, expected_pose) in expected_cameras.items():
        model = models[model_name]
        assert model.findtext('static', default='').strip().lower() == 'true'
        _assert_pose_close(_parse_pose(model.findtext('pose', '')), expected_pose)

        sensor = model.find('.//sensor')
        assert sensor is not None, f'Missing <sensor> in {model_name}'
        assert sensor.get('name') == sensor_name
        assert sensor.get('type') == 'rgbd_camera'
        assert sensor.findtext('topic', default='').strip() == topic
        assert sensor.findtext('always_on', default='').strip().lower() == 'true'
        assert sensor.findtext('visualize', default='').strip().lower() == 'false'
        assert float(sensor.findtext('update_rate', default='0')) == 10.0
        assert abs(float(sensor.findtext('camera/horizontal_fov', default='0')) - 1.05) < 1e-4
        assert int(sensor.findtext('camera/image/width', default='0')) == 640
        assert int(sensor.findtext('camera/image/height', default='0')) == 480
        assert abs(float(sensor.findtext('camera/clip/near', default='0')) - 0.1) < 1e-4
        assert abs(float(sensor.findtext('camera/clip/far', default='0')) - 4.0) < 1e-4
        assert sensor.findtext('camera/optical_frame_id', default='').strip() == frame_id


def test_analytical_table_slabs_no_ghost_workpieces_human_operator_and_floor_markings():
    world = _get_world_root()
    models = _models_by_name(world)

    # Zero hidden pre-spawned ghost workpiece models at boot; WorkpieceTwinManagerNode spawns
    # dynamic rigid bodies directly onto the Stock table via SpawnEntity.
    for ghost_part in (
        'usine40_part_raw',
        'usine40_part_op1_ok',
        'usine40_part_ok',
        'usine40_part_defect',
    ):
        assert ghost_part not in models, f'Ghost pre-spawned part {ghost_part} must not exist in world'

    # Analytical DART table collision surfaces with exact calibrated top Z heights & friction
    expected_table_tops = {
        'usine40_stock_table': 0.7200,
        'usine40_expedition_table': 0.7200,
        'usine40_yaskawa_table_1_slab': 0.6324,
        'usine40_yaskawa_table_2_slab': 0.6324,
        'usine40_staubli_table_1_slab': 1.0025,
    }
    for table_name, expected_top_z in expected_table_tops.items():
        assert table_name in models, f'Missing analytical table collision model {table_name}'
        t_model = models[table_name]
        assert t_model.findtext('static', default='').strip().lower() == 'true'
        mpose = _parse_pose(t_model.findtext('pose', '0 0 0 0 0 0'))
        col = t_model.find('.//collision')
        assert col is not None, f'Missing <collision> in {table_name}'
        cpose = _parse_pose(col.findtext('pose', '0 0 0 0 0 0'))
        size_vals = [float(v) for v in col.findtext('geometry/box/size', '').split()]
        assert len(size_vals) == 3
        top_z = mpose[2] + cpose[2] + 0.5 * size_vals[2]
        assert abs(top_z - expected_top_z) < 1e-4, (
            f'{table_name} top Z={top_z:.4f} != expected {expected_top_z:.4f}'
        )
        assert col.findtext('surface/contact/collide_bitmask', '').strip().lower() == '0xffff'
        assert float(col.findtext('surface/friction/ode/mu', '0')) >= 1.2

    # Analytical carter safety walls & Room 315 perimeter walls (0xffff impenetrability)
    expected_wall_models = {
        'usine40_carter_gauche_walls': {
            'cg_north_wall',
            'cg_ne_wall',
            'cg_mid_jog_wall',
            'cg_east_wall',
            'cg_se_wall',
            'cg_south_wall',
        },
        'usine40_carter_droit_walls': {
            'cd_north_wall',
            'cd_nw_wall',
            'cd_mid_jog_wall',
            'cd_west_wall',
            'cd_sw_wall',
            'cd_south_wall',
        },
        'usine40_room315_perimeter_walls': {
            'room315_west_wall',
            'room315_north_wall',
            'room315_south_wall',
            'room315_east_south_wall',
            'room315_east_north_wall',
        },
    }
    for wmodel_name, expected_cols in expected_wall_models.items():
        assert wmodel_name in models, f'Missing wall collision model {wmodel_name}'
        wm = models[wmodel_name]
        assert wm.findtext('static', default='').strip().lower() == 'true'
        cols = {c.get('name'): c for c in wm.findall('.//collision')}
        assert set(cols.keys()) == expected_cols
        for cname, col in cols.items():
            assert col.findtext('surface/contact/collide_bitmask', '').strip().lower() == '0xffff', (
                f'{wmodel_name}/{cname} must have collide_bitmask=0xffff'
            )

    # Human operator mannequin
    operator = models['usine40_human_operator']
    assert operator.findtext('static', default='').strip().lower() == 'false'
    assert operator.findtext('.//link/gravity', default='').strip().lower() == 'false'
    assert operator.findtext('.//link/kinematic', default='').strip().lower() == 'true'
    _assert_pose_close(
        _parse_pose(operator.findtext('pose', '')),
        (-12.80, 2.00, 0.0, 0.0, 0.0, 0.0),
    )
    op_bitmasks = [
        el.text.strip()
        for el in operator.findall('.//collision/surface/contact/collide_bitmask')
        if el.text
    ]
    assert op_bitmasks == ['0x0000']
    op_visuals = {v.get('name') for v in operator.findall('.//visual')}
    assert {'operator_torso_vest', 'operator_head', 'operator_safety_ring_0'} <= op_visuals

    # Floor collaborative safety markings
    markings = models['usine40_floor_markings']
    assert markings.findtext('static', default='').strip().lower() == 'true'
    assert markings.findall('.//collision') == []
    marking_visuals = markings.findall('.//visual')
    assert len(marking_visuals) >= 16
    for visual in marking_visuals:
        pose = _parse_pose(visual.findtext('pose', ''))
        assert abs(pose[2] - 0.004) < 1e-5, f'Floor marking {visual.get("name")} must sit at z=0.004'


def test_standalone_dynamic_workpiece_and_shuttle_pocket_models_valid():
    expected_workpieces = {
        'usine40_part_raw',
        'usine40_part_op1_ok',
        'usine40_part_ok',
        'usine40_part_defect',
    }
    for model_name in expected_workpieces:
        model_dir = MODELS_DIR / model_name
        cfg = ET.parse(model_dir / 'model.config').getroot()
        assert cfg.findtext('name', default='').strip() == model_name

        sdf = ET.parse(model_dir / 'model.sdf').getroot()
        model = sdf.find('model')
        assert model is not None and model.get('name') == model_name
        assert model.findtext('static', default='').strip().lower() == 'false'
        assert model.findtext('.//link/kinematic', default='').strip().lower() == 'false'
        assert model.findtext('.//link/gravity', default='').strip().lower() == 'true'
        assert abs(float(model.findtext('.//link/inertial/mass', '0')) - 0.12) < 1e-5

        cols = {c.get('name'): c for c in model.findall('.//collision')}
        assert {'base_col', 'neck_col', 'cap_col'} == set(cols.keys())
        for cname, col in cols.items():
            assert col.findtext('surface/contact/collide_bitmask', '').strip().lower() == '0xffff', (
                f'{model_name}/{cname} must have collide_bitmask=0xffff'
            )
            assert abs(float(col.findtext('surface/friction/ode/mu', '0')) - 2.5) < 1e-4

        pose_pub = model.find('plugin[@name="gz::sim::systems::PosePublisher"]')
        assert pose_pub is not None, f'Missing PosePublisher plugin on {model_name}'
        assert pose_pub.findtext('publish_model_pose', '').strip().lower() == 'true'
        assert int(pose_pub.findtext('update_frequency', '0')) == 30

    # Montrac shuttle carrier pocket overrides (R1 & L1)
    for shuttle_name in ('room315_shuttle_R1', 'room315_shuttle_L1'):
        shuttle_dir = MODELS_DIR / shuttle_name
        cfg = ET.parse(shuttle_dir / 'model.config').getroot()
        assert cfg.findtext('name', default='').strip() == shuttle_name

        sdf = ET.parse(shuttle_dir / 'model.sdf').getroot()
        model = sdf.find('model')
        assert model is not None and model.get('name') == shuttle_name
        cols = {c.get('name'): c for c in model.findall('.//collision')}
        pocket_cols = {
            'pocket_floor_collision',
            'pocket_wall_px_collision',
            'pocket_wall_nx_collision',
            'pocket_wall_py_collision',
            'pocket_wall_ny_collision',
        }
        assert pocket_cols <= set(cols.keys())
        floor_pose = _parse_pose(cols['pocket_floor_collision'].findtext('pose', ''))
        floor_size = [
            float(v) for v in cols['pocket_floor_collision'].findtext('geometry/box/size', '').split()
        ]
        assert abs((floor_pose[2] + 0.5 * floor_size[2]) - 0.0800) < 1e-4
        for pc_name in pocket_cols:
            pc = cols[pc_name]
            assert pc.findtext('surface/contact/collide_bitmask', '').strip().lower() == '0xffff'
            assert abs(float(pc.findtext('surface/friction/ode/mu', '0')) - 1.8) < 1e-4


def test_robot_yaml_configs_schema_and_poses():
    yaml = _import_yaml()

    full_cfg = yaml.safe_load(FULL_ROBOT_CONFIG.read_text(encoding='utf-8'))
    mvp_cfg = yaml.safe_load(MVP_ROBOT_CONFIG.read_text(encoding='utf-8'))

    for cfg_label, cfg in (('full', full_cfg), ('mvp', mvp_cfg)):
        assert isinstance(cfg, dict) and isinstance(cfg.get('robots'), list)
        names = [r['name'] for r in cfg['robots']]
        assert len(names) == len(set(names)), f'Duplicate robot names in {cfg_label} config'
        for robot in cfg['robots']:
            for field in ('name', 'model', 'x_pose', 'y_pose', 'z_pose', 'yaw', 'enabled'):
                assert field in robot, f'Missing field {field!r} in {cfg_label}/{robot}'
            assert isinstance(robot['enabled'], bool)

    full_by_name = {r['name']: r for r in full_cfg['robots']}
    assert set(full_by_name.keys()) == {
        'kuka1',
        'staubli1',
        'yaskawa_hc10_1',
        'yaskawa_hc10dt_1',
        'tiago1',
    }
    assert all(r['enabled'] is True for r in full_by_name.values())

    expected_poses = {
        'kuka1': ('kuka_kr6r900sixx', -10.6366, -6.0, 1.0, 3.14),
        'staubli1': ('staubli_tx2_60l', -15.1622, -6.0, 1.0, 1.57),
        'yaskawa_hc10_1': ('yaskawa_hc10', -15.1622, -3.0, 0.62, 1.57),
        'yaskawa_hc10dt_1': ('yaskawa_hc10dt', -10.4366, -3.0, 0.62, 1.57),
        'tiago1': ('tiago_with_arm', -12.80, -1.20, 0.0, -1.5708),
    }
    for name, (model, x, y, z, yaw) in expected_poses.items():
        robot = full_by_name[name]
        assert robot['model'] == model
        assert abs(float(robot['x_pose']) - x) < 1e-4
        assert abs(float(robot['y_pose']) - y) < 1e-4
        assert abs(float(robot['z_pose']) - z) < 1e-4
        assert abs(float(robot['yaw']) - yaw) < 1e-4

    # TIAGo must be inside Room 315 interior floor bounds X in [-17.92, -7.52], Y in [-7.41, +2.45]
    tiago = full_by_name['tiago1']
    assert -17.92 < float(tiago['x_pose']) < -7.52
    assert -7.41 < float(tiago['y_pose']) < 2.45

    # MVP subset enables only yaskawa_hc10dt_1 and tiago1
    mvp_enabled = {r['name'] for r in mvp_cfg['robots'] if r['enabled']}
    assert mvp_enabled == {'yaskawa_hc10dt_1', 'tiago1'}
