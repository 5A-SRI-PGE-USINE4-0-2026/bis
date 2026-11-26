"""Offline unit tests for physics_robot_spawner TIAGo collision preservation, PAL gripper sync & ROS 2 bridges."""

from __future__ import annotations

import importlib.util
import os
import sys
import tempfile
from unittest.mock import MagicMock
import xml.etree.ElementTree as ET


def _load_spawner_module():
    # Provide lightweight stubs when running offline outside a sourced ROS 2 environment
    for mod_name in (
        'ament_index_python',
        'ament_index_python.packages',
        'launch',
        'launch.actions',
        'launch.launch_description_sources',
        'launch_ros',
        'launch_ros.actions',
    ):
        if mod_name not in sys.modules:
            sys.modules[mod_name] = MagicMock()

    spawner_path = os.path.abspath(
        os.path.join(os.path.dirname(__file__), '..', 'launch', 'physics_robot_spawner.py')
    )
    spec = importlib.util.spec_from_file_location('physics_robot_spawner_test_mod', spawner_path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


MINIMAL_TIAGO_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="tiago">
    <link name="base_link">
      <collision name="base_link_collision"><geometry><cylinder><radius>0.22</radius><length>0.20</length></cylinder></geometry></collision>
    </link>
    <link name="torso_fixed_link">
      <collision name="torso_fixed_link_collision"><geometry><mesh><uri>model://tiago/meshes/torso/torso_fix.stl</uri></mesh></geometry></collision>
    </link>
    <link name="torso_lift_link">
      <collision name="torso_lift_link_collision"><geometry><mesh><uri>model://tiago/meshes/torso/torso_lift_with_arm.stl</uri></mesh></geometry></collision>
    </link>
    <link name="arm_1_link"><collision name="arm_1_col"><geometry><box><size>0.1 0.1 0.1</size></box></geometry></collision></link>
    <link name="arm_2_link"><collision name="arm_2_col"><geometry><box><size>0.1 0.1 0.1</size></box></geometry></collision></link>
    <link name="arm_3_link"><collision name="arm_3_col"><geometry><box><size>0.1 0.1 0.1</size></box></geometry></collision></link>
    <link name="arm_4_link"><collision name="arm_4_col"><geometry><box><size>0.1 0.1 0.1</size></box></geometry></collision></link>
    <link name="arm_5_link"><collision name="arm_5_col"><geometry><box><size>0.1 0.1 0.1</size></box></geometry></collision></link>
    <link name="arm_6_link"><collision name="arm_6_col"><geometry><box><size>0.1 0.1 0.1</size></box></geometry></collision></link>
    <link name="arm_7_link"><collision name="arm_7_col"><geometry><cylinder><radius>0.02</radius><length>0.04</length></cylinder></geometry></collision></link>
    <link name="arm_tool_link"><collision name="arm_tool_col"><geometry><cylinder><radius>0.005</radius><length>0.005</length></cylinder></geometry></collision></link>
    <link name="head_1_link"><collision name="head_1_col"><geometry><box><size>0.1 0.1 0.1</size></box></geometry></collision></link>
    <link name="head_2_link"><collision name="head_2_col"><geometry><box><size>0.1 0.1 0.1</size></box></geometry></collision></link>
    <joint name="torso_lift_joint" type="prismatic"><parent>torso_fixed_link</parent><child>torso_lift_link</child><axis><xyz>0 0 1</xyz><limit><lower>0</lower><upper>0.35</upper></limit></axis></joint>
    <joint name="arm_1_joint" type="revolute"><parent>torso_lift_link</parent><child>arm_1_link</child><axis><xyz>0 0 1</xyz><limit><lower>0</lower><upper>2.74</upper></limit></axis></joint>
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <topic>cmd_vel</topic>
      <odom_topic>odom</odom_topic>
      <tf_topic>tf</tf_topic>
      <frame_id>odom</frame_id>
      <child_frame_id>base_footprint</child_frame_id>
    </plugin>
    <plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher">
      <joint_name>torso_lift_joint</joint_name>
      <joint_name>arm_1_joint</joint_name>
    </plugin>
    <plugin filename="mfja-smooth-joint-trajectory-controller-system" name="mfja::sim::systems::SmoothJointTrajectoryController">
      <joint_name>torso_lift_joint</joint_name>
      <initial_position>0.05</initial_position>
      <joint_name>arm_1_joint</joint_name>
      <initial_position>0.0</initial_position>
    </plugin>
  </model>
</sdf>
"""

MINIMAL_TIAGO_URDF = """<?xml version="1.0"?>
<robot name="tiago">
  <link name="base_link"/>
  <link name="arm_tool_link"/>
  <joint name="arm_tool_joint" type="fixed">
    <parent link="base_link"/>
    <child link="arm_tool_link"/>
  </joint>
</robot>
"""


def test_tiago_preserves_all_arm_torso_collisions_and_syncs_pal_gripper():
    spawner = _load_spawner_module()
    with tempfile.TemporaryDirectory() as tmp_share:
        tiago_dir = os.path.join(tmp_share, 'models', 'tiago')
        urdf_dir = os.path.join(tmp_share, 'urdf')
        os.makedirs(tiago_dir, exist_ok=True)
        os.makedirs(urdf_dir, exist_ok=True)
        with open(os.path.join(tiago_dir, 'model.sdf'), 'w', encoding='utf-8') as f:
            f.write(MINIMAL_TIAGO_SDF)
        with open(os.path.join(urdf_dir, 'tiago.urdf'), 'w', encoding='utf-8') as f:
            f.write(MINIMAL_TIAGO_URDF)

        sdf_out, urdf_out = spawner.materialize_physics_robot_assets(
            mfja_desc_share=tmp_share,
            robot_name='tiago1',
            model_name='tiago',
        )
        try:
            model = ET.parse(sdf_out).getroot().find('model')
            assert model is not None
            assert model.findtext('self_collide') == 'false'

            # Every torso, arm, head, and gripper link MUST preserve >= 1 collision with 0xffff bitmask
            required_collision_links = (
                'base_link',
                'torso_fixed_link',
                'torso_lift_link',
                'arm_1_link',
                'arm_2_link',
                'arm_3_link',
                'arm_4_link',
                'arm_5_link',
                'arm_6_link',
                'arm_7_link',
                'arm_tool_link',
                'head_1_link',
                'head_2_link',
                'gripper_left_finger_link',
                'gripper_right_finger_link',
            )
            for lname in required_collision_links:
                lnk = model.find(f"link[@name='{lname}']")
                assert lnk is not None, f'Missing link {lname}'
                cols = lnk.findall('collision')
                assert len(cols) >= 1, f'Link {lname} had collisions stripped!'
                for col in cols:
                    assert col.findtext('surface/contact/collide_bitmask') == '0xffff'

            # Verify DiffDrive velocity topic & physics JointTrajectoryController
            dd = [p for p in model.findall('plugin') if 'DiffDrive' in p.attrib.get('name', '')]
            assert len(dd) == 1
            assert dd[0].findtext('topic') == '/model/tiago1/cmd_vel'
            assert dd[0].findtext('odom_topic') == '/model/tiago1/odom'

            jtc = [
                p
                for p in model.findall('plugin')
                if p.attrib.get('name') == 'gz::sim::systems::JointTrajectoryController'
            ]
            assert len(jtc) == 1
            assert jtc[0].findtext('topic') == '/model/tiago1/joint_trajectory'

            # Verify URDF sync includes gripper_link + left/right finger links & joints
            uroot = ET.fromstring(urdf_out)
            assert uroot.find("link[@name='gripper_link']") is not None
            assert uroot.find("link[@name='gripper_left_finger_link']") is not None
            assert uroot.find("link[@name='gripper_right_finger_link']") is not None
            assert uroot.find("joint[@name='gripper_left_finger_joint']") is not None
            assert uroot.find("joint[@name='gripper_right_finger_joint']") is not None
        finally:
            if os.path.exists(sdf_out):
                os.remove(sdf_out)


def test_skip_models_omits_yaskawa_when_using_niel_ros2_control():
    spawner = _load_spawner_module()
    with tempfile.TemporaryDirectory() as tmp_dir:
        robot_cfg = os.path.join(tmp_dir, 'robots.yaml')
        with open(robot_cfg, 'w', encoding='utf-8') as f:
            f.write(
                """robots:
  - {name: kuka1, model: kuka_kr6r900sixx, x_pose: -10.6, y_pose: -6.0, z_pose: 1.0, yaw: 3.14, enabled: true}
  - {name: staubli1, model: staubli_tx2_60l, x_pose: -15.1, y_pose: -6.0, z_pose: 1.0, yaw: 1.57, enabled: true}
  - {name: yaskawa_hc10_1, model: yaskawa_hc10, x_pose: -15.1, y_pose: -3.0, z_pose: 0.62, yaw: 1.57, enabled: true}
  - {name: yaskawa_hc10dt_1, model: yaskawa_hc10dt, x_pose: -10.4, y_pose: -3.0, z_pose: 0.62, yaw: 1.57, enabled: true}
  - {name: tiago1, model: tiago_with_arm, x_pose: -12.8, y_pose: -1.2, z_pose: 0.0, yaw: -1.5708, enabled: true}
"""
            )
        from unittest.mock import patch

        called_models = []

        def _fake_materialize(mfja_desc_share, robot_name, model_name):
            called_models.append((robot_name, model_name))
            return ('/tmp/fake.sdf', '<robot name="fake"/>')

        with patch.object(spawner, 'materialize_physics_robot_assets', side_effect=_fake_materialize):
            spawner.build_physics_gazebo_and_robots_actions(
                world_file_path='/tmp/empty.world',
                world_entity_name='usine40_room315',
                robot_config_path=robot_cfg,
                mfja_desc_share='/tmp/mfja',
                control_share='/tmp/ctrl',
                merged_model_path='/tmp',
                merged_resource_path='/tmp',
                gz_partition='p',
                use_sim_time=False,
                enable_gui=False,
                start_paused=False,
                skip_models={'yaskawa_hc10', 'yaskawa_hc10dt'},
            )
        assert called_models == [
            ('kuka1', 'kuka_kr6r900sixx'),
            ('staubli1', 'staubli_tx2_60l'),
            ('tiago1', 'tiago'),
        ]

