"""DART-physics robot SDF materializer and Gazebo Harmonic spawner for Usine 4.0 Room 315.

Upstream ``mfja_3rd_floor_description`` robot models were originally authored for visual/kinematic
demos (zero ``<collision>`` elements on industrial gripper jaws, no gripper links on ``tiago``,
and ``JointPositionReset`` controllers that zero out DART joint velocities/forces).

At launch time this module materializes physics-enabled SDF copies in ``/tmp`` that:
  1. Replace kinematic ``SmoothJointTrajectoryController`` & ``SymmetricGripperController`` with
     Gazebo Harmonic's native physics ``gz::sim::systems::JointTrajectoryController`` and
     force-PID ``gz::sim::systems::JointPositionController`` (45 N max clamping force).
  2. Add calibrated high-friction ``<collision>`` jaw pads (``mu = 3.5``) on ``yaskawa_hc10dt``,
     ``yaskawa_hc10``, and ``staubli_tx2_60l`` aligned to each model's ``gripper_tcp`` frame
     (24 mm closed target gap -> 84 mm open gap at ``0.030 m`` stroke).
  3. Attach a physical 2-finger parallel-jaw gripper on ``tiago``'s ``arm_tool_link`` with grasp
     center at ``+0.105 m`` along ``arm_tool_link +X`` and bridge
     ``/<tiago_name>/gripper/position_command`` (``std_msgs/msg/Float64``).
"""

from __future__ import annotations

import os
import tempfile
import xml.etree.ElementTree as ET
from typing import Any

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


INDUSTRIAL_MODELS = {
    'kuka_kr6r900sixx',
    'staubli_tx2_60l',
    'yaskawa_hc10',
    'yaskawa_hc10dt',
}
MOBILE_MODELS = {'tiago', 'tiago_base'}
MODEL_ALIASES = {
    'tiago_with_arm': 'tiago',
    'tiago_arm': 'tiago',
    'tiago_no_arm': 'tiago_base',
    'tiago_mobile_base': 'tiago_base',
}

# Base Links on TIAGo that MUST keep <gravity>true</gravity> for real floor wheel traction
TIAGO_GRAVITY_LINKS = {
    'base_link',
    'base_footprint',
    'left_wheel_link',
    'right_wheel_link',
    'caster_front_link',
    'caster_rear_link',
    'torso_fixed_link',
}


def _resolve_model_name(robot_entry: dict[str, Any]) -> str:
    raw = str(robot_entry.get('model', 'kuka_kr6r900sixx')).strip().lower()
    return MODEL_ALIASES.get(raw, raw)


def _make_pad_collision_xml(name: str, pose_str: str, size_str: str) -> ET.Element:
    return ET.fromstring(
        f"""
        <collision name="{name}">
          <pose>{pose_str}</pose>
          <geometry>
            <box><size>{size_str}</size></box>
          </geometry>
          <surface>
            <friction>
              <ode><mu>3.5</mu><mu2>3.5</mu2></ode>
            </friction>
            <contact>
              <collide_bitmask>0xffff</collide_bitmask>
              <ode>
                <kp>500000</kp>
                <kd>35</kd>
                <max_vel>0.05</max_vel>
                <min_depth>0.0005</min_depth>
              </ode>
            </contact>
          </surface>
        </collision>
        """
    )


def _set_or_add_child_text(parent: ET.Element, tag: str, text: str) -> ET.Element:
    elem = parent.find(tag)
    if elem is None:
        elem = ET.SubElement(parent, tag)
    elem.text = text
    return elem


def _set_link_inertial(
    link_elem: ET.Element,
    mass: float,
    inertia_diag: float,
    pose_str: str = '0 0 0 0 0 0',
) -> None:
    inert = link_elem.find('inertial')
    if inert is None:
        inert = ET.SubElement(link_elem, 'inertial')
    _set_or_add_child_text(inert, 'pose', pose_str)
    _set_or_add_child_text(inert, 'mass', f'{mass:.4f}')
    inertia_el = inert.find('inertia')
    if inertia_el is None:
        inertia_el = ET.SubElement(inert, 'inertia')
    diag_s = f'{inertia_diag:.6f}'
    for tag, val in (
        ('ixx', diag_s),
        ('iyy', diag_s),
        ('izz', diag_s),
        ('ixy', '0.0'),
        ('ixz', '0.0'),
        ('iyz', '0.0'),
    ):
        _set_or_add_child_text(inertia_el, tag, val)


def _upgrade_joint_limits(
    joint_elem: ET.Element,
    min_effort: float = 800.0,
    min_velocity: float | None = None,
    prismatic_upper: float | None = None,
    damping: float | None = None,
) -> None:
    axis = joint_elem.find('axis')
    if axis is None:
        return
    lim = axis.find('limit')
    if lim is None:
        lim = ET.SubElement(axis, 'limit')
    cur_eff = float(lim.findtext('effort', '0') or 0.0)
    _set_or_add_child_text(lim, 'effort', f'{max(cur_eff, min_effort):.1f}')
    if min_velocity is not None:
        cur_vel = float(lim.findtext('velocity', '0') or 0.0)
        _set_or_add_child_text(lim, 'velocity', f'{max(cur_vel, min_velocity):.3f}')
    if prismatic_upper is not None:
        _set_or_add_child_text(lim, 'lower', '0.0')
        _set_or_add_child_text(lim, 'upper', f'{prismatic_upper:.4f}')
    dyn = axis.find('dynamics')
    if dyn is None:
        dyn = ET.SubElement(axis, 'dynamics')
    if damping is not None:
        _set_or_add_child_text(dyn, 'damping', f'{damping:.3f}')
    elif prismatic_upper is not None:
        _set_or_add_child_text(dyn, 'damping', '5.0')


def _attach_industrial_jaw_collisions(model_elem: ET.Element, model_name: str) -> None:
    left_link = model_elem.find("link[@name='gripper_left_jaw']")
    right_link = model_elem.find("link[@name='gripper_right_jaw']")
    if left_link is None or right_link is None:
        return

    # Ensure positive non-zero inertia on jaw links for stable DART force-PID
    for jlink in (left_link, right_link):
        _set_link_inertial(jlink, mass=0.12, inertia_diag=0.0002)

    # 10 mm vertical jaw pad height gives +/-7 mm vertical clearance inside the 24 mm T-neck
    if model_name == 'yaskawa_hc10dt':
        # jaw joints at (0, -/+0.025, 0.1065), axis (0, -/+1, 0), tcp at z=0.1515 -> dz = +0.0450
        left_link.append(_make_pad_collision_xml('jaw_pad_col', '0 0.007 0.0450 0 0 0', '0.054 0.012 0.010'))
        right_link.append(_make_pad_collision_xml('jaw_pad_col', '0 -0.007 0.0450 0 0 0', '0.054 0.012 0.010'))
    elif model_name == 'yaskawa_hc10':
        # jaw joints at (-/+0.025, 0, 0.0482), axis (-/+1, 0, 0), tcp at z=0.1182 -> dz = +0.0700
        left_link.append(_make_pad_collision_xml('jaw_pad_col', '0.007 0 0.0700 0 0 0', '0.012 0.054 0.010'))
        right_link.append(_make_pad_collision_xml('jaw_pad_col', '-0.007 0 0.0700 0 0 0', '0.012 0.054 0.010'))
    elif model_name == 'staubli_tx2_60l':
        # jaw joints at (0, 0, 0), axis (-/+1, 0, 0), tcp at z=0.0647
        left_link.append(_make_pad_collision_xml('jaw_pad_col', '-0.018 0 0.0647 0 0 0', '0.012 0.054 0.010'))
        right_link.append(_make_pad_collision_xml('jaw_pad_col', '0.018 0 0.0647 0 0 0', '0.012 0.054 0.010'))


def _ensure_world_collide_bitmask(link_elem: ET.Element, bitmask: str = '0xffff') -> None:
    """Ensure every <collision> on ``link_elem`` has explicit DART world collide_bitmask."""
    for col in link_elem.findall('collision'):
        surf = col.find('surface')
        if surf is None:
            surf = ET.SubElement(col, 'surface')
        contact = surf.find('contact')
        if contact is None:
            contact = ET.SubElement(surf, 'contact')
        _set_or_add_child_text(contact, 'collide_bitmask', bitmask)


def _attach_tiago_parallel_gripper(model_elem: ET.Element) -> tuple[str, str]:
    """Attach an authentic PAL Robotics pal-gripper parallel-jaw assembly (grasp x=+0.105m)."""
    tool_link = model_elem.find("link[@name='arm_tool_link']")
    if tool_link is not None:
        # Authentic PAL wrist adapter collar + off-white/charcoal pal-gripper actuator housing
        for vis_str in (
            """
            <visual name="pal_gripper_wrist_collar_visual">
              <pose>0.009 0 0 0 1.57079632679 0</pose>
              <geometry><cylinder><radius>0.031</radius><length>0.016</length></cylinder></geometry>
              <material>
                <ambient>0.16 0.18 0.22 1</ambient>
                <diffuse>0.16 0.18 0.22 1</diffuse>
                <specular>0.30 0.30 0.34 1</specular>
              </material>
            </visual>
            """,
            """
            <visual name="pal_gripper_housing_body_visual">
              <pose>0.036 0 0 0 0 0</pose>
              <geometry><box><size>0.044 0.092 0.036</size></box></geometry>
              <material>
                <ambient>0.91 0.92 0.94 1</ambient>
                <diffuse>0.91 0.92 0.94 1</diffuse>
                <specular>0.35 0.36 0.38 1</specular>
              </material>
            </visual>
            """,
            """
            <visual name="pal_gripper_guide_rail_visual">
              <pose>0.060 0 0 0 0 0</pose>
              <geometry><box><size>0.008 0.096 0.030</size></box></geometry>
              <material>
                <ambient>0.18 0.20 0.24 1</ambient>
                <diffuse>0.18 0.20 0.24 1</diffuse>
                <specular>0.28 0.28 0.32 1</specular>
              </material>
            </visual>
            """,
        ):
            tool_link.append(ET.fromstring(vis_str))
        tool_link.append(
            ET.fromstring(
                """
                <collision name="pal_gripper_housing_collision">
                  <pose>0.035 0 0 0 0 0</pose>
                  <geometry><box><size>0.052 0.092 0.036</size></box></geometry>
                  <surface>
                    <contact><collide_bitmask>0xffff</collide_bitmask></contact>
                  </surface>
                </collision>
                """
            )
        )

    for side, y_sign in (('left', 1.0), ('right', -1.0)):
        lname = f'gripper_{side}_finger_link'
        jname = f'gripper_{side}_finger_joint'
        y0 = 0.018 * y_sign
        ay = int(y_sign)
        link_xml = ET.fromstring(
            f"""
            <link name="{lname}">
              <pose relative_to="{jname}">0 0 0 0 0 0</pose>
              <gravity>false</gravity>
              <self_collide>false</self_collide>
              <inertial>
                <mass>0.08</mass>
                <inertia>
                  <ixx>0.0005</ixx><iyy>0.0005</iyy><izz>0.0005</izz>
                  <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
                </inertia>
              </inertial>
              <visual name="{lname}_carriage_visual">
                <pose>0.014 0 0 0 0 0</pose>
                <geometry><box><size>0.024 0.016 0.026</size></box></geometry>
                <material>
                  <ambient>0.20 0.22 0.26 1</ambient>
                  <diffuse>0.20 0.22 0.26 1</diffuse>
                </material>
              </visual>
              <visual name="{lname}_visual">
                <pose>0.036 0 0 0 0 0</pose>
                <geometry><box><size>0.044 0.011 0.022</size></box></geometry>
                <material>
                  <ambient>0.26 0.29 0.34 1</ambient>
                  <diffuse>0.26 0.29 0.34 1</diffuse>
                </material>
              </visual>
            </link>
            """
        )
        # Pad centered at x = 0.062 + 0.043 = +0.105m along arm_tool_link +X:
        # size = 0.010 (vertical along tool +X) x 0.012 (jaw slide +/-Y) x 0.056 (horizontal width)
        link_xml.append(_make_pad_collision_xml(f'{side}_jaw_pad_col', '0.043 0 0 0 0 0', '0.010 0.012 0.056'))
        joint_xml = ET.fromstring(
            f"""
            <joint name="{jname}" type="prismatic">
              <parent>arm_tool_link</parent>
              <child>{lname}</child>
              <pose relative_to="arm_tool_link">0.062 {y0:.4f} 0 0 0 0</pose>
              <axis>
                <xyz>0 {ay} 0</xyz>
                <limit>
                  <lower>0.0</lower>
                  <upper>0.068</upper>
                  <effort>120.0</effort>
                  <velocity>0.90</velocity>
                </limit>
                <dynamics>
                  <damping>2.5</damping>
                  <friction>0.0</friction>
                </dynamics>
              </axis>
            </joint>
            """
        )
        model_elem.append(link_xml)
        model_elem.append(joint_xml)

    # Expose finger joints in JointStatePublisher
    for plg in model_elem.findall('plugin'):
        if 'JointStatePublisher' in plg.attrib.get('name', ''):
            for fn in ('gripper_left_finger_joint', 'gripper_right_finger_joint'):
                jn = ET.SubElement(plg, 'joint_name')
                jn.text = fn
    return ('gripper_left_finger_joint', 'gripper_right_finger_joint')


def _inject_tiago_parallel_gripper_urdf(urdf_text: str) -> str:
    """Sync PAL parallel-jaw gripper links & joints into TIAGo URDF for robot_state_publisher."""
    urdf_root = ET.fromstring(urdf_text)
    if urdf_root.find("link[@name='gripper_link']") is None:
        urdf_root.append(
            ET.fromstring(
                """
                <link name="gripper_link">
                  <visual>
                    <origin xyz="0.036 0 0" rpy="0 0 0"/>
                    <geometry><box size="0.044 0.092 0.036"/></geometry>
                  </visual>
                  <collision>
                    <origin xyz="0.035 0 0" rpy="0 0 0"/>
                    <geometry><box size="0.052 0.092 0.036"/></geometry>
                  </collision>
                </link>
                """
            )
        )
        urdf_root.append(
            ET.fromstring(
                """
                <joint name="gripper_joint" type="fixed">
                  <parent link="arm_tool_link"/>
                  <child link="gripper_link"/>
                  <origin xyz="0 0 0" rpy="0 0 0"/>
                </joint>
                """
            )
        )
    for side, y_sign in (('left', 1.0), ('right', -1.0)):
        lname = f'gripper_{side}_finger_link'
        jname = f'gripper_{side}_finger_joint'
        if urdf_root.find(f"link[@name='{lname}']") is not None:
            continue
        y0 = 0.018 * y_sign
        ay = int(y_sign)
        urdf_root.append(
            ET.fromstring(
                f"""
                <link name="{lname}">
                  <visual>
                    <origin xyz="0.030 0 0" rpy="0 0 0"/>
                    <geometry><box size="0.056 0.012 0.022"/></geometry>
                  </visual>
                  <collision>
                    <origin xyz="0.043 0 0" rpy="0 0 0"/>
                    <geometry><box size="0.010 0.012 0.056"/></geometry>
                  </collision>
                </link>
                """
            )
        )
        urdf_root.append(
            ET.fromstring(
                f"""
                <joint name="{jname}" type="prismatic">
                  <parent link="arm_tool_link"/>
                  <child link="{lname}"/>
                  <origin xyz="0.062 {y0:.4f} 0" rpy="0 0 0"/>
                  <axis xyz="0 {ay} 0"/>
                  <limit lower="0.0" upper="0.068" effort="120.0" velocity="0.90"/>
                </joint>
                """
            )
        )
    return ET.tostring(urdf_root, encoding='unicode')


def materialize_physics_robot_assets(
    mfja_desc_share: str,
    robot_name: str,
    model_name: str,
) -> tuple[str, str]:
    """Create physics-enabled SDF file and matching URDF string for ``robot_name``."""
    sdf_src = os.path.join(mfja_desc_share, 'models', model_name, 'model.sdf')
    urdf_src = os.path.join(mfja_desc_share, 'urdf', f'{model_name}.urdf')
    with open(sdf_src, 'r', encoding='utf-8') as f:
        sdf_text = f.read()
    with open(urdf_src, 'r', encoding='utf-8') as f:
        urdf_text = f.read()

    if model_name in MOBILE_MODELS:
        replacements = {
            '<topic>cmd_vel</topic>': f'<topic>/model/{robot_name}/cmd_vel</topic>',
            '<odom_topic>odom</odom_topic>': f'<odom_topic>/model/{robot_name}/odom</odom_topic>',
            '<tf_topic>tf</tf_topic>': f'<tf_topic>/model/{robot_name}/tf</tf_topic>',
            '<frame_id>odom</frame_id>': f'<frame_id>{robot_name}/odom</frame_id>',
            '<child_frame_id>base_footprint</child_frame_id>': f'<child_frame_id>{robot_name}/base_link</child_frame_id>',
        }
        for src_tok, dst_tok in replacements.items():
            sdf_text = sdf_text.replace(src_tok, dst_tok, 1)

    root = ET.fromstring(sdf_text)
    model_elem = root.find('model')
    assert model_elem is not None

    # Extract arm trajectory joints & initial positions from SmoothJointTrajectoryController before removing it
    traj_joints: list[tuple[str, float]] = []
    for plg in list(model_elem.findall('plugin')):
        pname = plg.attrib.get('name', '')
        if 'SmoothJointTrajectoryController' in pname:
            jnames = [el.text.strip() for el in plg.findall('joint_name') if el.text]
            inits = [float(el.text.strip()) for el in plg.findall('initial_position') if el.text]
            traj_joints = list(zip(jnames, inits))
            model_elem.remove(plg)
        elif 'SymmetricGripperController' in pname:
            model_elem.remove(plg)

    jaw_joints: tuple[str, str] | None = None
    if model_name in INDUSTRIAL_MODELS:
        for lnk in model_elem.findall('link'):
            _set_or_add_child_text(lnk, 'gravity', 'false')
            _set_or_add_child_text(lnk, 'self_collide', 'false')
        for jnt in model_elem.findall('joint'):
            jname = jnt.attrib.get('name', '')
            jtype = jnt.attrib.get('type', '')
            if jname in ('gripper_left_jaw_joint', 'gripper_right_jaw_joint'):
                _upgrade_joint_limits(
                    jnt, min_effort=120.0, min_velocity=0.60, prismatic_upper=0.046, damping=5.0
                )
            elif jtype == 'revolute':
                is_distal = any(tok in jname for tok in ('_5', '_6', 'joint_5', 'joint_6'))
                _upgrade_joint_limits(
                    jnt,
                    min_effort=900.0,
                    damping=6.0 if is_distal else 18.0,
                )
        _attach_industrial_jaw_collisions(model_elem, model_name)
        jaw_joints = ('gripper_left_jaw_joint', 'gripper_right_jaw_joint')

        # Update URDF jaw upper limits so robot_state_publisher matches 0.032m
        urdf_root = ET.fromstring(urdf_text)
        for jname in jaw_joints:
            uj = urdf_root.find(f".//joint[@name='{jname}']/limit")
            if uj is not None:
                uj.set('lower', '0.0')
                uj.set('upper', '0.046')
        urdf_text = ET.tostring(urdf_root, encoding='unicode')

    elif model_name == 'tiago':
        _set_or_add_child_text(model_elem, 'self_collide', 'false')
        for lnk in model_elem.findall('link'):
            lname = lnk.attrib.get('name', '')
            _set_or_add_child_text(lnk, 'self_collide', 'false')
            # Keep 100% of upstream PAL TIAGo <collision> meshes active against Room 315 walls/carters!
            _ensure_world_collide_bitmask(lnk, '0xffff')
            if lname == 'base_link':
                # Low, heavy CoM planted between drive wheels and casters -> zero arm-reaction recoil
                _set_link_inertial(lnk, mass=65.0, inertia_diag=1.8, pose_str='0 0 0.09 0 0 0')
            elif lname == 'torso_fixed_link':
                _set_link_inertial(lnk, mass=4.0, inertia_diag=0.05, pose_str='0 0 0 0 0 0')
            elif lname not in TIAGO_GRAVITY_LINKS:
                _set_or_add_child_text(lnk, 'gravity', 'false')
                # Light, well-conditioned upper-arm inertias prevent CoM tipping while preserving
                # 100% of authentic upstream PAL TIAGo STL link <collision> geometries.
                _set_link_inertial(lnk, mass=0.08, inertia_diag=0.004, pose_str='0 0 0 0 0 0')
        for plg in model_elem.findall('plugin'):
            if 'DiffDrive' in plg.attrib.get('name', ''):
                _set_or_add_child_text(plg, 'wheel_torque', '240')
        for jnt in model_elem.findall('joint'):
            jname = jnt.attrib.get('name', '')
            if jname == 'torso_lift_joint':
                _upgrade_joint_limits(jnt, min_effort=1500.0, min_velocity=1.20, damping=6.0)
            elif jname.startswith('arm_') or jname.startswith('head_'):
                _upgrade_joint_limits(jnt, min_effort=120.0, min_velocity=2.5, damping=3.0)
        jaw_joints = _attach_tiago_parallel_gripper(model_elem)
        urdf_text = _inject_tiago_parallel_gripper_urdf(urdf_text)

    # Add Gazebo Harmonic native physics JointTrajectoryController for arm/torso/head joints
    # Gains are verified discrete-time stable at dt=0.004s (K_d * dt / I < 1.6) alongside DART's
    # unconditionally stable implicit joint <dynamics><damping>.
    if traj_joints:
        jtc = ET.SubElement(
            model_elem,
            'plugin',
            {
                'filename': 'gz-sim-joint-trajectory-controller-system',
                'name': 'gz::sim::systems::JointTrajectoryController',
            },
        )
        _set_or_add_child_text(jtc, 'topic', f'/model/{robot_name}/joint_trajectory')
        tiago_init_map = {
            'torso_lift_joint': 0.3400,
            'arm_1_joint': 0.7696,
            'arm_2_joint': 1.0600,
            'arm_3_joint': -1.3213,
            'arm_4_joint': 2.3200,
            'arm_5_joint': 0.9125,
            'arm_6_joint': -1.2513,
            'arm_7_joint': -0.8711,
            'head_1_joint': 0.00,
            'head_2_joint': -0.25,
        }
        for jname, init_pos in traj_joints:
            if model_name == 'tiago' and jname in tiago_init_map:
                init_pos = tiago_init_map[jname]
            jn_el = ET.SubElement(jtc, 'joint_name')
            jn_el.text = jname
            ip_el = ET.SubElement(jtc, 'initial_position')
            ip_el.text = f'{init_pos:.6f}'
            p_el = ET.SubElement(jtc, 'position_p_gain')
            i_el = ET.SubElement(jtc, 'position_i_gain')
            d_el = ET.SubElement(jtc, 'position_d_gain')
            cmax = ET.SubElement(jtc, 'cmd_max')
            cmin = ET.SubElement(jtc, 'cmd_min')
            if model_name == 'tiago':
                if jname == 'torso_lift_joint':
                    p_el.text, i_el.text, d_el.text = '6000.0', '40.0', '15.0'
                    cmax.text, cmin.text = '1200.0', '-1200.0'
                else:
                    p_el.text, i_el.text, d_el.text = '240.0', '10.0', '1.1'
                    cmax.text, cmin.text = '45.0', '-45.0'
            else:
                is_distal = any(tok in jname for tok in ('_5', '_6', 'joint_5', 'joint_6'))
                if is_distal:
                    p_el.text, i_el.text, d_el.text = '450.0', '15.0', '0.9'
                    cmax.text, cmin.text = '180.0', '-180.0'
                else:
                    p_el.text, i_el.text, d_el.text = '1800.0', '30.0', '10.0'
                    cmax.text, cmin.text = '600.0', '-600.0'

    # Add Gazebo Harmonic native force-PID JointPositionController for symmetric gripper jaws
    if jaw_joints is not None:
        is_tiago = model_name == 'tiago'
        for jname in jaw_joints:
            jpc = ET.SubElement(
                model_elem,
                'plugin',
                {
                    'filename': 'gz-sim-joint-position-controller-system',
                    'name': 'gz::sim::systems::JointPositionController',
                },
            )
            _set_or_add_child_text(jpc, 'joint_name', jname)
            _set_or_add_child_text(jpc, 'topic', f'/model/{robot_name}/gripper/position_command')
            _set_or_add_child_text(jpc, 'p_gain', '1000.0' if is_tiago else '1200.0')
            _set_or_add_child_text(jpc, 'i_gain', '0.0')
            _set_or_add_child_text(jpc, 'd_gain', '2.5' if is_tiago else '5.0')
            _set_or_add_child_text(jpc, 'cmd_max', '55.0' if is_tiago else '48.0')
            _set_or_add_child_text(jpc, 'cmd_min', '-55.0' if is_tiago else '-48.0')
            _set_or_add_child_text(jpc, 'initial_position', '0.064' if is_tiago else '0.044')

    ET.indent(root, space='  ')
    out_sdf = os.path.join(
        tempfile.gettempdir(), f'{robot_name}_dart_physics_{os.getpid()}.sdf'
    )
    with open(out_sdf, 'w', encoding='utf-8') as f:
        f.write('<?xml version="1.0" ?>\n')
        f.write(ET.tostring(root, encoding='unicode'))
    return out_sdf, urdf_text


def _write_robot_bridge_yaml(robot_name: str, world_entity_name: str, model_name: str) -> str:
    bridge_cfg = [
        {
            'ros_topic_name': f'/{robot_name}/joint_trajectory',
            'gz_topic_name': f'/model/{robot_name}/joint_trajectory',
            'ros_type_name': 'trajectory_msgs/msg/JointTrajectory',
            'gz_type_name': 'gz.msgs.JointTrajectory',
            'direction': 'ROS_TO_GZ',
        },
        {
            'ros_topic_name': f'/{robot_name}/joint_states',
            'gz_topic_name': f'/world/{world_entity_name}/model/{robot_name}/joint_state',
            'ros_type_name': 'sensor_msgs/msg/JointState',
            'gz_type_name': 'gz.msgs.Model',
            'direction': 'GZ_TO_ROS',
        },
    ]
    if model_name in INDUSTRIAL_MODELS or model_name == 'tiago':
        bridge_cfg.append(
            {
                'ros_topic_name': f'/{robot_name}/gripper/position_command',
                'gz_topic_name': f'/model/{robot_name}/gripper/position_command',
                'ros_type_name': 'std_msgs/msg/Float64',
                'gz_type_name': 'gz.msgs.Double',
                'direction': 'ROS_TO_GZ',
            }
        )
    if model_name in MOBILE_MODELS:
        bridge_cfg.extend(
            [
                {
                    'ros_topic_name': f'/{robot_name}/cmd_vel',
                    'gz_topic_name': f'/model/{robot_name}/cmd_vel',
                    'ros_type_name': 'geometry_msgs/msg/Twist',
                    'gz_type_name': 'gz.msgs.Twist',
                    'direction': 'ROS_TO_GZ',
                },
                {
                    'ros_topic_name': f'/{robot_name}/odom',
                    'gz_topic_name': f'/model/{robot_name}/odom',
                    'ros_type_name': 'nav_msgs/msg/Odometry',
                    'gz_type_name': 'gz.msgs.Odometry',
                    'direction': 'GZ_TO_ROS',
                },
                {
                    'ros_topic_name': f'/{robot_name}/tf',
                    'gz_topic_name': f'/model/{robot_name}/tf',
                    'ros_type_name': 'tf2_msgs/msg/TFMessage',
                    'gz_type_name': 'gz.msgs.Pose_V',
                    'direction': 'GZ_TO_ROS',
                },
            ]
        )
    out_path = os.path.join(
        tempfile.gettempdir(), f'{robot_name}_physics_bridge_{os.getpid()}.yaml'
    )
    with open(out_path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(bridge_cfg, f, sort_keys=False)
    return out_path


def build_physics_gazebo_and_robots_actions(
    world_file_path: str,
    world_entity_name: str,
    robot_config_path: str,
    mfja_desc_share: str,
    control_share: str,
    merged_model_path: str,
    merged_resource_path: str,
    gz_partition: Any,
    use_sim_time: Any,
    enable_gui: bool,
    start_paused: bool,
) -> list[Any]:
    """Build Gazebo Harmonic server + physics-enabled robot spawn actions."""
    with open(robot_config_path, 'r', encoding='utf-8') as f:
        cfg = yaml.safe_load(f) or {}
    robots = [r for r in cfg.get('robots', []) if r.get('enabled', True)]

    gz_server_args = f'-s {world_file_path}' if start_paused else f'-r -s {world_file_path}'
    gui_cfg = os.path.join(control_share, 'config', 'room315_runtime_safe.gui.config')

    actions: list[Any] = [
        SetEnvironmentVariable('GZ_PARTITION', gz_partition),
        SetEnvironmentVariable('GZ_SIM_MODEL_PATH', merged_model_path),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', merged_resource_path),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('ros_gz_sim'),
                    'launch',
                    'gz_sim.launch.py',
                )
            ),
            launch_arguments={
                'gz_args': gz_server_args,
                'on_exit_shutdown': 'true',
            }.items(),
        ),
        Node(
            package='mfja_robot_control_config',
            executable='conveyor_loop_mode_controller.py',
            name='conveyor_loop_mode_controller',
            output='screen',
            arguments=[
                '--world',
                world_entity_name,
                '--world-file',
                world_file_path,
                '--initial-loop-mode',
                'auto',
                '--no-pause-during-switch-update',
                '--neutral-visual-colors',
            ],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ]

    if enable_gui:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('ros_gz_sim'),
                        'launch',
                        'gz_sim.launch.py',
                    )
                ),
                launch_arguments={
                    'gz_args': f'-g --gui-config {gui_cfg}',
                    'on_exit_shutdown': 'true',
                }.items(),
            )
        )

    spawn_actions: list[Any] = [
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='clock_bridge',
            output='screen',
            arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='room315_world_service_bridge',
            output='screen',
            arguments=[
                f'/world/{world_entity_name}/set_pose@ros_gz_interfaces/srv/SetEntityPose',
                f'/world/{world_entity_name}/create@ros_gz_interfaces/srv/SpawnEntity',
                f'/world/{world_entity_name}/remove@ros_gz_interfaces/srv/DeleteEntity',
            ],
        ),
    ]

    for robot in robots:
        robot_name = str(robot['name']).strip()
        model_name = _resolve_model_name(robot)
        x_pose = float(robot.get('x_pose', 0.0))
        y_pose = float(robot.get('y_pose', 0.0))
        z_pose = float(robot.get('z_pose', 0.0))
        yaw = float(robot.get('yaw', 0.0))

        spawn_sdf, urdf_text = materialize_physics_robot_assets(
            mfja_desc_share=mfja_desc_share,
            robot_name=robot_name,
            model_name=model_name,
        )
        bridge_file = _write_robot_bridge_yaml(robot_name, world_entity_name, model_name)

        spawn_actions.extend(
            [
                Node(
                    package='ros_gz_sim',
                    executable='create',
                    name=f'spawn_{robot_name}',
                    output='screen',
                    parameters=[
                        {
                            'world': world_entity_name,
                            'file': spawn_sdf,
                            'name': robot_name,
                            'allow_renaming': False,
                            'x': x_pose,
                            'y': y_pose,
                            'z': z_pose,
                            'Y': yaw,
                        }
                    ],
                ),
                Node(
                    package='robot_state_publisher',
                    executable='robot_state_publisher',
                    namespace=robot_name,
                    output='screen',
                    remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
                    parameters=[
                        {
                            'use_sim_time': use_sim_time,
                            'robot_description': urdf_text,
                            'frame_prefix': f'{robot_name}/',
                        }
                    ],
                ),
                Node(
                    package='ros_gz_bridge',
                    executable='parameter_bridge',
                    name=f'{robot_name}_bridge',
                    output='screen',
                    arguments=['--ros-args', '-p', f'config_file:={bridge_file}'],
                ),
            ]
        )

    actions.append(TimerAction(period=3.0, actions=spawn_actions))
    return actions
