"""Standalone 6-DOF joint-driven physical parallel gripper companion for Niel's mfja_yaskawa arms.

Niel's unmodified ``mfja_yaskawa_description`` models stop at ``flange``/``tool0`` with
virtual GPIO gripper state copying (``Open``/``Close`` pulses on ``/gripper_controller``).
To preserve 100% genuine Gazebo Harmonic DART contact physics on workpieces (zero
``SetEntityPose`` calls on parts!) while keeping ``src/PGE/**`` completely untouched,
this module spawns lightweight standalone 6-DOF joint-driven physical parallel grippers
(``usine40_yaskawa_left_gripper``, ``usine40_yaskawa_right_gripper``) that follow Niel's
live ``tool0`` pose and clamp real 45 N force-PID DART jaws on MotoROS2/ros2_control
``gripper_controller`` pulses.
"""

from __future__ import annotations

import math
import os
import tempfile
from typing import Any

from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def build_niel_gripper_sdf(
    model_name: str,
    tcp_offset_m: float,
    base_pose: tuple[float, float, float, float],
    jaw_axis: str = 'y',
    initial_tool0_rpy_xyzyaw: tuple[float, float, float, float, float, float] | None = None,
    roll_offset_rad: float = 0.0,
) -> str:
    """Build a standalone 6-DOF joint-driven + 2-jaw force-PID parallel gripper SDF 1.9 model."""
    bx, by, bz, _ = base_pose
    dx0 = dy0 = dz0 = r0 = p0 = yw0 = 0.0
    if initial_tool0_rpy_xyzyaw is not None:
        tx, ty, tz, r0, p0, yw0 = initial_tool0_rpy_xyzyaw
        dx0, dy0, dz0 = tx - bx, ty - by, tz - bz
    r0_rel = math.atan2(math.sin(r0 - roll_offset_rad), math.cos(r0 - roll_offset_rad))

    axis_norm = jaw_axis.strip().lower()
    if axis_norm not in ('x', 'y'):
        raise ValueError(f'jaw_axis must be "x" or "y", got {jaw_axis!r}')

    if axis_norm == 'y':
        # HC10DT (Poste A / yaskawa_LEFT): jaws slide +/-Y around tool0 +Z, pad length along X
        left_pose = f'0.0 -0.018 {tcp_offset_m:.4f} 0 0 0'
        right_pose = f'0.0 0.018 {tcp_offset_m:.4f} 0 0 0'
        left_axis, right_axis = '0 -1 0', '0 1 0'
        pad_size = '0.054 0.012 0.010'
        pad_vis_size = '0.052 0.011 0.022'
        pad_z_vis = -0.008
    else:
        # HC10 (Poste B / yaskawa_RIGHT): jaws slide +/-X around tool0 +Z, pad length along Y
        left_pose = f'-0.018 0.0 {tcp_offset_m:.4f} 0 0 0'
        right_pose = f'0.018 0.0 {tcp_offset_m:.4f} 0 0 0'
        left_axis, right_axis = '-1 0 0', '1 0 0'
        pad_size = '0.012 0.054 0.010'
        pad_vis_size = '0.011 0.052 0.022'
        pad_z_vis = -0.008

    side = 'left' if 'left' in model_name.lower() else 'right'
    topic_prefix = f'/usine40/niel_eef/{side}'
    housing_len = max(0.035, tcp_offset_m - 0.035)
    housing_z = 0.5 * housing_len

    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{model_name}">
    <static>false</static>
    <self_collide>false</self_collide>
    <link name="eef_anchor">
      <gravity>false</gravity>
      <inertial><mass>1.0</mass><inertia><ixx>0.5</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.5</iyy><iyz>0</iyz><izz>0.5</izz></inertia></inertial>
    </link>
    <joint name="world_fix" type="fixed">
      <parent>world</parent>
      <child>eef_anchor</child>
    </joint>
    <link name="stage_x">
      <gravity>false</gravity>
      <inertial><mass>2.0</mass><inertia><ixx>0.2</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.2</iyy><iyz>0</iyz><izz>0.2</izz></inertia></inertial>
    </link>
    <joint name="jx" type="prismatic">
      <parent>eef_anchor</parent>
      <child>stage_x</child>
      <axis>
        <xyz>1 0 0</xyz>
        <limit><lower>-2.0</lower><upper>2.0</upper><effort>20000</effort><velocity>4.0</velocity></limit>
        <dynamics><damping>120.0</damping></dynamics>
      </axis>
    </joint>
    <link name="stage_y">
      <gravity>false</gravity>
      <inertial><mass>2.0</mass><inertia><ixx>0.2</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.2</iyy><iyz>0</iyz><izz>0.2</izz></inertia></inertial>
    </link>
    <joint name="jy" type="prismatic">
      <parent>stage_x</parent>
      <child>stage_y</child>
      <axis>
        <xyz>0 1 0</xyz>
        <limit><lower>-2.0</lower><upper>2.0</upper><effort>20000</effort><velocity>4.0</velocity></limit>
        <dynamics><damping>120.0</damping></dynamics>
      </axis>
    </joint>
    <link name="stage_z">
      <gravity>false</gravity>
      <inertial><mass>2.0</mass><inertia><ixx>0.2</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.2</iyy><iyz>0</iyz><izz>0.2</izz></inertia></inertial>
    </link>
    <joint name="jz" type="prismatic">
      <parent>stage_y</parent>
      <child>stage_z</child>
      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>-2.0</lower><upper>2.5</upper><effort>20000</effort><velocity>4.0</velocity></limit>
        <dynamics><damping>120.0</damping></dynamics>
      </axis>
    </joint>
    <link name="rot_z">
      <gravity>false</gravity>
      <inertial><mass>1.0</mass><inertia><ixx>0.08</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.08</iyy><iyz>0</iyz><izz>0.08</izz></inertia></inertial>
    </link>
    <joint name="jyaw" type="revolute">
      <parent>stage_z</parent>
      <child>rot_z</child>
      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>-1000.0</lower><upper>1000.0</upper><effort>3000</effort><velocity>10.0</velocity></limit>
        <dynamics><damping>24.0</damping></dynamics>
      </axis>
    </joint>
    <link name="rot_y">
      <gravity>false</gravity>
      <inertial><mass>1.0</mass><inertia><ixx>0.08</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.08</iyy><iyz>0</iyz><izz>0.08</izz></inertia></inertial>
    </link>
    <joint name="jpitch" type="revolute">
      <parent>rot_z</parent>
      <child>rot_y</child>
      <axis>
        <xyz>0 1 0</xyz>
        <limit><lower>-1000.0</lower><upper>1000.0</upper><effort>3000</effort><velocity>10.0</velocity></limit>
        <dynamics><damping>24.0</damping></dynamics>
      </axis>
    </joint>
    <link name="gripper_body">
      <pose relative_to="rot_y">0 0 0 {roll_offset_rad:.6f} 0 0</pose>
      <gravity>false</gravity>
      <self_collide>false</self_collide>
      <inertial><mass>1.2</mass><inertia><ixx>0.12</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.12</iyy><iyz>0</iyz><izz>0.12</izz></inertia></inertial>
      <visual name="eef_collar_vis">
        <pose>0 0 {housing_z:.4f} 0 0 0</pose>
        <geometry><cylinder><radius>0.036</radius><length>{housing_len:.4f}</length></cylinder></geometry>
        <material><ambient>0.18 0.20 0.24 1</ambient><diffuse>0.18 0.20 0.24 1</diffuse><specular>0.35 0.35 0.38 1</specular></material>
      </visual>
      <visual name="eef_rail_vis">
        <pose>0 0 {tcp_offset_m - 0.025:.4f} 0 0 0</pose>
        <geometry><box><size>{"0.068 0.116 0.024" if axis_norm == "y" else "0.116 0.068 0.024"}</size></box></geometry>
        <material><ambient>0.26 0.29 0.34 1</ambient><diffuse>0.26 0.29 0.34 1</diffuse></material>
      </visual>
      <collision name="eef_body_noop_col">
        <pose>0 0 {housing_z:.4f} 0 0 0</pose>
        <geometry><sphere><radius>0.005</radius></sphere></geometry>
        <surface><contact><collide_bitmask>0x0000</collide_bitmask></contact></surface>
      </collision>
    </link>
    <joint name="jroll" type="revolute">
      <parent>rot_y</parent>
      <child>gripper_body</child>
      <pose relative_to="rot_y">0 0 0 0 0 0</pose>
      <axis>
        <xyz>1 0 0</xyz>
        <limit><lower>-1000.0</lower><upper>1000.0</upper><effort>3000</effort><velocity>10.0</velocity></limit>
        <dynamics><damping>24.0</damping></dynamics>
      </axis>
    </joint>
    <link name="jaw_left">
      <pose relative_to="jaw_left_joint">0 0 0 0 0 0</pose>
      <gravity>false</gravity>
      <self_collide>false</self_collide>
      <inertial><mass>0.12</mass><inertia><ixx>0.0002</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.0002</iyy><iyz>0</iyz><izz>0.0002</izz></inertia></inertial>
      <visual name="jaw_left_vis">
        <pose>0 0 {pad_z_vis:.4f} 0 0 0</pose>
        <geometry><box><size>{pad_vis_size}</size></box></geometry>
        <material><ambient>0.72 0.75 0.80 1</ambient><diffuse>0.72 0.75 0.80 1</diffuse></material>
      </visual>
      <collision name="jaw_left_pad_col">
        <pose>0 0 0 0 0 0</pose>
        <geometry><box><size>{pad_size}</size></box></geometry>
        <surface>
          <friction><ode><mu>3.5</mu><mu2>3.5</mu2></ode></friction>
          <contact>
            <collide_bitmask>0xffff</collide_bitmask>
            <ode><kp>500000</kp><kd>35</kd><max_vel>0.05</max_vel><min_depth>0.0005</min_depth></ode>
          </contact>
        </surface>
      </collision>
    </link>
    <joint name="jaw_left_joint" type="prismatic">
      <parent>gripper_body</parent>
      <child>jaw_left</child>
      <pose relative_to="gripper_body">{left_pose}</pose>
      <axis>
        <xyz>{left_axis}</xyz>
        <limit><lower>0.0</lower><upper>0.046</upper><effort>120.0</effort><velocity>0.60</velocity></limit>
        <dynamics><damping>5.0</damping></dynamics>
      </axis>
    </joint>
    <link name="jaw_right">
      <pose relative_to="jaw_right_joint">0 0 0 0 0 0</pose>
      <gravity>false</gravity>
      <self_collide>false</self_collide>
      <inertial><mass>0.12</mass><inertia><ixx>0.0002</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.0002</iyy><iyz>0</iyz><izz>0.0002</izz></inertia></inertial>
      <visual name="jaw_right_vis">
        <pose>0 0 {pad_z_vis:.4f} 0 0 0</pose>
        <geometry><box><size>{pad_vis_size}</size></box></geometry>
        <material><ambient>0.72 0.75 0.80 1</ambient><diffuse>0.72 0.75 0.80 1</diffuse></material>
      </visual>
      <collision name="jaw_right_pad_col">
        <pose>0 0 0 0 0 0</pose>
        <geometry><box><size>{pad_size}</size></box></geometry>
        <surface>
          <friction><ode><mu>3.5</mu><mu2>3.5</mu2></ode></friction>
          <contact>
            <collide_bitmask>0xffff</collide_bitmask>
            <ode><kp>500000</kp><kd>35</kd><max_vel>0.05</max_vel><min_depth>0.0005</min_depth></ode>
          </contact>
        </surface>
      </collision>
    </link>
    <joint name="jaw_right_joint" type="prismatic">
      <parent>gripper_body</parent>
      <child>jaw_right</child>
      <pose relative_to="gripper_body">{right_pose}</pose>
      <axis>
        <xyz>{right_axis}</xyz>
        <limit><lower>0.0</lower><upper>0.046</upper><effort>120.0</effort><velocity>0.60</velocity></limit>
        <dynamics><damping>5.0</damping></dynamics>
      </axis>
    </joint>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>jx</joint_name><topic>{topic_prefix}/jx</topic>
      <p_gain>15000</p_gain><i_gain>0</i_gain><d_gain>150</d_gain>
      <cmd_max>25000</cmd_max><cmd_min>-25000</cmd_min><initial_position>{dx0:.6f}</initial_position>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>jy</joint_name><topic>{topic_prefix}/jy</topic>
      <p_gain>15000</p_gain><i_gain>0</i_gain><d_gain>150</d_gain>
      <cmd_max>25000</cmd_max><cmd_min>-25000</cmd_min><initial_position>{dy0:.6f}</initial_position>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>jz</joint_name><topic>{topic_prefix}/jz</topic>
      <p_gain>15000</p_gain><i_gain>0</i_gain><d_gain>150</d_gain>
      <cmd_max>25000</cmd_max><cmd_min>-25000</cmd_min><initial_position>{dz0:.6f}</initial_position>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>jyaw</joint_name><topic>{topic_prefix}/jyaw</topic>
      <p_gain>1200</p_gain><i_gain>0</i_gain><d_gain>8</d_gain>
      <cmd_max>3500</cmd_max><cmd_min>-3500</cmd_min><initial_position>{yw0:.6f}</initial_position>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>jpitch</joint_name><topic>{topic_prefix}/jpitch</topic>
      <p_gain>1200</p_gain><i_gain>0</i_gain><d_gain>8</d_gain>
      <cmd_max>3500</cmd_max><cmd_min>-3500</cmd_min><initial_position>{p0:.6f}</initial_position>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>jroll</joint_name><topic>{topic_prefix}/jroll</topic>
      <p_gain>1200</p_gain><i_gain>0</i_gain><d_gain>8</d_gain>
      <cmd_max>3500</cmd_max><cmd_min>-3500</cmd_min><initial_position>{r0_rel:.6f}</initial_position>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>jaw_left_joint</joint_name><topic>{topic_prefix}/jaw</topic>
      <p_gain>1200</p_gain><i_gain>0</i_gain><d_gain>5.0</d_gain>
      <cmd_max>48</cmd_max><cmd_min>-48</cmd_min><initial_position>0.044</initial_position>
    </plugin>
    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
      <joint_name>jaw_right_joint</joint_name><topic>{topic_prefix}/jaw</topic>
      <p_gain>1200</p_gain><i_gain>0</i_gain><d_gain>5.0</d_gain>
      <cmd_max>48</cmd_max><cmd_min>-48</cmd_min><initial_position>0.044</initial_position>
    </plugin>
  </model>
</sdf>
"""


_RELAY_SCRIPT = r"""#!/usr/bin/env python3
import math
import rclpy
from control_msgs.msg import DynamicJointState
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from usine40_manipulation.niel_yaskawa_adapter import (
    NIEL_YASKAWA_JOINTS,
    extract_gripper_states,
    fk_niel_yaskawa_tool0,
    is_gripper_flag_set,
)

ARMS = {
    'left': {
        'ns': 'yaskawa_LEFT',
        'model': 'hc10dt',
        'base': (-10.4366, -3.0, 0.62, 1.57),
        'anchor': (-10.5981, -2.3299, 1.5950),
        'roll_offset': 0.0,
    },
    'right': {
        'ns': 'yaskawa_RIGHT',
        'model': 'hc10',
        'base': (-15.1622, -3.0, 0.62, 1.57),
        'anchor': (-15.3242, -2.9999, 0.9650),
        'roll_offset': math.pi,
    },
}


def _unwrap(prev: float | None, angle: float) -> float:
    if prev is None:
        return angle
    return prev + math.atan2(math.sin(angle - prev), math.cos(angle - prev))


class NielEefBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__('usine40_niel_yaskawa_eef_bridge')
        self._unwrapped = {side: {'r': None, 'p': None, 'y': None} for side in ARMS}
        self._last_gpio = {side: {'open': False, 'close': False, 'init': False} for side in ARMS}
        self._jaw_target = {side: 0.044 for side in ARMS}
        self._pubs = {}

        for side, spec in ARMS.items():
            pref = f'/usine40/niel_eef/{side}'
            self._pubs[side] = {
                'jx': self.create_publisher(Float64, f'{pref}/jx', 10),
                'jy': self.create_publisher(Float64, f'{pref}/jy', 10),
                'jz': self.create_publisher(Float64, f'{pref}/jz', 10),
                'jyaw': self.create_publisher(Float64, f'{pref}/jyaw', 10),
                'jpitch': self.create_publisher(Float64, f'{pref}/jpitch', 10),
                'jroll': self.create_publisher(Float64, f'{pref}/jroll', 10),
                'jaw': self.create_publisher(Float64, f'{pref}/jaw', 10),
            }
            ns = spec['ns']
            self.create_subscription(
                JointState,
                f'/{ns}/joint_state_broadcaster/joint_states',
                lambda msg, s=side: self._on_joints(s, msg),
                qos_profile_sensor_data,
            )
            self.create_subscription(
                DynamicJointState,
                f'/{ns}/joint_state_broadcaster/dynamic_joint_states',
                lambda msg, s=side: self._on_dyn_states(s, msg),
                qos_profile_sensor_data,
            )

    def _on_joints(self, side: str, msg: JointState) -> None:
        name_to_pos = dict(zip(msg.name, msg.position))
        if not all(j in name_to_pos for j in NIEL_YASKAWA_JOINTS):
            return
        q = [float(name_to_pos[j]) for j in NIEL_YASKAWA_JOINTS]
        spec = ARMS[side]
        ax, ay, az = spec['anchor']
        tx, ty, tz, r, p, yw = fk_niel_yaskawa_tool0(spec['model'], spec['base'], q)

        uw = self._unwrapped[side]
        uw['r'] = _unwrap(uw['r'], r - spec['roll_offset'])
        uw['p'] = _unwrap(uw['p'], p)
        uw['y'] = _unwrap(uw['y'], yw)

        pubs = self._pubs[side]
        pubs['jx'].publish(Float64(data=float(tx - ax)))
        pubs['jy'].publish(Float64(data=float(ty - ay)))
        pubs['jz'].publish(Float64(data=float(tz - az)))
        pubs['jyaw'].publish(Float64(data=float(uw['y'])))
        pubs['jpitch'].publish(Float64(data=float(uw['p'])))
        pubs['jroll'].publish(Float64(data=float(uw['r'])))
        pubs['jaw'].publish(Float64(data=float(self._jaw_target[side])))

    def _on_dyn_states(self, side: str, msg: DynamicJointState) -> None:
        states = extract_gripper_states(msg.joint_names, msg.interface_values)
        if not states:
            return
        prev = self._last_gpio[side]
        cur_close = is_gripper_flag_set(states, 'close')
        cur_open = is_gripper_flag_set(states, 'open')
        cur_init = is_gripper_flag_set(states, 'init')
        if cur_close and not prev['close']:
            self._jaw_target[side] = 0.0
            self._pubs[side]['jaw'].publish(Float64(data=0.0))
        elif (cur_open and not prev['open']) or (cur_init and not prev['init']):
            self._jaw_target[side] = 0.044
            self._pubs[side]['jaw'].publish(Float64(data=0.044))
        prev['close'] = cur_close
        prev['open'] = cur_open
        prev['init'] = cur_init


def main() -> None:
    rclpy.init()
    node = NielEefBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
"""


def build_niel_eef_gazebo_actions(
    world_entity_name: str,
    use_sim_time: Any,
) -> list[Any]:
    """Create SDF files, spawn actions, ros_gz_bridge, and relay for both Niel Yaskawa grippers."""
    del use_sim_time  # Relay runs on wall clock to avoid ROS 2 Jazzy Python use_sim_time spin bug
    tmp_dir = os.path.join(tempfile.gettempdir(), f'usine40_niel_eef_{os.getpid()}')
    os.makedirs(tmp_dir, exist_ok=True)

    relay_path = os.path.join(tmp_dir, 'niel_yaskawa_eef_relay.py')
    with open(relay_path, 'w', encoding='utf-8') as rf:
        rf.write(_RELAY_SCRIPT)

    specs = (
        (
            'usine40_yaskawa_left_gripper',
            'left',
            'hc10dt',
            0.1515,
            (-10.4366, -3.0, 0.62, 1.57),
            'y',
            (-10.5981, -2.3299, 1.5950, 0.0, -0.5 * math.pi, -0.5 * math.pi),
            0.0,
        ),
        (
            'usine40_yaskawa_right_gripper',
            'right',
            'hc10',
            0.1182,
            (-15.1622, -3.0, 0.62, 1.57),
            'x',
            (-15.3242, -2.9999, 0.9650, math.pi, 0.0, 1.57),
            math.pi,
        ),
    )

    bridge_topics: list[str] = []
    spawn_nodes: list[Node] = []
    for model_name, side, _m, tcp_off, _base_pose, jaw_axis, init_pose6, roll_off in specs:
        tx0, ty0, tz0 = float(init_pose6[0]), float(init_pose6[1]), float(init_pose6[2])
        sdf_path = os.path.join(tmp_dir, f'{model_name}.sdf')
        with open(sdf_path, 'w', encoding='utf-8') as sf:
            sf.write(
                build_niel_gripper_sdf(
                    model_name=model_name,
                    tcp_offset_m=tcp_off,
                    base_pose=(tx0, ty0, tz0, 0.0),
                    jaw_axis=jaw_axis,
                    initial_tool0_rpy_xyzyaw=init_pose6,
                    roll_offset_rad=roll_off,
                )
            )
        spawn_nodes.append(
            Node(
                package='ros_gz_sim',
                executable='create',
                name=f'spawn_{model_name}',
                output='screen',
                parameters=[
                    {
                        'world': world_entity_name,
                        'file': sdf_path,
                        'name': model_name,
                        'allow_renaming': False,
                        'x': tx0,
                        'y': ty0,
                        'z': tz0,
                        'Y': 0.0,
                    }
                ],
            )
        )
        for jtok in ('jx', 'jy', 'jz', 'jyaw', 'jpitch', 'jroll', 'jaw'):
            bridge_topics.append(f'/usine40/niel_eef/{side}/{jtok}@std_msgs/msg/Float64]gz.msgs.Double')

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='usine40_niel_eef_bridge',
        output='screen',
        arguments=bridge_topics,
    )
    relay_proc = ExecuteProcess(
        cmd=['python3', relay_path],
        output='screen',
    )

    return [
        *spawn_nodes,
        bridge_node,
        RegisterEventHandler(
            OnProcessExit(target_action=spawn_nodes[-1], on_exit=[relay_proc])
        ),
    ]
