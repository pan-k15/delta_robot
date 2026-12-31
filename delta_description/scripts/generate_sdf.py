#!/usr/bin/env python3
"""Generate sdf/delta.sdf (closed chain) from config/delta_geometry.yaml.

The model is written at arm angle 0 on all three arms, because Gazebo takes the pose in the file as
joint position 0.

DART cannot build a joint that closes a loop, so each effector ball stud is a link of its own at the
end of its rod. The elbow end is a universal joint: the rod points the same way as with a ball joint,
but cannot spin about its own axis, which a rod with two ball joints does freely. One stud carries the effector; the LoopClosure plugin welds the other five to it.
Usage: generate_sdf.py [geometry.yaml] [output.sdf]
"""
import math
from pathlib import Path
import sys

import yaml

HERE = Path(__file__).resolve().parents[1]
LOOP_ERROR_REDUCTION = 0.5  # share of the loop error removed per physics step
MESH = 'model://delta_description/meshes/'


def fmt(*values):
    return ' '.join(f'{0.0 if abs(v) < 1e-12 else v:.9g}' for v in values)


def link(name, pose, body, meshes, collision='', mirror=False):
    # mirror turns the part half a turn about Z: the two rods of a pair face each other.
    com = [-body['com'][0], -body['com'][1], body['com'][2]] if mirror else body['com']
    turn = fmt(math.pi if mirror else 0.0)
    ixx, iyy, izz = body['inertia']
    visuals = ''.join(f"""
      <visual name="{mesh}">
        <pose>0 0 0 0 0 {turn}</pose>
        <geometry><mesh><uri>{MESH}{mesh}.stl</uri><scale>0.001 0.001 0.001</scale></mesh></geometry>
        <material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>
      </visual>""" for mesh, rgb in meshes)
    return f"""
    <link name="{name}">
      <pose>{pose}</pose>
      <inertial>
        <pose>{fmt(*com)} 0 0 0</pose>
        <mass>{body['mass']}</mass>
        <inertia><ixx>{ixx}</ixx><iyy>{iyy}</iyy><izz>{izz}</izz></inertia>
      </inertial>{visuals}{collision}
    </link>"""


def revolute(name, parent, child, axis, low, high, drive):
    return f"""
    <joint name="{name}" type="revolute">
      <parent>{parent}</parent>
      <child>{child}</child>
      <axis>
        <xyz>{axis}</xyz>
        <limit>
          <lower>{low:.9g}</lower><upper>{high:.9g}</upper>
          <effort>{drive['torque_peak']}</effort><velocity>{drive['velocity']}</velocity>
        </limit>
      </axis>
    </joint>"""


def ball(name, parent, child, xyz):
    return f"""
    <joint name="{name}" type="ball">
      <pose>{xyz} 0 0 0</pose>
      <parent>{parent}</parent>
      <child>{child}</child>
    </joint>"""


def universal(name, parent, child):
    # First axis: swing in the arm's plane. Second axis: sideways tilt.
    return f"""
    <joint name="{name}" type="universal">
      <parent>{parent}</parent>
      <child>{child}</child>
      <axis><xyz>0 1 0</xyz></axis>
      <axis2><xyz>1 0 0</xyz></axis2>
    </joint>"""


def generate(data):
    g, joints, masses = data['geometry'], data['joints'], data['masses']
    drives, half = data['drive_limits'], g['rod_spacing'] / 2
    # Effector height with all arms horizontal.
    run = g['base_radius'] + g['upper_arm_length'] - g['effector_radius']
    z_eff = g['motor_axis_height'] - math.sqrt(g['forearm_length']**2 - run**2)
    lean = math.asin(run / g['forearm_length'])  # forearm from vertical, in the arm's plane
    grey, dark = '0.75 0.77 0.8', '0.08 0.08 0.09'
    out = [link('base_link', '0 0 0 0 0 0', masses['base_plate'], [('base_plate', grey)])]
    joint_xml = ["""
    <joint name="world_joint" type="fixed">
      <parent>world</parent>
      <child>base_link</child>
    </joint>"""]
    # The studs are taken out of the effector's mass and inertia, so the total stays the CAD value.
    stud, body = masses['ball_stud'], dict(masses['effector'])
    r2 = g['effector_radius']**2 + half**2
    body['mass'] = round(body['mass'] - 6 * stud, 9)
    body['inertia'] = [float(fmt(i - 6 * stud * k)) for i, k in
                       zip(body['inertia'], (r2 / 2, r2 / 2, r2))]
    small = {'mass': stud, 'com': [0.0, 0.0, 0.0], 'inertia': [1e-6, 1e-6, 1e-6]}
    out.append(link('effector', f'0 0 {fmt(z_eff)} 0 0 0', body, [('effector', grey)]))
    welds = []
    for i, az in enumerate(g['arm_azimuths']):
        n, c, s = i + 1, math.cos(az), math.sin(az)
        out.append(link(
            f'arm_{n}', f"{fmt(g['base_radius'] * c, g['base_radius'] * s, g['motor_axis_height'])}"
            f' 0 0 {fmt(az)}', masses['upper_arm'], [('upper_arm', dark)]))
        joint_xml.append(revolute(
            joints['arm_names'][i], 'base_link', f'arm_{n}', '0 1 0',
            joints['arm_lower'], joints['arm_upper'], drives['arm']))
        for side, sign in (('a', 1), ('b', -1)):
            r = g['base_radius'] + g['upper_arm_length']
            x, y = r * c - sign * half * s, r * s + sign * half * c
            rod = f'rod_{n}{side}'
            out.append(link(
                rod, f"{fmt(x, y, g['motor_axis_height'])} 0 {fmt(lean)} {fmt(az)}",
                masses['forearm_rod'], [('forearm_rod', dark)], mirror=sign < 0))
            joint_xml.append(universal(f'elbow_{n}{side}', f'arm_{n}', rod))
            ex, ey = g['effector_radius'], sign * half
            name = f'stud_{n}{side}'
            out.append(link(name, fmt(ex * c - ey * s, ex * s + ey * c, z_eff) + ' 0 0 0', small, []))
            joint_xml.append(ball(f'wrist_{n}{side}', rod, name, '0 0 0'))
            welds.append(name)
    joint_xml.append(f"""
    <joint name="effector_mount" type="fixed">
      <parent>{welds[0]}</parent>
      <child>effector</child>
    </joint>""")
    weld_xml = ''.join(f"""
      <weld><parent>effector</parent><child>{name}</child></weld>""" for name in welds[1:])
    # The collision shape ends 2 mm above the tip, so that a held item does not push against it.
    tip = f"""
      <collision name="cup">
        <pose>0 0 {fmt(-g['tool_length'] + 0.007)} 0 0 0</pose>
        <geometry><cylinder><radius>0.015</radius><length>0.01</length></cylinder></geometry>
      </collision>"""
    out.append(link('tool_link', f'0 0 {fmt(z_eff)} 0 0 0', masses['tool'],
                    [('tool_flange', grey), ('vacuum_cup', '0.18 0.5 0.82')], tip))
    joint_xml.append(revolute(joints['tool_name'], 'effector', 'tool_link', '0 0 1',
                              joints['tool_lower'], joints['tool_upper'], drives['tool']))
    return f"""<?xml version="1.0"?>
<!-- GENERATED by scripts/generate_sdf.py from config/delta_geometry.yaml. Do not edit. -->
<sdf version="1.11">
  <model name="delta">{''.join(out)}{''.join(joint_xml)}
    <plugin filename="delta_loop_closure" name="delta_description::LoopClosure">
      <error_reduction>{LOOP_ERROR_REDUCTION}</error_reduction>{weld_xml}
    </plugin>
  </model>
</sdf>
"""


if __name__ == '__main__':
    source = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE / 'config' / 'delta_geometry.yaml'
    target = Path(sys.argv[2]) if len(sys.argv) > 2 else HERE / 'sdf' / 'delta.sdf'
    target.write_text(generate(yaml.safe_load(source.read_text())))
