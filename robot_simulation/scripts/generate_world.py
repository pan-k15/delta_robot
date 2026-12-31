#!/usr/bin/env python3
"""Generate worlds/delta_cell.sdf from config/cell.yaml and the robot's geometry file.

Usage: generate_world.py <delta_geometry.yaml> [output.sdf]
"""
import math
from pathlib import Path
import sys

import yaml

HERE = Path(__file__).resolve().parents[1]
STEEL, BRACE, GREY = '0.13 0.15 0.19', '0.30 0.36 0.44', '0.60 0.62 0.65'


def num(*values):
    return ' '.join(f'{round(v, 6) + 0.0:g}' for v in values)


def material(rgb, alpha=1.0):
    # Transparent parts must also be marked so, or the camera and the depth image see them solid.
    clear = f'<transparency>{1 - alpha:g}</transparency>' if alpha < 1 else ''
    return clear, (f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>'
                   '<specular>0.1 0.1 0.1 1</specular></material>')


def box(name, center, size, rgb, alpha=1.0, solid=True, rpy=(0, 0, 0), surface=''):
    clear, mat = material(rgb, alpha)
    geometry = f'<geometry><box><size>{num(*size)}</size></box></geometry>'
    pose = f'<pose>{num(*center, *rpy)}</pose>'
    out = f'\n      <visual name="{name}">{pose}{geometry}{clear}{mat}</visual>'
    if solid:
        out += f'\n      <collision name="{name}_hull">{pose}{geometry}{surface}</collision>'
    return out


def beam(name, a, b, width, rgb):
    """Square bar between two points, for looks only."""
    d = [q - p for p, q in zip(a, b)]
    length = math.dist(a, b)
    pitch, yaw = -math.asin(d[2] / length), math.atan2(d[1], d[0])
    middle = [(p + q) / 2 for p, q in zip(a, b)]
    return box(name, middle, (length, width, width), rgb, solid=False, rpy=(0, pitch, yaw))


def static(name, body, extra=''):
    return f"""
    <model name="{name}">
      <static>true</static>
      <link name="link">{body}
      </link>{extra}
    </model>"""


def frame(c):
    f, out = c['frame'], ''
    x, y, p, top, mid, low = (f[k] for k in ('x', 'y', 'profile', 'top', 'middle', 'bottom'))
    foot = c['floor']
    for i, (sx, sy) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
        out += box(f'post_{i}', (sx * x, sy * y, (top + foot) / 2), (p, p, top - foot), STEEL)
    for j, z in enumerate((top, mid, low)):
        for i, s in enumerate((-1, 1)):
            out += box(f'rail_x{j}{i}', (0, s * y, z), (2 * x, p, p), STEEL)
            out += box(f'rail_y{j}{i}', (s * x, 0, z), (p, 2 * y, p), STEEL)
    for i, s in enumerate((-1, 1)):
        out += box(f'hanger_{i}', (s * 0.045, 0, top), (p, 2 * y, p), STEEL)
        for j, t in enumerate((-1, 1)):
            out += beam(f'brace_x{i}{j}', (t * x, s * y, -0.13), (t * 0.12, s * y, top), 0.04, BRACE)
            out += beam(f'brace_y{i}{j}', (s * x, t * y, -0.13), (s * x, t * 0.02, top), 0.04, BRACE)
    column = 0.1937
    out += (f'\n      <visual name="column"><pose>{num(0, 0, 0.14)} 0 0 0</pose><geometry><cylinder>'
            f'<radius>{num(column / 2)}</radius><length>0.24</length></cylinder></geometry>'
            f'{material(BRACE)[1]}</visual>')
    return static('frame', out)


def guards(c, belt_top):
    f, d, out = c['frame'], c['door'], ''
    glass, a = '0.65 0.80 0.88', 0.25
    x, y, top, mid = f['x'], f['y'], f['top'] - 0.04, f['middle'] + 0.04
    out += box('back', (0, y, (top + mid) / 2), (2 * x - 0.08, 0.005, top - mid), glass, a)
    out += box('front', (0, -y, (top + d['top']) / 2), (2 * x - 0.08, 0.005, top - d['top']), glass, a)
    low = belt_top + 0.13  # opening for the items
    for i, s in enumerate((-1, 1)):
        out += box(f'side_{i}', (s * x, 0, (top + low) / 2), (0.005, 2 * y - 0.08, top - low), glass, a)
    return static('guards', out)


def door(c):
    d = c['door']
    w, h = d['width'], d['top'] - d['bottom']
    yellow = '0.85 0.60 0.05'
    body = box('glass', (w / 2, 0, 0), (w, 0.005, h), '0.65 0.80 0.88', 0.25)
    for i, z in enumerate((-h / 2, h / 2)):
        body += box(f'bar_{i}', (w / 2, 0, z), (w, 0.02, 0.03), yellow, solid=False)
    for i, q in enumerate((0.015, w - 0.015)):
        body += box(f'side_{i}', (q, 0, 0), (0.03, 0.02, h), yellow, solid=False)
    return f"""
    <model name="door">
      <pose>{num(*d['hinge'], (d['top'] + d['bottom']) / 2, 0, 0, 0)}</pose>
      <link name="link">
        <inertial>
          <pose>{num(w / 2, 0, 0, 0, 0, 0)}</pose><mass>6</mass>
          <inertia><ixx>0.16</ixx><iyy>0.70</iyy><izz>0.54</izz></inertia>
        </inertial>{body}
      </link>
      <joint name="hinge" type="revolute">
        <parent>world</parent><child>link</child>
        <axis><xyz>0 0 1</xyz><limit><lower>-1.8</lower><upper>0</upper></limit></axis>
      </joint>
      <plugin filename="gz-sim-joint-position-controller-system"
              name="gz::sim::systems::JointPositionController">
        <joint_name>hinge</joint_name>
        <topic>/cell/door/command</topic>
        <use_velocity_commands>true</use_velocity_commands>
        <cmd_max>2.0</cmd_max>
      </plugin>
      <plugin filename="gz-sim-joint-state-publisher-system"
              name="gz::sim::systems::JointStatePublisher">
        <topic>/cell/door/state</topic>
      </plugin>
    </model>"""


def conveyor(c, g):
    b, top, width = c['belt'], g['conveyor']['belt_top'], g['conveyor']['belt_width']
    length, middle = b['end'] - b['start'], (b['end'] + b['start']) / 2
    friction = ('<surface><friction><ode><mu>0.8</mu><mu2>0.8</mu2><fdir1>0 1 0</fdir1></ode>'
                '</friction></surface>')
    body = box('belt', (0, 0, -0.03), (length, width, 0.06), '0.11 0.33 0.24', surface=friction)
    for i, s in enumerate((-1, 1)):
        body += box(f'rail_{i}', (0, s * (width / 2 + 0.004), -0.06), (length, 0.008, 0.09), GREY, solid=False)
        for j, t in enumerate((-1, 1)):
            z = (c['floor'] - top - 0.06) / 2
            body += box(f'leg_{i}{j}', (t * (length / 2 - 0.15), s * (width / 2 - 0.02), z),
                        (0.04, 0.04, -2 * z - 0.06), GREY, solid=False)
    # The belt link has the belt surface as its origin, turned to the travel direction.
    return f"""
    <model name="conveyor">
      <static>true</static>
      <pose>{num(middle, 0, top, 0, 0, g['conveyor']['direction'])}</pose>
      <link name="belt">{body}
      </link>
      <plugin filename="gz-sim-track-controller-system" name="gz::sim::systems::TrackController">
        <link>belt</link>
        <velocity_topic>/cell/conveyor/command</velocity_topic>
        <odometry_topic>/cell/conveyor/odometry</odometry_topic>
        <odometry_publish_frequency>200</odometry_publish_frequency>
        <min_velocity>0</min_velocity><max_velocity>0.5</max_velocity>
        <min_acceleration>-{b['max_acceleration']}</min_acceleration>
        <max_acceleration>{b['max_acceleration']}</max_acceleration>
      </plugin>
    </model>"""


def bins(c):
    b, out = c['bins'], ''
    (sx, sy), t = b['size'], 0.003
    height = b['rim'] - b['floor']
    colors = ('0.55 0.20 0.18', '0.20 0.45 0.22', '0.20 0.27 0.55')
    for (name, (x, y)), rgb in zip(b['centers'].items(), colors):
        body = box('floor', (x, y, b['floor'] - t / 2), (sx + 2 * t, sy + 2 * t, t), rgb)
        z = b['floor'] + height / 2
        for i, s in enumerate((-1, 1)):
            body += box(f'wall_x{i}', (x + s * (sx + t) / 2, y, z), (t, sy + 2 * t, height), rgb)
            body += box(f'wall_y{i}', (x, y + s * (sy + t) / 2, z), (sx, t, height), rgb)
        body += box('stand', (x, y, (b['floor'] + c['floor']) / 2),
                    (0.05, 0.05, b['floor'] - c['floor'] - 0.01), GREY, solid=False)
        out += static(name, body)
    return out


def camera(c):
    k = c['camera']
    x, y, z = k['position']
    body = box('housing', (0, 0, 0.04), (0.06, 0.06, 0.05), '0.1 0.1 0.12', solid=False)
    # Looking down with the image's x axis along the belt.
    sensor = f"""
      <sensor name="camera" type="rgbd_camera">
        <pose>0 0 0 0 {num(math.pi / 2)} {num(math.pi / 2)}</pose>
        <topic>camera</topic>
        <update_rate>{k['rate']}</update_rate>
        <always_on>true</always_on>
        <camera>
          <horizontal_fov>{k['field_of_view']}</horizontal_fov>
          <image><width>{k['width']}</width><height>{k['height']}</height><format>R8G8B8</format></image>
          <clip><near>0.1</near><far>2.0</far></clip>
        </camera>
      </sensor>"""
    return static('camera', body + sensor).replace(
        '<static>true</static>', f'<static>true</static><pose>{num(x, y, z, 0, 0, 0)}</pose>')


def generate(cell, geometry):
    top = geometry['conveyor']['belt_top']
    systems = ''.join(f"""
    <plugin filename="gz-sim-{file}-system" name="gz::sim::systems::{name}">{extra}</plugin>"""
                      for file, name, extra in (
                          ('physics', 'Physics', ''), ('user-commands', 'UserCommands', ''),
                          ('scene-broadcaster', 'SceneBroadcaster',
                           '<dynamic_pose_hertz>100</dynamic_pose_hertz>'),
                          ('sensors', 'Sensors', '<render_engine>ogre2</render_engine>')))
    floor = box('floor', (0, 0, cell['floor'] - 0.05), (6, 6, 0.1), '0.45 0.46 0.48')
    return f"""<?xml version="1.0"?>
<!-- GENERATED by scripts/generate_world.py from config/cell.yaml. Do not edit. -->
<sdf version="1.11">
  <world name="delta_cell">
    <physics name="1kHz" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>{systems}
    <gravity>0 0 -9.81</gravity>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient><background>0.85 0.88 0.92 1</background>
      <shadows>false</shadows>
    </scene>
    <light type="directional" name="lamp">
      <pose>0 0 3 0 0 0</pose>
      <diffuse>0.7 0.7 0.7 1</diffuse><specular>0.1 0.1 0.1 1</specular>
      <direction>-0.2 0.15 -1</direction><cast_shadows>false</cast_shadows>
    </light>{static('floor', floor)}{frame(cell)}{guards(cell, top)}{door(cell)}{conveyor(cell, geometry)}{bins(cell)}{camera(cell)}
  </world>
</sdf>
"""


if __name__ == '__main__':
    target = Path(sys.argv[2]) if len(sys.argv) > 2 else HERE / 'worlds' / 'delta_cell.sdf'
    target.write_text(generate(yaml.safe_load((HERE / 'config' / 'cell.yaml').read_text()),
                               yaml.safe_load(Path(sys.argv[1]).read_text())))
