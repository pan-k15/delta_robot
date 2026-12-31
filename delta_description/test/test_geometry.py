"""The work zone in the geometry file is reachable within the joint and ball-joint limits."""
from pathlib import Path

import numpy as np
import yaml

DATA = yaml.safe_load(
    (Path(__file__).parents[1] / 'config' / 'delta_geometry.yaml').read_text())


def solve(points):
    """Return arm angles and ball-joint angles, both (N, 3), for cup tip points (N, 3)."""
    g = DATA['geometry']
    upper, lower = g['upper_arm_length'], g['forearm_length']
    theta, ball = [], []
    for az in g['arm_azimuths']:
        x = points[:, 0] * np.cos(az) + points[:, 1] * np.sin(az)
        y = -points[:, 0] * np.sin(az) + points[:, 1] * np.cos(az)
        out = x + g['effector_radius'] - g['base_radius']
        down = g['motor_axis_height'] - (points[:, 2] + g['tool_length'])
        reach = np.hypot(out, down)
        cos_a = (reach**2 + upper**2 - (lower**2 - y**2)) / (2 * upper * reach)
        with np.errstate(invalid='ignore'):
            theta.append(np.arctan2(down, out) - np.arccos(cos_a))
        ball.append(np.arcsin(np.abs(y) / lower))
    return np.stack(theta, 1), np.stack(ball, 1)


def zone_boundary():
    z = DATA['work_zone']
    a, h = np.meshgrid(np.radians(np.arange(360)), np.linspace(z['bottom'], z['top'], 51))
    wall = np.stack([z['radius'] * np.cos(a), z['radius'] * np.sin(a), h], -1).reshape(-1, 3)
    r, a, h = np.meshgrid(np.linspace(0, z['radius'], 64), np.radians(np.arange(0, 360, 2)),
                          [z['bottom'], z['top']])
    caps = np.stack([r * np.cos(a), r * np.sin(a), h], -1).reshape(-1, 3)
    return np.vstack([wall, caps])


def test_zone_is_within_limits():
    theta, ball = solve(zone_boundary())
    joints = DATA['joints']
    assert not np.isnan(theta).any()
    assert theta.min() >= joints['arm_lower'] and theta.max() <= joints['arm_upper']
    assert ball.max() <= joints['ball_joint_max']


def test_known_pose():
    # Home pose in the CAD assembly: effector 0.370 m below the plate, arms at 18.706 deg.
    tip = np.array([[0.0, 0.0, -0.370 - DATA['geometry']['tool_length']]])
    assert np.allclose(np.degrees(solve(tip)[0]), 18.7061, atol=1e-3)


def test_room_above_belt():
    zone = DATA['work_zone']
    assert zone['top'] - DATA['conveyor']['belt_top'] >= 0.080 + 0.025
    assert zone['bottom'] <= DATA['conveyor']['belt_top'] + 0.020  # shortest item, 20 mm
