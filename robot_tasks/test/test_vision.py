"""The detector on drawn pictures of boxes and discs, seen by the calibrated camera."""
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import cv2
import numpy as np
import pytest
from robot_tasks.detector import Camera, ClassicalDetector
import yaml

HERE = Path(__file__).parents[1] / 'config'
SETTINGS = yaml.safe_load((HERE / 'tasks.yaml').read_text())['vision_node']['ros__parameters']
CALIBRATION = yaml.safe_load((HERE / 'camera.yaml').read_text())
COLORS = {'red_box': (200, 30, 20), 'green_cylinder': (25, 150, 40), 'blue_box': (25, 50, 200),
          'pack_box': (225, 165, 15)}
BELT = -0.55


def draw(items):
    """Return the images of flat-topped items (class, x, y, top z, yaw, size x, size y)."""
    camera = Camera(CALIBRATION)
    w, h = CALIBRATION['image']['width'], CALIBRATION['image']['height']
    rgb = np.full((h, w, 3), (60, 90, 80), np.uint8)
    depth = np.full((h, w), camera.position[2] - BELT, np.float32)
    v, u = np.mgrid[0:h, 0:w]
    for name, x, y, z, yaw, sx, sy in items:
        d = camera.position[2] - z
        p = camera.to_robot(np.column_stack([u.ravel() + 0.5, v.ravel() + 0.5]), np.full(u.size, d))
        dx, dy = p[:, 0] - x, p[:, 1] - y
        a = dx * math.cos(yaw) + dy * math.sin(yaw)
        b = -dx * math.sin(yaw) + dy * math.cos(yaw)
        inside = a * a + b * b < sx * sx / 4 if name == 'green_cylinder' else \
            (np.abs(a) < sx / 2) & (np.abs(b) < sy / 2)
        inside = inside.reshape(h, w)
        rgb[inside], depth[inside] = COLORS[name], d
    return rgb, depth


@pytest.fixture
def detector():
    return ClassicalDetector(Camera(CALIBRATION), BELT, 0.3, {c: SETTINGS[c] for c in COLORS},
                             SETTINGS['round_classes'])


def test_pose_size_and_class(detector):
    rng = np.random.default_rng(5)
    errors = []
    for k in range(60):
        name = list(COLORS)[k % 4]
        sx, sy = rng.uniform(0.02, 0.08, 2)
        if name == 'green_cylinder':
            sy = sx
        x, y = -0.85 + rng.uniform(-0.09, 0.09), rng.uniform(-0.08, 0.08)
        z, yaw = BELT + rng.uniform(0.02, 0.08), rng.uniform(-3, 3)
        found = detector.detect(*draw([(name, x, y, z, yaw, sx, sy)]))
        assert len(found) == 1
        f = found[0]
        assert f.item_class == name
        turn = f.yaw - yaw
        quarter = round(turn / (math.pi / 2))
        size = f.size[:2][::-1] if quarter % 2 else f.size[:2]
        errors.append([math.hypot(f.position[0] - x, f.position[1] - y), abs(f.position[2] - z),
                       *np.abs(size - (sx, sy)),
                       0.0 if name == 'green_cylinder' else abs(turn - quarter * math.pi / 2) *
                       max(sx, sy) / 2])
    worst = np.max(errors, axis=0) * 1e3
    print('worst errors [mm]: centre, height, size, size, corner by yaw:', worst.round(2))
    assert worst[0] < 0.7 and worst[1] < 0.1 and worst[2:4].max() < 1.2 and worst[4] < 1.0


def test_ignores_items_at_the_edge_of_the_picture(detector):
    half = 0.5 * 640 / CALIBRATION['focal_length'][0] * 0.5
    images = draw([('red_box', -0.85 + half, 0.0, -0.50, 0.3, 0.05, 0.05),
                   ('blue_box', -0.85, 0.05, -0.50, 0.3, 0.05, 0.05)])
    assert [f.item_class for f in detector.detect(*images)] == ['blue_box']


def test_unknown_colour_has_no_class(detector):
    rgb, depth = draw([('red_box', -0.85, 0.0, -0.50, 0.3, 0.05, 0.05)])
    grey = cv2.cvtColor(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY), cv2.COLOR_GRAY2RGB)
    assert detector.detect(grey, depth)[0].item_class == ''


def test_calibration_matches_the_simulated_camera():
    path = Path(get_package_share_directory('robot_simulation')) / 'config' / 'cell.yaml'
    camera = yaml.safe_load(path.read_text())['camera']
    focal = camera['width'] / 2 / math.tan(camera['field_of_view'] / 2)
    assert CALIBRATION['focal_length'] == pytest.approx([focal, focal], abs=0.01)
    assert CALIBRATION['position'] == pytest.approx(camera['position'])
    assert CALIBRATION['image'] == {'width': camera['width'], 'height': camera['height']}
