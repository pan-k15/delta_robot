import math

import numpy as np
import pytest
from robot_tasks.tracking import Belt, same_rectangle, Tracker


def test_belt_interpolates_and_predicts():
    belt = Belt()
    assert belt.now is None and belt.at(1.0) is None
    for i in range(11):
        belt.add(i * 0.1, i * 0.05, 0.5)
    assert belt.at(0.25) == pytest.approx(0.125)
    assert belt.at(1.1) == pytest.approx(0.55)
    assert belt.at(-0.1) is None


@pytest.mark.parametrize('speed', [0.1, 0.25, 0.5])
def test_every_item_is_counted_once(speed):
    rng = np.random.default_rng(1)
    items = [(-0.06 * i, rng.uniform(-0.09, 0.09), rng.uniform(-3, 3)) for i in range(40)]
    tracker = Tracker()
    for k in range(int((0.06 * 40 + 0.5) / speed * 20)):
        t = k / 20
        for offset, y, yaw in items:
            x = offset + speed * t
            if 0.0 < x < 0.35:
                turn = rng.integers(4)
                size = (0.04, 0.03, 0.05)
                if turn % 2:
                    size = (0.03, 0.04, 0.05)
                noise = rng.normal(0, 3e-4, 3)
                tracker.update(speed * t, t, 'a', x + noise[0], y + noise[1], -0.5,
                               yaw + turn * math.pi / 2 + noise[2], size)
    assert len(tracker.tracks) == len(items)
    for track, (offset, y, yaw) in zip(tracker.tracks, items):
        assert math.hypot(track.offset - offset, track.y - y) < 5e-4
        angle, size = same_rectangle(yaw, (0.04, 0.03), track.yaw)
        assert abs(angle - track.yaw) < 2e-3
        assert track.size[:2] == pytest.approx(size)
