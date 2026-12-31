"""Keeps one entry per item while it moves with the belt, however often the camera sees it."""
from bisect import bisect_left
from collections import Counter
from dataclasses import dataclass, field
import math


class Belt:
    """Encoder history: where the belt was at any recent time."""

    def __init__(self):
        self.times, self.positions, self.speed = [], [], 0.0

    def add(self, t, position, speed):
        if self.times and t <= self.times[-1]:
            return
        self.times.append(t)
        self.positions.append(position)
        self.speed = speed
        if len(self.times) > 6000:
            del self.times[:3000], self.positions[:3000]

    @property
    def now(self):
        """Time of the newest encoder sample; None before the first."""
        return self.times[-1] if self.times else None

    def at(self, t):
        """Return the belt travel at time t; None before the first sample."""
        if not self.times or t < self.times[0]:
            return None
        i = bisect_left(self.times, t)
        if i == len(self.times):
            return self.positions[-1] + self.speed * (t - self.times[-1])
        if self.times[i] == t:
            return self.positions[i]
        t0, t1 = self.times[i - 1], self.times[i]
        p0, p1 = self.positions[i - 1], self.positions[i]
        return p0 + (p1 - p0) * (t - t0) / (t1 - t0)


@dataclass
class Track:
    item_id: str
    offset: float   # x minus belt travel: constant while the item lies on the belt [m]
    y: float
    z: float        # top face
    yaw: float
    size: tuple     # along its own x and y, and height
    first_seen: float
    sightings: int = 1
    votes: Counter = field(default_factory=Counter)
    done: bool = False
    gone: bool = False  # picked, so no longer on the belt

    @property
    def item_class(self):
        return self.votes.most_common(1)[0][0]

    @property
    def width(self):
        return min(self.size[:2])


def same_rectangle(yaw, size, reference):
    """Describe a rectangle by the one of its four equal yaw angles closest to a reference."""
    best = None
    for quarter in range(4):
        angle = math.remainder(yaw + quarter * math.pi / 2 - reference, 2 * math.pi)
        if best is None or abs(angle) < abs(best[0]):
            best = (angle, size[::-1] if quarter % 2 else size)
    return reference + best[0], best[1]


class Tracker:

    def __init__(self, same_item=0.020):
        self.same_item = same_item  # m; items are at least a belt gap apart
        self.tracks = []
        self.count = 0

    def update(self, belt_travel, t, item_class, x, y, z, yaw, size):
        """Add one sighting; returns its track."""
        offset = x - belt_travel
        near = [k for k in self.tracks if math.hypot(k.offset - offset, k.y - y) < self.same_item]
        if not near:
            self.count += 1
            track = Track(f'item_{self.count:05d}', offset, y, z, yaw, tuple(size), t)
            self.tracks.append(track)
        else:
            track = min(near, key=lambda k: math.hypot(k.offset - offset, k.y - y))
            track.sightings += 1
            n = track.sightings
            yaw, flat = same_rectangle(yaw, tuple(size[:2]), track.yaw)
            new = (offset, y, z, yaw, *flat, size[2])
            old = (track.offset, track.y, track.z, track.yaw, *track.size)
            mean = [a + (b - a) / n for a, b in zip(old, new)]
            track.offset, track.y, track.z, track.yaw = mean[:4]
            track.size = tuple(mean[4:])
        track.votes[item_class] += 1
        return track

    def forget(self, belt_travel, beyond):
        """Drop tracks that are past x = beyond."""
        self.tracks = [k for k in self.tracks if k.offset + belt_travel < beyond]
