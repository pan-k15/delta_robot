"""Finds items in a colour and a depth image.

To use another method, for example a neural network, subclass Detector, add it to DETECTORS and set
the `detector` parameter. Everything after this file only sees `Detection`.
"""
from abc import ABC, abstractmethod
from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass
class Detection:
    item_class: str
    position: np.ndarray  # centre of the top face in base_link [m]
    yaw: float            # rad
    size: np.ndarray      # along the item's own axes, and its height above the belt [m]


class Camera:
    """Pinhole camera with a known place in the robot frame."""

    def __init__(self, calibration):
        self.f = np.array(calibration['focal_length'], float)
        self.c = np.array(calibration['principal_point'], float)
        self.position = np.array(calibration['position'], float)
        r, p, y = calibration['rotation']
        cr, sr, cp, sp, cy, sy = (f(a) for a in (r, p, y) for f in (math.cos, math.sin))
        self.rotation = np.array([
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]])

    def to_robot(self, pixels, depth):
        """Return points [m] for pixels (n, 2) at a depth along the camera axis."""
        rays = np.column_stack([(np.asarray(pixels, float) - self.c) / self.f, np.ones(len(pixels))])
        return self.position + (rays * np.reshape(depth, (-1, 1))) @ self.rotation.T

    def height(self, depth):
        """Return z in the robot frame for every pixel of a depth image."""
        h, w = depth.shape
        a, b, c = self.rotation[2]
        u = a * (np.arange(w, dtype=np.float32) - self.c[0]) / self.f[0]
        v = b * (np.arange(h, dtype=np.float32) - self.c[1]) / self.f[1]
        return self.position[2] + depth * (u[None, :] + v[:, None] + c)


class Detector(ABC):

    @abstractmethod
    def detect(self, rgb, depth):
        """Return the Detections in an RGB image (uint8) and a depth image (float32, m)."""


class ClassicalDetector(Detector):
    """Height above the belt finds the item, its top face gives pose and size, its colour the class."""

    def __init__(self, camera, belt_top, belt_width, classes, round_classes=(), min_height=0.01,
                 min_area=2e-4):
        self.camera, self.belt_top, self.belt_width = camera, belt_top, belt_width
        self.classes, self.round_classes = classes, set(round_classes)
        self.min_height, self.min_area = min_height, min_area

    def classify(self, hsv):
        """Return the class with most matching pixels, or an empty string."""
        best, most = '', 0.5 * len(hsv)
        for name, (h0, s0, v0, h1, s1, v1) in self.classes.items():
            hue, rest = hsv[:, 0], hsv[:, 1:]
            in_hue = (hue >= h0) & (hue <= h1) if h0 <= h1 else (hue >= h0) | (hue <= h1)
            n = np.count_nonzero(in_hue & np.all((rest >= (s0, v0)) & (rest <= (s1, v1)), axis=1))
            if n > most:
                best, most = name, n
        return best

    def detect(self, rgb, depth):
        z = self.camera.height(np.nan_to_num(depth, nan=1e3, posinf=1e3, neginf=1e3))
        mask = ((z > self.belt_top + self.min_height) & (z < self.belt_top + 0.15)).astype(np.uint8)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=4)
        rows, cols = mask.shape
        found = []
        for i in range(1, count):
            x, y, w, h, area = stats[i]
            if area < 50 or x == 0 or y == 0 or x + w == cols or y + h == rows:
                continue  # noise, or not completely in view
            box = np.s_[y:y + h, x:x + w]
            inside = labels[box] == i
            top = np.percentile(z[box][inside], 90)
            face = (inside & (np.abs(z[box] - top) < 0.004)).astype(np.uint8)
            contours, _ = cv2.findContours(face, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            contour = max(contours, key=cv2.contourArea) + (x, y)
            item_class = self.classify(
                cv2.cvtColor(rgb[box][face > 0][None], cv2.COLOR_RGB2HSV)[0])
            d = float(np.median(depth[box][face > 0]))
            pixel = d / self.camera.f[0]
            if item_class in self.round_classes:
                center, radius = self.circle(face, (x, y))
                size, angle = np.array([2 * radius, 2 * radius]) * pixel, 0.0
            else:
                center, size, angle = cv2.minAreaRect(contour)
                size = (np.array(size) + 1.0) * pixel  # the contour runs through pixel centres
                angle = math.radians(angle)
            if size[0] * size[1] < self.min_area:
                continue
            # Pixel i covers i to i + 1, so its centre is at i + 0.5.
            a = np.array(center) + 0.5
            b = a + 10 * np.array([math.cos(angle), math.sin(angle)])
            p, q = self.camera.to_robot([a, b], [d, d])
            if abs(p[1]) > 0.5 * self.belt_width:
                continue
            found.append(Detection(
                item_class, p, 0.0 if item_class in self.round_classes else
                math.atan2(q[1] - p[1], q[0] - p[0]),
                np.array([size[0], size[1], p[2] - self.belt_top])))
        return found

    @staticmethod
    def circle(face, offset):
        """Return centre and radius from the area of a filled disc."""
        m = cv2.moments(face, binaryImage=True)
        center = np.array([m['m10'], m['m01']]) / m['m00'] + offset
        return center, math.sqrt(m['m00'] / math.pi)


DETECTORS = {'classical': ClassicalDetector}
