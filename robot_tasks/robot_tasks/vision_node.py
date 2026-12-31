"""Overhead camera images -> items with class, pose and size (camera/items)."""
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from robot_interfaces.msg import DetectedItem, DetectedItemArray
from robot_tasks.detector import Camera, DETECTORS
from sensor_msgs.msg import Image
import yaml


class VisionNode(Node):

    def __init__(self):
        super().__init__('vision_node')

        def get(name, default=None):
            return self.declare_parameter(name, default).value

        geometry = yaml.safe_load(Path(get('geometry_file', '')).read_text())['conveyor']
        camera = Camera(yaml.safe_load(Path(get('calibration_file', '')).read_text()))
        classes = {c: get(c, [0, 0, 0, 0, 0, 0]) for c in get('classes', [''])}
        self.detector = DETECTORS[get('detector', 'classical')](
            camera, geometry['belt_top'], geometry['belt_width'], classes,
            get('round_classes', ['']), get('min_height', 0.01), get('min_area', 2e-4))
        self.waiting = {}
        self.publisher = self.create_publisher(DetectedItemArray, 'camera/items', 10)
        for kind in ('image', 'depth_image'):
            self.create_subscription(
                Image, f'camera/{kind}', lambda m, k=kind: self.on_image(k, m), 5)

    def on_image(self, kind, msg):
        """Pair the colour and depth image of the same moment."""
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        pair = self.waiting.setdefault(stamp, {})
        pair[kind] = msg
        if len(pair) == 2:
            self.waiting = {k: v for k, v in self.waiting.items() if k > stamp}
            self.process(pair['image'], pair['depth_image'])
        elif len(self.waiting) > 10:
            del self.waiting[min(self.waiting)]

    def process(self, image, depth):
        begin = time.perf_counter()
        rgb = np.frombuffer(image.data, np.uint8).reshape(image.height, image.step)
        rgb = rgb[:, :3 * image.width].reshape(image.height, image.width, 3)
        if image.encoding == 'bgr8':
            rgb = rgb[:, :, ::-1]
        d = np.frombuffer(depth.data, np.float32).reshape(depth.height, depth.step // 4)
        out = DetectedItemArray()
        out.header.stamp = image.header.stamp  # when the picture was taken, not now
        out.header.frame_id = 'base_link'
        for found in self.detector.detect(rgb, d[:, :depth.width]):
            item = DetectedItem(header=out.header, item_class=found.item_class)
            p, s = item.pose, item.size
            p.position.x, p.position.y, p.position.z = map(float, found.position)
            p.orientation.z, p.orientation.w = math.sin(found.yaw / 2), math.cos(found.yaw / 2)
            s.x, s.y, s.z = map(float, found.size)
            out.items.append(item)
        self.publisher.publish(out)
        self.get_logger().debug(f'{(time.perf_counter() - begin) * 1e3:.1f} ms')


def main():
    rclpy.init()
    try:
        rclpy.spin(VisionNode())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
