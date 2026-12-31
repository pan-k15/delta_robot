"""robot_state_publisher and delta_tf together give one connected, correct TF tree."""
import math
import os
from pathlib import Path
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import rclpy
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker
import xacro

ROOT = Path(__file__).parents[1]
GEOMETRY = str(ROOT / 'config' / 'delta_geometry.yaml')


def generate_test_description():
    os.environ['ROS_DOMAIN_ID'] = str(60 + os.getpid() % 40)  # apart from a running cell
    urdf = xacro.process_file(str(ROOT / 'urdf' / 'delta.urdf.xacro'),
                              mappings={'geometry_file': GEOMETRY}).toxml()
    return launch.LaunchDescription([
        launch_ros.actions.Node(package='robot_state_publisher', executable='robot_state_publisher',
                                parameters=[{'robot_description': urdf}]),
        launch_ros.actions.Node(package='delta_description', executable='delta_tf',
                                parameters=[{'geometry_file': GEOMETRY}]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestDeltaTf(unittest.TestCase):

    def test_home_pose(self):
        rclpy.init()
        node = rclpy.create_node('test_delta_tf')
        buffer = Buffer()
        TransformListener(buffer, node)
        markers = []
        node.create_subscription(Marker, 'forearms', markers.append, 10)
        fixed = []
        node.create_subscription(
            TFMessage, '/tf_static', lambda m: fixed.extend(t.child_frame_id for t in m.transforms),
            QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        pub = node.create_publisher(JointState, 'joint_states', 10)
        angle = math.radians(18.706098846)  # CAD home pose: effector 0.370 m below the plate
        end = time.monotonic() + 15.0
        while time.monotonic() < end:
            msg = JointState(name=['tool_joint', 'arm_3_joint', 'arm_1_joint', 'arm_2_joint'],
                             position=[math.pi / 2, angle, angle, angle])
            msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)
            if markers and fixed and all(buffer.can_transform('base_link', f, Time())
                               for f in ('cup_tip', 'arm_1', 'arm_2', 'arm_3')):
                break
        self.assertIn('cup_tip', fixed)
        self.assertNotIn('effector', fixed)  # delta_tf is the only source of this transform
        tip = buffer.lookup_transform('base_link', 'cup_tip', Time()).transform
        self.assertAlmostEqual(tip.translation.x, 0.0, places=6)
        self.assertAlmostEqual(tip.translation.y, 0.0, places=6)
        self.assertAlmostEqual(tip.translation.z, -0.425, places=6)
        self.assertAlmostEqual(tip.rotation.z, math.sin(math.pi / 4), places=6)
        points = markers[-1].points
        self.assertEqual(len(points), 12)
        for a, b in zip(points[::2], points[1::2]):
            self.assertAlmostEqual(math.dist((a.x, a.y, a.z), (b.x, b.y, b.z)), 0.55, places=6)
        # The elbow end of a rod sits where the URDF puts the upper arm's end: +Z down is positive.
        self.assertAlmostEqual(points[0].z, 0.145 - 0.25 * math.sin(angle), places=6)
        self.assertLess(points[0].z, 0.145)
        node.destroy_node()
        rclpy.shutdown()
