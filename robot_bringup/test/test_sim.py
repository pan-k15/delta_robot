"""The cell in Gazebo: belt, encoder, vacuum, bins, tray, door and camera, without vision or sorting.

Goals are made from the true item poses, so this tests motion, vacuum and physics only.
"""
import csv
import math
import os
from pathlib import Path
import tempfile
import threading
import time
import unittest

from ament_index_python.packages import get_package_share_directory as share
import launch
import launch_testing.actions
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from robot_interfaces.action import PickPlace
from robot_interfaces.msg import ConveyorState, DetectedItemArray
from robot_interfaces.srv import SetConveyorSpeed
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
import yaml

RESULTS = Path(tempfile.mkdtemp(prefix='delta_sim_'))
CELL = yaml.safe_load((Path(share('robot_simulation')) / 'config' / 'cell.yaml').read_text())
BELT_TOP = -0.550
CLEAR = 0.09  # lift; the sideways move starts at half of it, above items of 45 mm


def generate_test_description():
    os.environ['ROS_DOMAIN_ID'] = str(60 + os.getpid() % 40)  # apart from a running cell
    os.environ['GZ_PARTITION'] = f'test_sim_{os.getpid()}'  # apart from any other Gazebo
    return launch.LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            str(Path(share('robot_bringup')) / 'launch' / 'sim.launch.py'),
            launch_arguments={'gui': 'false', 'autostart': 'false', 'belt_speed': '0.0',
                              'rate': '1.5', 'tasks': 'false', 'results_dir': str(RESULTS)}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wait(future, timeout=30.0):
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    assert done.wait(timeout), 'timed out'
    return future.result()


class TestSim(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = node = rclpy.create_node(
            'test_sim', parameter_overrides=[rclpy.Parameter('use_sim_time', value=True)])
        cls.items, cls.belt, cls.door, cls.door_at, cls.images = {}, None, None, 0.0, {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(DetectedItemArray, 'cell/items', cls.on_items, 10)
        node.create_subscription(
            ConveyorState, 'conveyor/state', cls.on_belt, qos_profile_sensor_data)
        node.create_subscription(Bool, 'cell/door_open', cls.on_door, latched)
        for name in ('image', 'depth_image'):
            node.create_subscription(
                Image, f'camera/{name}', lambda m, n=name: cls.images.__setitem__(n, m), 5)
        cls.pick = ActionClient(node, PickPlace, 'pick_place')
        cls.services = {
            'speed': node.create_client(SetConveyorSpeed, 'conveyor/set_speed'),
            'run': node.create_client(SetBool, 'cell/run_items'),
            'tray': node.create_client(SetBool, 'cell/tray'),
            'door': node.create_client(SetBool, 'cell/open_door')}
        cls.executor = SingleThreadedExecutor()
        cls.executor.add_node(node)
        threading.Thread(target=cls.executor.spin, daemon=True).start()
        assert cls.pick.wait_for_server(timeout_sec=30.0)
        end = time.monotonic() + 30
        while time.monotonic() < end and not (
                cls.belt and node.count_subscribers('arm_controller/joint_trajectory')):
            time.sleep(0.1)
        time.sleep(1.0)
        cls.tried = set()

    @classmethod
    def tearDownClass(cls):
        cls.executor.shutdown()
        rclpy.shutdown()

    @classmethod
    def on_items(cls, msg):
        cls.items = {i.item_id: i for i in msg.items}

    @classmethod
    def on_belt(cls, msg):
        cls.belt = msg

    @classmethod
    def on_door(cls, msg):
        if msg.data != cls.door:
            cls.door, cls.door_at = msg.data, cls.now()

    @classmethod
    def now(cls):
        return cls.node.get_clock().now().nanoseconds * 1e-9

    def sleep(self, seconds):
        end = self.now() + seconds
        while self.now() < end:
            time.sleep(0.002)

    def call(self, name, value):
        client = self.services[name]
        assert client.wait_for_service(timeout_sec=10)
        request = client.srv_type.Request()
        setattr(request, 'speed' if name == 'speed' else 'data', value)
        self.assertTrue(wait(client.call_async(request)).success)

    def candidate(self):
        """Return the most downstream item that fits under the cup and is still reachable."""
        good = [i for i in self.items.values()
                if i.item_id not in self.tried and min(i.size.x, i.size.y) >= 0.034 and
                -1.0 < i.pose.position.x < 0.1 and i.pose.position.z > BELT_TOP]
        return max(good, key=lambda i: i.pose.position.x, default=None)

    def transfer(self, item, place, yaw=None):
        self.tried.add(item.item_id)
        g = PickPlace.Goal(item_id=item.item_id, payload=0.5, lift=CLEAR, pick_on_moving_belt=True,
                           item_width=min(item.size.x, item.size.y))
        g.pick_pose.header = item.header
        g.pick_pose.pose = item.pose
        g.place_pose.header.frame_id = 'base_link'
        g.place_pose.pose.position.x, g.place_pose.pose.position.y = map(float, place[:2])
        g.place_pose.pose.position.z = float(place[2] + item.size.z)
        turn = yaw_of(item.pose.orientation) if yaw is None else yaw
        g.place_pose.pose.orientation.z = math.sin(turn / 2)
        g.place_pose.pose.orientation.w = math.cos(turn / 2)
        handle = wait(self.pick.send_goal_async(g))
        self.assertTrue(handle.accepted)
        return wait(handle.get_result_async()).result

    def test_1_belt_and_encoder(self):
        self.call('run', True)
        for speed in (0.1, 0.25, 0.5):
            self.call('speed', speed)
            self.sleep(3.0)
            first, start = dict(self.items), self.belt
            self.sleep(1.0)
            last, end = dict(self.items), self.belt
            encoder = (end.position - start.position) / (
                (end.header.stamp.sec - start.header.stamp.sec) +
                (end.header.stamp.nanosec - start.header.stamp.nanosec) * 1e-9)
            real = [(last[k].pose.position.x - first[k].pose.position.x) / (
                (last[k].header.stamp.sec - first[k].header.stamp.sec) +
                (last[k].header.stamp.nanosec - first[k].header.stamp.nanosec) * 1e-9)
                for k in first if k in last]
            print(f'belt {speed} m/s: encoder {encoder:.4f}, items {np.mean(real):.4f} m/s '
                  f'({len(real)} items)')
            self.assertAlmostEqual(encoder, speed, delta=0.002)
            self.assertAlmostEqual(np.mean(real), speed, delta=0.003)

    def test_2_pick_from_the_moving_belt(self):
        self.call('run', True)
        goals = {}
        for speed in (0.1, 0.25, 0.5):
            self.call('speed', speed)
            self.sleep(1.5)
            begin, results = self.now(), []
            while self.now() - begin < 12.0:
                item = self.candidate()
                if item is None:
                    time.sleep(0.005)
                    continue
                name = f'bin_{len(results) % 3 + 1}'
                r = self.transfer(item, [*CELL['bins']['centers'][name], -0.545])
                results.append(r)
                if r.success:
                    goals[item.item_id] = name
            ok = sum(r.success for r in results)
            print(f'belt {speed} m/s: {ok} of {len(results)} picks, '
                  f'{ok / (self.now() - begin) * 60:.0f} per minute, failures: '
                  f'{[r.failure.message for r in results if not r.success]}')
            self.assertGreater(len(results), 4)
            self.assertGreaterEqual(ok, len(results) - 1)
        self.sleep(3.0)
        with next(RESULTS.glob('items_*.csv')).open() as f:
            ended = {row['item']: row['ended_in'] for row in csv.DictReader(f)}
        wrong = {k: (v, ended.get(k)) for k, v in goals.items() if ended.get(k) != v}
        print(f'{len(goals) - len(wrong)} of {len(goals)} placed items ended in their bin {wrong}')
        self.assertFalse(wrong)

    def test_3_tray_accuracy(self):
        self.call('run', True)
        self.call('speed', 0.25)
        self.call('tray', True)
        x0, y0 = CELL['bins']['centers'][CELL['tray']['bin']]
        errors = []
        slots = [(-0.07, 0.03), (0.0, 0.03), (0.07, 0.03), (-0.07, -0.035), (0.0, -0.035)]
        while slots:
            item = self.candidate()
            if item is None or max(item.size.x, item.size.y) > 0.062 or item.size.z > 0.045:
                if item is not None:
                    self.tried.add(item.item_id)
                time.sleep(0.005)
                continue
            target = (x0 + slots[0][0], y0 + slots[0][1], CELL['tray']['floor'] + 0.0005)
            r = self.transfer(item, target, yaw=0.0)
            if not r.success:
                print('tray:', r.failure.message)
                continue
            slots.pop(0)
            self.sleep(0.5)
            p = self.items[item.item_id].pose
            errors.append((p.position.x - target[0], p.position.y - target[1],
                           yaw_of(p.orientation)))
        e = np.abs(np.array(errors))
        print('tray errors x, y [mm], yaw [deg]:',
              *(f'({a * 1e3:.2f}, {b * 1e3:.2f}, {math.degrees(c):.2f})' for a, b, c in errors))
        self.assertLess(e[:, :2].max(), 0.003)
        self.assertLess(e[:, 2].max(), math.radians(3))
        self.call('tray', False)

    def test_4_door_switch(self):
        self.assertFalse(self.door)
        begin = self.now()
        self.call('door', True)
        self.sleep(1.0)
        self.assertTrue(self.door)
        print(f'door switch reports {(self.door_at - begin) * 1e3:.0f} ms after the push')
        self.call('door', False)
        self.sleep(1.5)
        self.assertFalse(self.door)

    def test_5_camera_sees_the_items(self):
        self.call('run', True)
        self.call('speed', 0.25)
        self.sleep(3.0)
        image, depth = self.images['image'], self.images['depth_image']
        self.assertEqual((image.width, image.height, image.encoding),
                         (CELL['camera']['width'], CELL['camera']['height'], 'rgb8'))
        d = np.frombuffer(depth.data, np.float32).reshape(depth.height, depth.width)
        belt = np.median(d)
        print(f'camera: belt at {belt:.4f} m, expected '
              f'{CELL["camera"]["position"][2] - BELT_TOP:.4f} m')
        self.assertAlmostEqual(belt, CELL['camera']['position'][2] - BELT_TOP, delta=0.001)
        if 'SAVE_IMAGES' in os.environ:
            np.savez(os.environ['SAVE_IMAGES'], depth=d, rgb=np.frombuffer(
                image.data, np.uint8).reshape(image.height, image.width, 3))
