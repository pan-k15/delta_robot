"""hardware.launch.py with mock drives: homing, PickPlace with a simulated item, safety."""
import math
import os
from pathlib import Path
import threading
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory as share
from builtin_interfaces.msg import Duration, Time
from diagnostic_msgs.msg import DiagnosticStatus
import launch
import launch_testing.actions
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from robot_interfaces.action import PickPlace
from robot_interfaces.msg import ConveyorState, FailureReason
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINTS = ['arm_1_joint', 'arm_2_joint', 'arm_3_joint', 'tool_joint']
CUP_REACH = 0.002  # m: how close the cup must be to the item to hold it


def generate_test_description():
    os.environ['ROS_DOMAIN_ID'] = str(60 + os.getpid() % 40)  # apart from a running cell
    return launch.LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            str(Path(share('robot_bringup')) / 'launch' / 'hardware.launch.py'),
            launch_arguments={'mock': 'true', 'vacuum_io': 'false'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


def tip_position(q):
    """Forward kinematics by intersecting three spheres; written separately from the C++ one."""
    az = np.array([0.0, 2 * math.pi / 3, 4 * math.pi / 3])
    r = 0.15 - 0.05 + 0.25 * np.cos(q)
    c = np.stack([r * np.cos(az), r * np.sin(az), 0.145 - 0.25 * np.sin(q)], axis=1)
    a = 2 * (c[1:] - c[0])
    b = (c[1:] ** 2).sum(1) - (c[0] ** 2).sum()
    # x, y as linear functions of z, then a quadratic in z.
    inv = np.linalg.inv(a[:, :2])
    p, k = inv @ b, -inv @ a[:, 2]
    d = p - c[0, :2]
    qa, qb, qc = k @ k + 1, 2 * (k @ d) - 2 * c[0, 2], d @ d + c[0, 2] ** 2 - 0.55 ** 2
    z = (-qb - math.sqrt(qb * qb - 4 * qa * qc)) / (2 * qa)
    xy = p + k * z
    return np.array([xy[0], xy[1], z - 0.055])


class Cell:
    """Belt, item and vacuum, as far as the motion node can see them."""

    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('cell')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.belt, self.held = self.node.create_publisher(
            ConveyorState, 'conveyor/state', 10), self.node.create_publisher(
                Bool, 'vacuum/part_held', 10)
        self.safety = self.node.create_publisher(Bool, 'safety/stop', latched)
        self.node.create_subscription(Bool, 'vacuum/command', self.on_vacuum, latched)
        self.node.create_subscription(
            JointState, 'joint_states', self.on_joints, qos_profile_sensor_data)
        self.status, self.brakes_at = {}, None
        self.node.create_subscription(
            DiagnosticStatus, 'hardware/status', self.on_status, latched)
        self.raw = self.node.create_publisher(
            JointTrajectory, 'arm_controller/joint_trajectory', 10)
        self.node.create_timer(0.005, self.on_timer)
        self.client = ActionClient(self.node, PickPlace, 'pick_place')
        self.speed = self.travel = 0.0
        self.last = self.now()
        self.item = None          # position at zero belt travel
        self.vacuum = self.is_held = False
        self.pick_error = None  # smallest distance from cup to item during the pick
        self.released_at = None
        self.held_at = 0.0
        self.joints, self.moving_at = None, 0.0
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        threading.Thread(target=self.executor.spin, daemon=True).start()

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def on_timer(self):
        t = self.now()
        self.travel += self.speed * (t - self.last)
        self.last = t
        msg = ConveyorState(position=self.travel, speed=self.speed)
        msg.header.stamp = Time(sec=int(t), nanosec=int((t % 1) * 1e9))
        self.belt.publish(msg)

    def on_status(self, msg):
        self.status = {v.key: v.value for v in msg.values}
        if self.status['brakes_on'] == 'true':
            self.brakes_at = self.now()

    def on_vacuum(self, msg):
        self.vacuum = msg.data
        if not msg.data and self.is_held:
            self.is_held = False
            self.released_at = tip_position(self.joints[:3])
            self.held.publish(Bool(data=False))

    def on_joints(self, msg):
        q = np.array([msg.position[msg.name.index(n)] for n in JOINTS])
        if self.joints is not None and np.abs(q - self.joints).max() > 1e-7:
            self.moving_at = self.now()
        self.joints = q
        measuring = not self.is_held or self.now() - self.held_at < 0.02  # through the dwell
        if self.vacuum and measuring and self.item is not None:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            item = self.item + [self.travel + self.speed * (stamp - self.last), 0, 0]
            error = np.linalg.norm(tip_position(q[:3]) - item)
            self.pick_error = min(error, self.pick_error or 1.0)
            if error < CUP_REACH and not self.is_held:
                self.is_held, self.held_at = True, self.now()
                self.held.publish(Bool(data=True))

    def goal(self, pick, place, item=True, moving=False, payload=0.2, width=0.05, turn=0.0):
        self.pick_error = self.released_at = None
        travel = self.travel
        self.item = np.array(pick) - [travel, 0, 0] if item else None
        g = PickPlace.Goal(item_id='item', payload=payload, item_width=width,
                           pick_on_moving_belt=moving)
        for pose, p in ((g.pick_pose, pick), (g.place_pose, place)):
            pose.header.frame_id = 'base_link'
            pose.header.stamp = Time(sec=int(self.last), nanosec=int((self.last % 1) * 1e9))
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, p)
        g.place_pose.pose.orientation.z = math.sin(turn / 2)
        g.place_pose.pose.orientation.w = math.cos(turn / 2)
        return wait(self.client.send_goal_async(g))


def wait(future, timeout=20.0):
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    assert done.wait(timeout), 'timed out'
    return future.result()


class TestMotion(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.cell = Cell()
        assert cls.cell.client.wait_for_server(timeout_sec=20.0)
        end = time.monotonic() + 40
        while time.monotonic() < end and (
                cls.cell.joints is None or
                cls.cell.node.count_subscribers('arm_controller/joint_trajectory') == 0 or
                cls.cell.status.get('homed') != 'true'):
            time.sleep(0.1)
        time.sleep(0.5)

    @classmethod
    def tearDownClass(cls):
        cls.cell.executor.shutdown()
        rclpy.shutdown()

    def run_goal(self, *args, **kwargs):
        handle = self.cell.goal(*args, **kwargs)
        self.assertTrue(handle.accepted)
        return wait(handle.get_result_async()).result

    def test_static_pick_and_place(self):
        place = np.array([0.1525, 0.0, -0.5])
        for turn in (0.0, 1.0, math.pi):
            r = self.run_goal([-0.1525, 0.0, -0.5], place, turn=turn)
            self.assertTrue(r.success, r.failure.message)
            error = np.linalg.norm(self.cell.released_at - place)
            print(f'static: pick error {self.cell.pick_error * 1e3:.3f} mm, '
                  f'place error {error * 1e3:.3f} mm, cycle {r.cycle_time:.3f} s')
            self.assertLess(error, 0.0005)

    def test_moving_belt_with_speed_change(self):
        for speed in (0.1, 0.25, 0.5):
            for change in (1.0, 1.1):
                self.cell.speed = speed
                time.sleep(0.2)
                handle = self.cell.goal([-0.15, 0.05, -0.5], [0.0, 0.25, -0.5], moving=True)
                time.sleep(0.03)
                self.cell.speed = speed * change
                r = wait(handle.get_result_async()).result
                print(f'belt {speed} m/s x{change}: success {r.success} {r.failure.message}, '
                      f'closest {(self.cell.pick_error or math.nan) * 1e3:.2f} mm, cycle {r.cycle_time:.3f} s')
                self.assertTrue(r.success, r.failure.message)
                self.assertLess(self.cell.pick_error, 0.001)
        self.cell.speed = 0.0

    def test_failures_have_reasons(self):
        ok, place = [0.1, 0.0, -0.5], [0.0, 0.2, -0.5]
        cases = [
            (dict(pick=ok, place=place, payload=3.0), FailureReason.PAYLOAD_TOO_HIGH),
            (dict(pick=ok, place=place, width=0.02), FailureReason.ITEM_TOO_SMALL),
            (dict(pick=[0.0, 0.33, -0.5], place=place), FailureReason.OUT_OF_WORKSPACE),
            (dict(pick=ok, place=[0.0, 0.33, -0.5]), FailureReason.OUT_OF_WORKSPACE),
            (dict(pick=ok, place=place, item=False), FailureReason.VACUUM_NOT_HELD)]
        for kwargs, code in cases:
            r = self.run_goal(**kwargs)
            self.assertFalse(r.success)
            self.assertEqual(r.failure.code, code, r.failure.message)
        self.cell.speed = 0.5
        time.sleep(0.2)
        r = self.run_goal([0.27, 0.0, -0.5], place, moving=True)
        self.cell.speed = 0.0
        self.assertEqual(r.failure.code, FailureReason.LEFT_ZONE, r.failure.message)

    def test_safety_stop_and_cancel(self):
        for cancel in (False, True):
            for delay in (0.08, 0.12, 0.16):
                handle = self.cell.goal([0.2, 0.0, -0.5], [-0.2, 0.0, -0.5])
                time.sleep(delay)
                begin = self.cell.now()
                self.assertLess(begin - self.cell.moving_at, 0.02, 'the arm was not moving')
                if cancel:
                    handle.cancel_goal_async()
                else:
                    self.cell.safety.publish(Bool(data=True))
                outcome = wait(handle.get_result_async())
                time.sleep(0.25)
                stop = self.cell.moving_at - begin
                print(f'{"cancel" if cancel else "safety stop"} after {delay} s: '
                      f'standing still {stop * 1e3:.0f} ms later')
                self.assertLess(stop, 0.1)
                if cancel:
                    self.assertEqual(outcome.status, GoalStatus.STATUS_CANCELED)
                    self.assertEqual(outcome.result.failure.code, FailureReason.CANCELED)
                else:
                    self.assertEqual(outcome.result.failure.code, FailureReason.SAFETY_STOP)
                    self.assertEqual(self.cell.status['brakes_on'], 'true')
                    self.assertGreater(self.cell.brakes_at, begin)
                    print(f'  brakes on {(self.cell.brakes_at - begin) * 1e3:.0f} ms later')
                    r = self.run_goal([0.2, 0.0, -0.5], [-0.2, 0.0, -0.5])
                    self.assertEqual(r.failure.code, FailureReason.SAFETY_STOP)
                    self.cell.safety.publish(Bool(data=False))
                    time.sleep(0.15)  # the brakes open
                    self.assertEqual(self.cell.status['brakes_on'], 'false')
                r = self.run_goal([-0.2, 0.0, -0.5], [0.0, 0.0, -0.5])
                self.assertTrue(r.success, r.failure.message)

    def test_hardware_refuses_bad_commands(self):
        """A trajectory that did not come from the motion node is checked by the hardware too."""
        self.assertTrue(self.run_goal([0.1, 0.0, -0.5], [0.0, 0.0, -0.5]).success)
        time.sleep(0.2)
        self.assertEqual(self.cell.status['refused'], '')
        msg = JointTrajectory(joint_names=JOINTS)
        msg.points = [JointTrajectoryPoint(  # arms down: 0.1 m below the belt
            positions=[1.3, 1.3, 1.3, 0.0], time_from_start=Duration(sec=1))]
        self.cell.raw.publish(msg)
        time.sleep(1.3)
        z = tip_position(self.cell.joints[:3])[2]
        print(f'refused: "{self.cell.status["refused"]}", tip stopped at z = {z:.4f} m')
        self.assertEqual(self.cell.status['refused'], 'outside the work zone')
        self.assertGreater(z, -0.553)
        # Back to a valid pose, then normal work again.
        msg.points[0].positions = [float(q) for q in self.cell.joints[:3] - 0.05] + [0.0]
        self.cell.raw.publish(msg)
        time.sleep(1.3)
        self.assertTrue(self.run_goal([0.1, 0.0, -0.5], [0.0, 0.0, -0.5]).success)
