"""Small ROS client of the whole cell, used by the benchmark and the tests."""
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from robot_interfaces.action import PackTrays, PickPlace, SortItems
from robot_interfaces.msg import ConveyorState, DetectedItemArray
from robot_interfaces.srv import SetConveyorSpeed
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class CellClient(Node):

    def __init__(self):
        super().__init__('cell_client')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.belt, self.joints, self.door, self.stopped, self.items = None, [], None, None, []
        self.create_subscription(
            DetectedItemArray, 'cell/items', lambda m: setattr(self, 'items', m.items), 5)
        self.create_subscription(ConveyorState, 'conveyor/state',
                                 lambda m: setattr(self, 'belt', m), qos_profile_sensor_data)
        self.create_subscription(JointState, 'joint_states', self.on_joints, qos_profile_sensor_data)
        self.create_subscription(
            Bool, 'cell/door_open', lambda m: setattr(self, 'door', m.data), latched)
        self.create_subscription(
            Bool, 'safety/stop', lambda m: setattr(self, 'stopped', m.data), latched)
        self.cell_services = {
            'speed': self.create_client(SetConveyorSpeed, 'conveyor/set_speed'),
            'run': self.create_client(SetBool, 'cell/run_items'),
            'door': self.create_client(SetBool, 'cell/open_door'),
            'reset': self.create_client(Trigger, 'safety/reset')}
        self.sort = ActionClient(self, SortItems, 'sort_items')
        self.pick = ActionClient(self, PickPlace, 'pick_place')
        self.pack = ActionClient(self, PackTrays, 'pack_trays')
        self.spinner = SingleThreadedExecutor()
        self.spinner.add_node(self)
        self.thread = threading.Thread(target=self.spin, daemon=True)
        self.thread.start()

    def spin(self):
        try:
            self.spinner.spin()
        except ExternalShutdownException:
            pass

    def close(self):
        self.spinner.shutdown()
        self.thread.join(5.0)
        rclpy.try_shutdown()

    def on_joints(self, msg):
        self.joints.append((seconds(msg.header.stamp), *msg.position, *msg.velocity))
        del self.joints[:-20000]

    def ready(self, timeout=60.0):
        end = time.monotonic() + timeout
        for client in (self.sort, self.pack):
            assert client.wait_for_server(end - time.monotonic()), 'the task nodes do not start'
        while not (self.belt and self.joints and self.count_subscribers(
                'arm_controller/joint_trajectory')):
            assert time.monotonic() < end, 'the cell does not start'
            time.sleep(0.1)
        time.sleep(1.0)

    @property
    def now(self):
        """Time of the cell."""
        return seconds(self.belt.header.stamp)

    @staticmethod
    def wait(future, timeout=30.0):
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        assert done.wait(timeout), 'no answer'
        return future.result()

    def call(self, name, value=None):
        client = self.cell_services[name]
        assert client.wait_for_service(20.0), name
        request = client.srv_type.Request()
        if value is not None:
            setattr(request, 'speed' if name == 'speed' else 'data', value)
        return self.wait(client.call_async(request))

    def start(self, client, goal):
        handle = self.wait(client.send_goal_async(goal))
        assert handle.accepted
        return handle, handle.get_result_async()
