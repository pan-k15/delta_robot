"""Stops the cell when the door opens or the e-stop is pressed, until somebody resets it.

This is a software interlock for the simulation and for bring-up, not a safety function.
"""
import time

from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from robot_tasks.picker import LATCHED, run_node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


class SafetyMonitor(Node):

    def __init__(self):
        super().__init__('safety_monitor')
        self.door_timeout = self.declare_parameter('door_timeout', 0.0).value
        self.causes = {}  # what is wrong right now
        self.door_seen = time.monotonic() + 30.0  # the cell may need this long to start
        self.stopped = False
        self.stop = self.create_publisher(Bool, 'safety/stop', LATCHED)
        self.status = self.create_publisher(String, 'safety/status', LATCHED)
        # A latched subscriber never hears a publisher that is not latched, so listen both ways.
        for qos in (LATCHED, 10):
            self.create_subscription(Bool, 'cell/door_open', self.on_door, qos)
            self.create_subscription(Bool, 'safety/estop', self.on_estop, qos)
        self.create_service(Trigger, 'safety/reset', self.on_reset)
        self.publish('ok')
        if self.door_timeout > 0.0:
            # The computer's clock: the watchdog must also work when the simulation stands still.
            self.create_timer(0.1, self.watch_door, clock=Clock(clock_type=ClockType.STEADY_TIME))
        else:
            self.get_logger().warn('door_timeout is 0: the door switch is not supervised')

    def on_door(self, msg):
        self.door_seen = time.monotonic()
        self.set_cause('door', 'the door is open' if msg.data else None)

    def on_estop(self, msg):
        self.set_cause('estop', 'the e-stop is pressed' if msg.data else None)

    def watch_door(self):
        if time.monotonic() - self.door_seen > self.door_timeout:
            self.set_cause('door', 'no signal from the door switch')

    def set_cause(self, name, text):
        if text is None:
            self.causes.pop(name, None)
            return
        self.causes[name] = text
        if not self.stopped:
            self.stopped = True
            self.publish(text)
            self.get_logger().error(f'STOP: {text}')

    def on_reset(self, _, response):
        if self.causes:
            response.message = 'cannot reset: ' + ', '.join(self.causes.values())
        else:
            response.success, response.message = True, 'running'
            self.stopped = False
            self.publish('ok')
            self.get_logger().info('reset')
        return response

    def publish(self, text):
        self.stop.publish(Bool(data=self.stopped))
        self.status.publish(String(data=text))


def main():
    run_node(SafetyMonitor)
