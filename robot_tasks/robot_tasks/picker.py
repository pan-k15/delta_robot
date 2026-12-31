"""What sorting and packing share: follow the items, choose the next one, pick it, log the outcome."""
from collections import Counter
import csv
import math
from pathlib import Path
import threading
import time

import rclpy
from rclpy.action import ActionClient, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.task import Future
from robot_interfaces.action import PickPlace
from robot_interfaces.msg import ConveyorState, DetectedItemArray, FailureReason, ReasonCount
from robot_tasks.tracking import Belt, Tracker
from std_msgs.msg import Bool
import yaml

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
REASONS = {getattr(FailureReason, n): n for n in (
    'NONE', 'OUT_OF_WORKSPACE', 'JOINT_LIMIT', 'BALL_JOINT_LIMIT', 'LEFT_ZONE', 'PAYLOAD_TOO_HIGH',
    'VACUUM_NOT_HELD', 'ITEM_DROPPED', 'SAFETY_STOP', 'CANCELED', 'CONTROLLER_ERROR', 'NOT_DETECTED',
    'NO_TARGET', 'ITEM_TOO_SMALL')}
# The planner found that the item cannot be reached any more, so it was never tried.
NEVER_TRIED = (FailureReason.LEFT_ZONE, FailureReason.ITEM_TOO_SMALL, FailureReason.NO_TARGET)
COLUMNS = ['item', 'class', 'outcome', 'reason', 'message', 'target', 'cycle_time', 'finished_at',
           'belt_speed', 'belt_offset', 'y', 'size_x', 'size_y', 'size_z', 'sightings']


class Stop(Exception):
    """The task was canceled, or cannot go on."""


class Picker(Node):

    def __init__(self, name):
        super().__init__(name, automatically_declare_parameters_from_overrides=True)
        geometry = yaml.safe_load(Path(self.param('geometry_file')).read_text())
        self.belt_top = geometry['conveyor']['belt_top']
        self.zone_radius = geometry['work_zone']['radius']
        self.cup = geometry['vacuum']['cup_diameter']
        self.payload = {k.split('.', 1)[1]: v.value for k, v in self._parameters.items()
                        if k.startswith('payload.')}
        self.lock = threading.RLock()
        self.belt, self.tracker = Belt(), Tracker()
        self.stopped = False
        self.running = False
        self.log = self.log_file = None
        self.create_subscription(
            ConveyorState, 'conveyor/state', self.on_belt, qos_profile_sensor_data)
        self.create_subscription(DetectedItemArray, 'camera/items', self.on_items, 10)
        self.create_subscription(
            Bool, 'safety/stop', lambda m: setattr(self, 'stopped', m.data), LATCHED)
        self.pick_place = ActionClient(self, PickPlace, 'pick_place')
        self.reset_counts()

    def param(self, name, default=None):
        value = self.get_parameter_or(name).value if self.has_parameter(name) else None
        return default if value is None else value

    # Input

    def on_belt(self, msg):
        with self.lock:
            self.belt.add(seconds(msg.header.stamp), msg.position, msg.speed)
            travel = self.belt.positions[-1]
            for track in self.tracker.tracks:
                if not track.done and track.offset + travel > self.zone_radius:
                    self.finish(track, FailureReason.LEFT_ZONE, 'passed by', '')
            self.tracker.forget(travel, 2 * self.zone_radius)

    def on_items(self, msg):
        with self.lock:
            t = seconds(msg.header.stamp)
            travel = self.belt.at(t)
            if travel is None:
                return
            for item in msg.items:
                p, q, s = item.pose.position, item.pose.orientation, item.size
                self.tracker.update(travel, t, item.item_class, p.x, p.y, p.z,
                                    2 * math.atan2(q.z, q.w), (s.x, s.y, s.z))

    # Outcome of every item

    def reset_counts(self):
        self.picked = self.missed = self.failed = 0
        self.reasons = Counter()
        self.begin = self.belt.now

    def open_log(self):
        folder = self.param('results_dir', '')
        if not folder:
            return
        path = Path(folder).expanduser()
        path.mkdir(parents=True, exist_ok=True)
        path /= f'{self.get_name()}_{time.strftime("%Y%m%d_%H%M%S")}.csv'
        self.log_file = path.open('w', newline='')
        self.log = csv.writer(self.log_file)
        self.log.writerow(COLUMNS)
        self.get_logger().info(f'writing {path}')

    def close_log(self):
        if self.log_file:
            self.log_file.close()
        self.log = self.log_file = None

    def finish(self, track, code, message, target, cycle_time=0.0):
        """Count and log an item; it is not tried again."""
        with self.lock:
            if track.done:
                return
            track.done = True
            track.gone = code == FailureReason.NONE
            if not self.running or not self.wanted(track):
                return
            if code == FailureReason.NONE:
                outcome = 'picked'
                self.picked += 1
            elif code in NEVER_TRIED:
                outcome = 'missed'
                self.missed += 1
            else:
                outcome = 'failed'
                self.failed += 1
            if outcome != 'picked':
                self.reasons[code] += 1
                self.get_logger().info(
                    f'{track.item_id} {track.item_class} {outcome}: {REASONS[code]} {message}')
            if self.log:
                self.log.writerow([
                    track.item_id, track.item_class, outcome, REASONS[code], message, target,
                    f'{cycle_time:.3f}', f'{self.belt.now:.3f}', f'{self.belt.speed:.3f}',
                    f'{track.offset:.4f}', f'{track.y:.4f}', *(f'{v:.4f}' for v in track.size),
                    track.sightings])
                self.log_file.flush()

    @property
    def handled(self):
        return self.picked + self.missed + self.failed

    @property
    def rate(self):
        """Picks per minute since the task began."""
        time_ = (self.belt.now or 0.0) - (self.begin or 0.0)
        return 60.0 * self.picked / time_ if time_ > 0.0 else 0.0

    def reason_counts(self):
        return [ReasonCount(reason=FailureReason(code=c, message=REASONS[c]), count=n)
                for c, n in sorted(self.reasons.items())]

    # Choosing and picking

    def wanted(self, track):
        """Return whether this task handles such an item at all."""
        return True

    def next_track(self):
        """Return the item that leaves the zone first, once it is close enough; None if there is none."""
        with self.lock:
            if self.belt.now is None:
                return None
            travel = self.belt.positions[-1]
            near = -self.zone_radius - self.belt.speed * self.param('commit_time', 0.8)
            best = None
            for k in self.tracker.tracks:
                if k.done or k.sightings < self.param('min_sightings', 2) or \
                        k.offset + travel < near or not self.wanted(k):
                    continue
                if k.width < self.cup:
                    self.finish(k, FailureReason.ITEM_TOO_SMALL, f'{k.width * 1e3:.1f} mm wide', '')
                elif best is None or k.offset > best.offset:
                    best = k
            return best

    def lift_for(self, track, extra=0.0):
        """Return the lift that carries the item over everything else on the belt.

        The sideways move starts at half the lift, so next to a neighbour that half must be enough.
        """
        lift = max(self.param('min_lift', 0.03), extra)
        bottom = track.z - track.size[2]
        with self.lock:
            for k in self.tracker.tracks:
                distance = math.hypot(k.offset - track.offset, k.y - track.y)
                if k is track or k.gone or distance > self.param('neighbor_range', 0.5):
                    continue
                need = k.z - bottom + 0.01
                close = 0.5 * (math.hypot(*k.size[:2]) + math.hypot(*track.size[:2])) + 0.03
                lift = max(lift, 2 * need if distance < close else need)
        return float(min(lift, self.param('max_lift', 0.16)))

    def transfer(self, track, place, turn, lift, handle):
        """Pick an item from the belt and place its top centre at `place`; returns the result."""
        goal = PickPlace.Goal(
            item_id=track.item_id, payload=float(self.payload.get(track.item_class, 0.5)),
            item_width=float(track.width), lift=lift, pick_on_moving_belt=True)
        with self.lock:
            t = self.belt.now
            x = track.offset + self.belt.at(t)
        goal.pick_pose.header.frame_id = goal.place_pose.header.frame_id = 'base_link'
        goal.pick_pose.header.stamp = rclpy.time.Time(nanoseconds=round(t * 1e9)).to_msg()
        set_pose(goal.pick_pose.pose, (x, track.y, track.z), 0.0)
        set_pose(goal.place_pose.pose, place, turn)
        sent = self.wait(self.pick_place.send_goal_async(goal), 5.0)
        if not sent.accepted:
            return None  # still busy with the last retreat of another task
        future = sent.get_result_async()
        canceled = False
        while True:
            try:
                return self.wait(future, 0.2).result
            except TimeoutError:
                if handle.is_cancel_requested and not canceled:
                    canceled = True
                    sent.cancel_goal_async()

    @staticmethod
    def wait(future, timeout):
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            raise TimeoutError
        return future.result()

    def check(self, handle):
        """Raise Stop when the task must end; wait while the safety stop is active."""
        while True:
            if handle.is_cancel_requested:
                raise Stop('canceled')
            if not rclpy.ok():
                raise Stop('shutting down')
            if not self.stopped:
                return
            time.sleep(0.05)

    # Running as an action

    def accept(self, goal):
        problem = self.refuse(goal)
        if problem:
            self.get_logger().warn(f'goal refused: {problem}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def refuse(self, goal):
        """Return why a goal cannot be done, or an empty string."""
        if self.running:
            return 'already running'
        if not self.pick_place.server_is_ready():
            return 'the pick_place server is not running'
        return ''

    @staticmethod
    def cancel(_):
        return CancelResponse.ACCEPT

    async def execute(self, handle):
        """Run the task in its own thread, so that this node keeps receiving."""
        future = Future(executor=self.executor)

        def work():
            self.running = True
            self.reset_counts()
            self.open_log()
            result = None
            try:
                result = self.run(handle)
            except Exception as e:  # noqa: B902 - the action must end whatever happens
                self.get_logger().error(f'task ended: {type(e).__name__} {e}')
            finally:
                self.running = False
                self.close_log()
            future.set_result(result)

        threading.Thread(target=work, daemon=True).start()
        result = await future
        if result is None:
            handle.abort()
            return self.failed_result()
        if handle.is_cancel_requested:
            handle.canceled()
        elif result.success:
            handle.succeed()
        else:
            handle.abort()
        return result


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def set_pose(pose, position, yaw):
    pose.position.x, pose.position.y, pose.position.z = map(float, position)
    pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)


def run_node(make):
    """Spin a node until it is stopped."""
    rclpy.init()
    try:
        rclpy.spin(make())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
