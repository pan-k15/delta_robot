"""HTTP API of the cell. Docs with a form for every call: http://127.0.0.1:8000/docs ."""
import asyncio
import math
import threading
from typing import Dict, Optional

from action_msgs.msg import GoalStatus
from fastapi import FastAPI, HTTPException
from pydantic import BaseModel, Field
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from robot_interfaces.action import PackTrays, SortItems
from robot_interfaces.msg import ClassBin, ConveyorState
from robot_tasks.picker import LATCHED, REASONS
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
import uvicorn


class SortRequest(BaseModel):
    """Without limits, sorting goes on for a day or until it is stopped."""

    item_count: int = Field(0, ge=0, description='Stop after this many items; 0 = no limit')
    duration: float = Field(0.0, ge=0.0, le=1e6, description='Stop after this time [s]; 0 = no limit')
    class_to_bin: Dict[str, str] = Field({}, description='Empty = the mapping in tasks.yaml')


class PackRequest(BaseModel):
    tray_rows: int = Field(4, ge=1, le=20)
    tray_cols: int = Field(6, ge=1, le=20)
    item_class: str = 'pack_box'
    num_trays: int = Field(1, ge=1, le=1000)


class MissionApi(Node):

    def __init__(self):
        super().__init__('mission_api')
        self.host = self.declare_parameter('host', '127.0.0.1').value
        self.port = self.declare_parameter('port', 8000).value
        self.actions = {'sorting': ActionClient(self, SortItems, 'sort_items'),
                        'packing': ActionClient(self, PackTrays, 'pack_trays')}
        self.reset_client = self.create_client(Trigger, 'safety/reset')
        self.stopped, self.safety, self.belt = False, 'unknown', None
        self.task, self.goal_handle = None, None
        self.starting = threading.Lock()
        self.progress = {}
        self.sort_stats = {'picked': 0, 'missed': 0, 'failed': 0, 'by_reason': {},
                           'picks_per_minute': 0.0}
        self.pack_stats = None
        self.create_subscription(
            Bool, 'safety/stop', lambda m: setattr(self, 'stopped', m.data), LATCHED)
        self.create_subscription(
            String, 'safety/status', lambda m: setattr(self, 'safety', m.data), LATCHED)
        self.create_subscription(ConveyorState, 'conveyor/state',
                                 lambda m: setattr(self, 'belt', m.speed), qos_profile_sensor_data)

    # All of these run in the HTTP threads, while ROS spins in its own.

    @staticmethod
    def wait(future, timeout=5.0):
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(timeout):
            raise HTTPException(504, 'no answer from the robot')
        return future.result()

    def start(self, task, goal):
        """Start sorting or packing; only one can run at a time."""
        with self.starting:
            if self.task:
                raise HTTPException(409, f'{self.task} is running')
            if self.stopped:
                raise HTTPException(409, f'safety stop: {self.safety}')
            client = self.actions[task]
            if not client.server_is_ready():
                raise HTTPException(503, f'the {task} node is not running')
            self.progress = {}
            handle = self.wait(client.send_goal_async(goal, feedback_callback=self.on_feedback))
            if not handle.accepted:
                raise HTTPException(422, 'refused; the reason is in the log of the node')
            self.task, self.goal_handle = task, handle
        handle.get_result_async().add_done_callback(lambda f: self.on_result(task, f.result()))

    def on_feedback(self, msg):
        f = msg.feedback
        if isinstance(f, SortItems.Feedback):
            self.sort_stats = sort_stats(f)
        else:
            self.progress = {'tray': f.tray, 'row': f.row, 'col': f.col}

    def on_result(self, task, answer):
        r = answer.result
        if task == 'sorting':
            self.sort_stats = sort_stats(r)
        else:
            self.pack_stats = pack_stats(r)
        canceled = answer.status == GoalStatus.STATUS_CANCELED
        self.progress = {'last_result': 'canceled' if canceled else r.message}
        self.task = self.goal_handle = None

    def cancel(self):
        handle = self.goal_handle
        if handle is None:
            raise HTTPException(409, 'nothing is running')
        self.wait(handle.cancel_goal_async())

    def reset(self):
        if not self.reset_client.service_is_ready():
            raise HTTPException(503, 'the safety monitor is not running')
        answer = self.wait(self.reset_client.call_async(Trigger.Request()))
        if not answer.success:
            raise HTTPException(409, answer.message)


def sort_stats(m):
    return {'picked': m.picked, 'missed': m.missed, 'failed': m.failed,
            'by_reason': {REASONS[c.reason.code]: c.count for c in m.by_reason},
            'picks_per_minute': round(m.picks_per_minute, 1)}


def pack_stats(r):
    measured = [math.hypot(p.error_x, p.error_y) for p in r.placements if p.error_measured]
    return {'trays_filled': r.trays_filled, 'placed': sum(p.placed for p in r.placements),
            'failed': sum(not p.placed for p in r.placements), 'measured': len(measured),
            'mean_error_mm': round(1e3 * sum(measured) / len(measured), 3) if measured else None,
            'max_error_mm': round(1e3 * max(measured), 3) if measured else None}


def make_app(node):
    app = FastAPI(title='Delta picker', version='0.1.0')

    @app.post('/delta/sort/start')
    def sort_start(request: Optional[SortRequest] = None):
        q = request or SortRequest()
        goal = SortItems.Goal(item_count=q.item_count, class_to_bin=[
            ClassBin(item_class=k, bin_id=v) for k, v in q.class_to_bin.items()])
        duration = q.duration or (0.0 if q.item_count else 86400.0)
        goal.duration.sec = int(duration)
        goal.duration.nanosec = int((duration % 1.0) * 1e9)
        node.start('sorting', goal)
        return {'state': 'sorting'}

    @app.post('/delta/sort/stop')
    def sort_stop():
        node.cancel()
        return {'state': 'stopping'}

    @app.post('/delta/pack')
    def pack(q: PackRequest):
        node.start('packing', PackTrays.Goal(
            tray_rows=q.tray_rows, tray_cols=q.tray_cols, item_class=q.item_class,
            num_trays=q.num_trays))
        return {'state': 'packing'}

    @app.post('/delta/reset')
    def reset():
        node.reset()
        return {'safety': 'ok'}

    @app.get('/delta/status')
    def status():
        return {'state': 'stopped' if node.stopped else node.task or 'idle', 'task': node.task,
                'safety': node.safety, 'belt_speed': node.belt, **node.progress}

    @app.get('/delta/stats')
    def stats():
        return {'sort': node.sort_stats, 'pack': node.pack_stats}

    return app


def main():
    rclpy.init()
    node = MissionApi()

    def spin():
        try:
            rclpy.spin(node)
        except rclpy.executors.ExternalShutdownException:
            pass

    threading.Thread(target=spin, daemon=True).start()
    server = uvicorn.Server(uvicorn.Config(
        make_app(node), host=node.host, port=node.port, log_level='warning'))
    node.get_logger().info(f'http://{node.host}:{node.port}/docs')
    try:
        asyncio.run(server.serve())
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()
