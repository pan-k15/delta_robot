"""HTTP calls against small stand-ins for the task nodes."""
import os
import threading
import time

import pytest

pytest.importorskip('fastapi', reason='python3-fastapi is not installed')
pytest.importorskip('httpx', reason='python3-httpx is not installed')

from fastapi.testclient import TestClient  # noqa: E402
import rclpy  # noqa: E402
from rclpy.action import ActionServer, CancelResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from robot_interfaces.action import PackTrays, SortItems  # noqa: E402
from robot_interfaces.msg import PlacementResult  # noqa: E402
from robot_tasks.mission_api import make_app, MissionApi  # noqa: E402
from robot_tasks.picker import LATCHED  # noqa: E402
from robot_tasks.safety_monitor import SafetyMonitor  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402


@pytest.fixture(scope='module')
def cell():
    os.environ['ROS_DOMAIN_ID'] = str(60 + os.getpid() % 40)  # apart from a running cell
    rclpy.init()
    api, monitor, fake = MissionApi(), SafetyMonitor(), rclpy.create_node('fake')
    goals = []

    def sort(handle):
        goals.append(handle.request)
        for _ in range(500):
            if handle.is_cancel_requested:
                handle.canceled()
                return SortItems.Result(picked=3, message='canceled')
            handle.publish_feedback(SortItems.Feedback(picked=2, picks_per_minute=61.0))
            time.sleep(0.02)
        handle.abort()
        return SortItems.Result()

    def pack(handle):
        goals.append(handle.request)
        handle.succeed()
        return PackTrays.Result(success=True, message='done', trays_filled=1, placements=[
            PlacementResult(placed=True, error_measured=True, error_x=0.003, error_y=0.004)])

    group = ReentrantCallbackGroup()
    servers = [ActionServer(fake, t, n, f, callback_group=group,
                            cancel_callback=lambda _: CancelResponse.ACCEPT)
               for t, n, f in ((SortItems, 'sort_items', sort), (PackTrays, 'pack_trays', pack))]
    executor = MultiThreadedExecutor(4)
    for n in (api, monitor, fake):
        executor.add_node(n)
    threading.Thread(target=executor.spin, daemon=True).start()
    client = TestClient(make_app(api))
    client.goals, client.servers = goals, servers
    client.door = fake.create_publisher(Bool, 'cell/door_open', LATCHED)
    client.estop = fake.create_publisher(Bool, 'safety/estop', 10)  # not latched
    time.sleep(1.0)
    yield client
    executor.shutdown()
    rclpy.shutdown()


def until(check):
    end = time.monotonic() + 5
    while time.monotonic() < end:
        if check():
            return True
        time.sleep(0.02)
    return False


def test_sort_start_status_stats_stop(cell):
    assert cell.get('/delta/status').json()['state'] == 'idle'
    assert cell.post('/delta/sort/stop').status_code == 409
    body = {'item_count': 5, 'class_to_bin': {'red_box': 'bin_2'}}
    assert cell.post('/delta/sort/start', json=body).status_code == 200
    assert cell.goals[-1].item_count == 5 and cell.goals[-1].class_to_bin[0].bin_id == 'bin_2'
    assert cell.get('/delta/status').json()['state'] == 'sorting'
    assert cell.post('/delta/sort/start').status_code == 409
    assert until(lambda: cell.get('/delta/stats').json()['sort']['picked'] == 2)
    assert cell.post('/delta/sort/stop').status_code == 200
    assert until(lambda: cell.get('/delta/status').json()['state'] == 'idle')
    assert cell.get('/delta/stats').json()['sort']['picked'] == 3


def test_start_without_body_has_no_item_limit(cell):
    assert cell.post('/delta/sort/start').status_code == 200
    assert cell.goals[-1].item_count == 0 and cell.goals[-1].duration.sec == 86400
    cell.post('/delta/sort/stop')
    assert until(lambda: cell.get('/delta/status').json()['state'] == 'idle')


def test_pack(cell):
    body = {'tray_rows': 2, 'tray_cols': 3, 'item_class': 'pack_box'}
    assert cell.post('/delta/pack', json=body).status_code == 200
    assert until(lambda: cell.get('/delta/stats').json()['pack'])
    assert (cell.goals[-1].tray_rows, cell.goals[-1].tray_cols) == (2, 3)
    assert cell.get('/delta/stats').json()['pack']['max_error_mm'] == 5.0
    assert cell.post('/delta/pack', json={'tray_rows': 0}).status_code == 422


def test_door_blocks_until_reset(cell):
    cell.door.publish(Bool(data=True))
    assert until(lambda: cell.get('/delta/status').json()['state'] == 'stopped')
    assert cell.get('/delta/status').json()['safety'] == 'the door is open'
    assert cell.post('/delta/sort/start').status_code == 409
    assert cell.post('/delta/reset').status_code == 409  # still open
    cell.door.publish(Bool(data=False))
    time.sleep(0.3)
    assert cell.get('/delta/status').json()['state'] == 'stopped'  # closing is not enough
    assert cell.post('/delta/reset').status_code == 200
    assert until(lambda: cell.get('/delta/status').json()['state'] == 'idle')


def test_estop_from_any_publisher(cell):
    cell.estop.publish(Bool(data=True))
    assert until(lambda: cell.get('/delta/status').json()['safety'] == 'the e-stop is pressed')
    assert cell.post('/delta/reset').status_code == 409
    cell.estop.publish(Bool(data=False))
    time.sleep(0.3)
    assert cell.post('/delta/reset').status_code == 200
