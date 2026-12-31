"""The complete cell in Gazebo with vision, sorting, the safety monitor and tray packing."""
import csv
import os
from pathlib import Path
import tempfile
import time
import unittest

from ament_index_python.packages import get_package_share_directory as share
import launch
import launch_testing.actions
import numpy as np
import rclpy
from robot_interfaces.action import PackTrays, SortItems
from robot_tasks.cell_client import CellClient

PACKING = os.environ.get('DELTA_TEST', 'sort') == 'pack'
RESULTS = Path(tempfile.mkdtemp(prefix='delta_cell_'))


def generate_test_description():
    os.environ['ROS_DOMAIN_ID'] = str(60 + os.getpid() % 40)  # apart from a running cell
    os.environ['GZ_PARTITION'] = f'test_cell_{os.getpid()}'  # apart from any other Gazebo
    return launch.LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            str(Path(share('robot_bringup')) / 'launch' / 'sim.launch.py'),
            launch_arguments={
                'gui': 'false', 'api': 'false', 'results_dir': str(RESULTS),
                'items': 'items_packing' if PACKING else 'items'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestCell(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.cell = CellClient()
        cls.cell.ready()

    @classmethod
    def tearDownClass(cls):
        cls.cell.spinner.shutdown()
        rclpy.shutdown()

    @unittest.skipIf(PACKING, 'other launch')
    def test_1_sort(self):
        _, future = self.cell.start(self.cell.sort, SortItems.Goal(item_count=20))
        r = self.cell.wait(future, 90.0).result
        reasons = {c.reason.message: c.count for c in r.by_reason}
        print(f'sorted: {r.picked} picked, {r.missed} missed, {r.failed} failed, {reasons}, '
              f'{r.picks_per_minute:.0f} per minute')
        self.assertTrue(r.success)
        self.assertEqual(r.picked + r.missed + r.failed, 20)
        self.assertEqual(r.missed, reasons.get('ITEM_TOO_SMALL', 0))
        self.assertLessEqual(r.failed, 1)
        with next(RESULTS.glob('sort_picker_*.csv')).open() as f:
            self.assertEqual(len(list(csv.DictReader(f))), 20)

    @unittest.skipIf(PACKING, 'other launch')
    def test_2_door_stops_a_move_until_reset(self):
        cell = self.cell
        handle, future = cell.start(cell.sort, SortItems.Goal(item_count=1000))
        end = time.monotonic() + 30
        while max(map(abs, cell.joints[-1][5:8])) < 4.0:  # rad/s: in the middle of a fast move
            self.assertLess(time.monotonic(), end)
            time.sleep(0.001)
        cell.call('door', True)
        while not cell.stopped:
            self.assertLess(time.monotonic(), end)
            time.sleep(0.001)
        time.sleep(1.0)
        self.assertFalse(cell.call('reset').success)  # refused while the door is open
        rows = np.array(cell.joints)
        moving = rows[np.abs(rows[:, 5:9]).max(axis=1) > 0.01]
        print(f'arms still since t = {moving[-1, 0]:.3f} s')
        self.assertLess(moving[-1, 0], cell.now - 0.5)
        travel = cell.belt.position
        time.sleep(0.5)
        self.assertLess(cell.belt.position - travel, 0.001)
        cell.call('door', False)
        time.sleep(2.0)
        self.assertTrue(cell.stopped)  # closing the door does not restart anything
        self.assertTrue(cell.call('reset').success)
        begin = len(cell.joints)
        time.sleep(8.0)
        self.assertGreater(np.abs(np.array(cell.joints[begin:])[:, 5:8]).max(), 1.0)
        cell.wait(handle.cancel_goal_async())
        self.assertEqual(cell.wait(future).result.message, 'canceled')

    @unittest.skipUnless(PACKING, 'other launch')
    def test_3_pack_a_tray(self):
        _, future = self.cell.start(self.cell.pack, PackTrays.Goal(
            tray_rows=2, tray_cols=6, num_trays=2, item_class='pack_box'))
        r = self.cell.wait(future, 90.0).result
        self.assertTrue(r.success, r.message)
        self.assertEqual(r.trays_filled, 2)
        e = np.array([(p.error_x, p.error_y, p.error_yaw) for p in r.placements if p.error_measured])
        print(f'packed: {len(e)} measured, mean {np.hypot(e[:, 0], e[:, 1]).mean() * 1e3:.2f} mm, max '
              f'{np.hypot(e[:, 0], e[:, 1]).max() * 1e3:.2f} mm, '
              f'yaw max {np.degrees(np.abs(e[:, 2])).max():.2f} deg; '
              f'failed: {[p.failure.message for p in r.placements if not p.placed]}')
        self.assertEqual(len(e), 24)
        self.assertLess(np.hypot(e[:, 0], e[:, 1]).max(), 0.002)
