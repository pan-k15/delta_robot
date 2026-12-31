"""Serves pack_trays: places items of one class in the rows and columns of a tray."""
import csv
import math
from pathlib import Path
import time

from rclpy.action import ActionServer
from robot_interfaces.action import PackTrays
from robot_interfaces.msg import DetectedItemArray, FailureReason, PlacementResult
from robot_tasks.picker import Picker, run_node, Stop
from std_srvs.srv import SetBool
import yaml


class TrayPacker(Picker):

    def __init__(self):
        super().__init__('tray_packer')
        cell = yaml.safe_load(Path(self.param('cell_file')).read_text())
        self.tray = cell['tray']
        self.center = cell['bins']['centers'][self.tray['bin']]
        self.pitch = self.param('pitch', 0.035)
        self.item_class = ''
        self.truth = None
        if self.param('placement_topic', ''):
            self.create_subscription(
                DetectedItemArray, self.param('placement_topic'),
                lambda m: setattr(self, 'truth', m), 5)
        self.swap = self.create_client(SetBool, 'cell/tray')
        self.server = ActionServer(
            self, PackTrays, 'pack_trays', self.execute, goal_callback=self.accept,
            cancel_callback=self.cancel)

    def layout(self, goal):
        return (goal.tray_rows or self.param('rows', 4), goal.tray_cols or self.param('cols', 6),
                goal.num_trays or self.param('num_trays', 1))

    def slot(self, rows, cols, row, col):
        """Return the centre of a slot in the tray's frame. Row 0 is farthest from the belt."""
        return (col - (cols - 1) / 2) * self.pitch, (row - (rows - 1) / 2) * self.pitch

    def refuse(self, goal):
        rows, cols, _ = self.layout(goal)
        if cols * self.pitch > self.tray['size'][0] or rows * self.pitch > self.tray['size'][1]:
            return f'{rows} x {cols} slots of {self.pitch} m do not fit on the tray'
        x, y = self.slot(rows, cols, 0, 0)
        if math.hypot(abs(self.center[0]) - x, abs(self.center[1]) - y) > self.zone_radius:
            return 'the corner slots are outside the work zone'
        return super().refuse(goal)

    def wanted(self, track):
        return track.item_class == self.item_class

    def run(self, handle):
        goal = handle.request
        self.item_class = goal.item_class or self.param('item_class', '')
        rows, cols, trays = self.layout(goal)
        result = PackTrays.Result(success=True, message='done')
        try:
            for tray in range(trays):
                self.set_tray(False)  # take the full tray away, and bring an empty one
                self.set_tray(True)
                placements = []
                for n in range(rows * cols):
                    # Farthest row first, so that no item is carried over the ones already there.
                    row, col = divmod(n, cols)
                    handle.publish_feedback(PackTrays.Feedback(tray=tray, row=row, col=col))
                    placements.append(self.fill(tray, row, col, rows, cols, handle, result))
                time.sleep(self.param('settle_time', 0.5))
                self.measure(placements, rows, cols)
                result.placements.extend(placements)
                result.trays_filled += 1
                self.write(placements)
        except Stop as stop:
            result.success, result.message = False, str(stop)
        return result

    def fill(self, tray, row, col, rows, cols, handle, result):
        """Try items until one is in the slot; the failed ones are reported as well."""
        while True:
            self.check(handle)
            track = self.next_track()
            if track is None:
                time.sleep(0.002)
                continue
            if max(track.size[:2]) > self.pitch:
                self.finish(track, FailureReason.NO_TARGET, 'larger than a slot', '')
                continue
            x, y = self.slot(rows, cols, row, col)
            place = (self.center[0] + x, self.center[1] + y,
                     self.tray['floor'] + self.param('release_height', 0.001) + track.size[2])
            # Turn the sides parallel to the tray, by at most 45 degrees.
            turn = -math.remainder(track.yaw, math.pi / 2)
            lift = self.lift_for(track, extra=2 * track.size[2] + 0.01)
            r = self.transfer(track, place, turn, lift, handle)
            if r is None:
                time.sleep(0.02)
                continue
            self.finish(track, r.failure.code, r.failure.message, f'{tray}/{row}/{col}', r.cycle_time)
            placement = PlacementResult(item_id=track.item_id, tray=tray, row=row, col=col,
                                        placed=r.success, failure=r.failure)
            if r.success:
                return placement
            if r.failure.code not in (FailureReason.LEFT_ZONE, FailureReason.CANCELED):
                result.placements.append(placement)

    def set_tray(self, present):
        """Ask the cell for a tray change; without that service the operator does it."""
        if self.swap.service_is_ready():
            self.wait(self.swap.call_async(SetBool.Request(data=present)), 5.0)
            time.sleep(0.1)

    def measure(self, placements, rows, cols):
        """Compare the true poses with the slots, now that the whole tray is full."""
        if self.truth is None:
            return
        for p in placements:
            x, y = self.slot(rows, cols, p.row, p.col)
            x, y = x + self.center[0], y + self.center[1]
            near = [i.pose for i in self.truth.items
                    if math.hypot(i.pose.position.x - x, i.pose.position.y - y) < self.pitch / 2 and
                    abs(i.pose.position.z - self.tray['floor']) < 0.1]
            if len(near) != 1:
                continue
            q = near[0].orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            p.error_measured = True
            p.error_x, p.error_y = near[0].position.x - x, near[0].position.y - y
            p.error_yaw = math.remainder(yaw, math.pi / 2)

    def write(self, placements):
        if not self.log_file:
            return
        path = Path(self.log_file.name)
        path = path.with_name(path.stem + '_placements.csv')
        new = not path.exists()
        with path.open('a', newline='') as f:
            out = csv.writer(f)
            if new:
                out.writerow(['tray', 'row', 'col', 'item', 'measured', 'error_x_mm', 'error_y_mm',
                              'error_yaw_deg'])
            for p in placements:
                out.writerow([p.tray, p.row, p.col, p.item_id, p.error_measured,
                              f'{p.error_x * 1e3:.3f}', f'{p.error_y * 1e3:.3f}',
                              f'{math.degrees(p.error_yaw):.3f}'])

    def failed_result(self):
        return PackTrays.Result(success=False, message='internal error, see the log')


def main():
    run_node(TrayPacker)
