"""Serves sort_items: picks items off the moving belt into one bin per class."""
from pathlib import Path
import time

from rclpy.action import ActionServer
from robot_interfaces.action import SortItems
from robot_interfaces.msg import FailureReason
from robot_tasks.picker import Picker, run_node, Stop
import yaml


class SortPicker(Picker):

    def __init__(self):
        super().__init__('sort_picker')
        self.bins = yaml.safe_load(Path(self.param('cell_file')).read_text())['bins']['centers']
        self.server = ActionServer(
            self, SortItems, 'sort_items', self.execute, goal_callback=self.accept,
            cancel_callback=self.cancel)

    def refuse(self, goal):
        unknown = [c.bin_id for c in goal.class_to_bin if c.bin_id not in self.bins]
        if unknown:
            return f'unknown bins {unknown}'
        if goal.item_count == 0 and goal.duration.sec == 0 and goal.duration.nanosec == 0:
            return 'set item_count or duration'
        return super().refuse(goal)

    def run(self, handle):
        goal = handle.request
        targets = {c.item_class: c.bin_id for c in goal.class_to_bin} or {
            k.split('.', 1)[1]: v.value for k, v in self._parameters.items()
            if k.startswith('class_to_bin.')}
        duration = goal.duration.sec + goal.duration.nanosec * 1e-9
        result = SortItems.Result(success=True, message='done')
        last_feedback = 0.0
        try:
            while not (goal.item_count and self.handled >= goal.item_count) and not (
                    duration and self.belt.now and self.belt.now - self.begin >= duration):
                self.check(handle)
                if self.begin is None:
                    self.begin = self.belt.now
                if time.monotonic() - last_feedback > 0.5:
                    last_feedback = time.monotonic()
                    handle.publish_feedback(self.counts(SortItems.Feedback()))
                track = self.next_track()
                if track is None:
                    time.sleep(0.002)
                    continue
                self.sort(track, targets, handle)
        except Stop as stop:
            result.success, result.message = False, str(stop)
        return self.counts(result)

    def sort(self, track, targets, handle):
        name = targets.get(track.item_class)
        if name is None:
            self.finish(track, FailureReason.NO_TARGET, 'no bin for this class', '')
            return
        x, y = self.bins[name]
        z = self.belt_top + self.param('drop_height', 0.005) + track.size[2]
        r = self.transfer(track, (x, y, z), 0.0, self.lift_for(track), handle)
        if r is None:
            time.sleep(0.02)
        else:
            self.finish(track, r.failure.code, r.failure.message, name, r.cycle_time)

    def counts(self, msg):
        with self.lock:
            msg.picked, msg.missed, msg.failed = self.picked, self.missed, self.failed
            msg.by_reason = self.reason_counts()
            msg.picks_per_minute = self.rate
        return msg

    def failed_result(self):
        return self.counts(SortItems.Result(success=False, message='internal error, see the log'))


def main():
    run_node(SortPicker)
