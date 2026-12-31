"""Measures the running simulation: ros2 run robot_tasks benchmark --help.

All times are simulation time. Nothing here is computed from the plan: speeds and outcomes come from
the joint states, the task results and the true item poses.
"""
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
import random
import time

import numpy as np
import rclpy
from robot_interfaces.action import PackTrays, PickPlace, SortItems
from robot_tasks.cell_client import CellClient
from robot_tasks.picker import set_pose


def newest(folder, pattern):
    return max(folder.glob(pattern), key=lambda p: p.stat().st_mtime)


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def set_belt(cell, speed):
    """Set the belt speed and wait until it is reached."""
    assert cell.call('speed', speed).success
    deadline = time.monotonic() + 20.0
    while abs(cell.belt.speed - speed) > 0.002:
        assert time.monotonic() < deadline, 'the belt does not reach its speed'
        time.sleep(0.01)
    time.sleep(0.5)


def sort(cell, args):
    """Sort items at one belt speed and check each one against what really happened to it."""
    set_belt(cell, args.speed)
    _, future = cell.start(cell.sort, SortItems.Goal(item_count=args.items))
    begin = cell.now
    r = cell.wait(future, 3600.0).result
    duration = cell.now - begin
    time.sleep(6.0)  # let the last items settle in their bins
    seen = rows(newest(args.results, 'sort_picker_*.csv'))
    truth = [t for t in rows(newest(args.results, 'items_*.csv'))]
    # An item keeps its place on the belt, which tells which true item a detected one is.
    oldest = min(float(s['belt_offset']) for s in seen) - 0.02
    first = max(float(s['belt_offset']) for s in seen) + 0.02
    joined, wrong_bin, wrong_class = 0, [], []
    undetected = []
    for t in truth:
        offset = float(t['belt_offset'])
        if not oldest <= offset <= first:
            continue
        s = min(seen, key=lambda k: abs(float(k['belt_offset']) - offset))
        if abs(float(s['belt_offset']) - offset) > 0.03:
            undetected.append(t['item'])
            continue
        joined += 1
        if s['class'] != t['class']:
            wrong_class.append(t['item'])
        if s['outcome'] == 'picked' and s['target'] != t['ended_in']:
            wrong_bin.append((t['item'], s['target'], t['ended_in']))
    picked = [s for s in seen if s['outcome'] == 'picked']
    pickable = [s for s in seen if s['reason'] != 'ITEM_TOO_SMALL']
    correct = len(picked) - len(wrong_bin)
    cycles = [float(s['cycle_time']) for s in picked]
    return {
        'belt_speed': args.speed, 'items': len(seen), 'duration_s': round(duration, 1),
        'picked': r.picked, 'missed': r.missed, 'failed': r.failed,
        'by_reason': {c.reason.message: c.count for c in r.by_reason},
        'picks_per_minute': round(r.picks_per_minute, 1),
        'success_rate_all': round(correct / len(seen), 4),
        'success_rate_without_too_small': round(correct / len(pickable), 4),
        'mean_cycle_s': round(float(np.mean(cycles)), 3),
        'compared_with_truth': joined, 'not_detected': undetected, 'wrong_class': wrong_class,
        'not_in_target_bin': wrong_bin}


def pack(cell, args):
    set_belt(cell, args.speed)
    _, future = cell.start(cell.pack, PackTrays.Goal(
        tray_rows=args.rows, tray_cols=args.cols, num_trays=args.trays, item_class='pack_box'))
    begin = cell.now
    r = cell.wait(future, 3600.0).result
    placed = [p for p in r.placements if p.placed]
    e = np.array([(p.error_x, p.error_y, p.error_yaw) for p in placed if p.error_measured])
    size = np.hypot(e[:, 0], e[:, 1]) * 1e3
    return {
        'trays': r.trays_filled, 'layout': f'{args.rows} x {args.cols}', 'placed': len(placed),
        'measured': len(e), 'duration_s': round(cell.now - begin, 1),
        'failures': dict(Counter(p.failure.message for p in r.placements if not p.placed)),
        'error_mean_mm': round(size.mean(), 3), 'error_95_percent_mm': round(
            float(np.percentile(size, 95)), 3), 'error_max_mm': round(size.max(), 3),
        'yaw_max_deg': round(float(np.degrees(np.abs(e[:, 2]).max())), 3)}


def door(cell, args):
    """Open the door at random moments while sorting."""
    handle, future = cell.start(cell.sort, SortItems.Goal(item_count=100000))
    from_switch, from_push = [], []
    for _ in range(args.times):
        until = cell.now + random.uniform(2.0, 4.0)
        while cell.now < until or np.abs(cell.joints[-1][5:8]).max() < 3.0:
            time.sleep(0.0005)
        pushed = cell.joints[-1][0]
        sent = cell.cell_services['door'].call_async(
            cell.cell_services['door'].srv_type.Request(data=True))
        while not cell.door:
            time.sleep(0.0002)
        switched = cell.joints[-1][0]
        cell.wait(sent)
        time.sleep(1.0)
        after = np.array([j for j in list(cell.joints) if j[0] >= pushed])
        still = after[np.abs(after[:, 5:9]).max(axis=1) > 0.01][-1, 0]
        from_switch.append((still - switched) * 1e3)
        from_push.append((still - pushed) * 1e3)
        cell.call('door', False)
        while cell.door:
            time.sleep(0.01)
        while not cell.call('reset').success:
            time.sleep(0.1)
    cell.wait(handle.cancel_goal_async())
    cell.wait(future)
    return {'stops': args.times,
            'switch_to_standstill_ms': {'mean': round(float(np.mean(from_switch)), 1),
                                        'max': round(max(from_switch), 1)},
            'push_to_standstill_ms': {'mean': round(float(np.mean(from_push)), 1),
                                      'max': round(max(from_push), 1)}}


def cycle(cell, args):
    """25/305/25 mm cycle: carry three 1 kg blocks over 305 mm, return empty, and back again.

    Needs items:=items_cycle belt_speed:=0.25 and no other task.
    """
    half, z = 0.1525, -0.55

    def move(item_id, x, y, lift):
        item = next(i for i in cell.items if i.item_id == item_id)
        p, q = item.pose.position, item.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        goal = PickPlace.Goal(item_id=item_id, payload=1.0, lift=lift)
        goal.pick_pose.header.frame_id = goal.place_pose.header.frame_id = 'base_link'
        set_pose(goal.pick_pose.pose, (p.x, p.y, p.z), yaw)
        set_pose(goal.place_pose.pose, (x, y, z + item.size.z + 0.0005), 0.0)
        r = cell.wait(cell.start(cell.pick, goal)[1]).result
        assert r.success, r.failure.message
        return cell.now

    deadline = time.monotonic() + 60
    while len(cell.items) < 3 or min(i.pose.position.x for i in cell.items) < -0.2:
        assert time.monotonic() < deadline, 'start the cell with items:=items_cycle'
        time.sleep(0.01)
    cell.call('speed', 0.0)
    time.sleep(1.5)
    names = [i.item_id for i in sorted(cell.items, key=lambda i: -i.pose.position.x)]
    lanes = (-0.08, 0.0, 0.08)
    move(names[0], half, 0.0, 0.08)
    for name, y in zip(names[1:], (-0.08, 0.08)):
        move(name, half, y, 0.08)
    order = [names[1], names[0], names[2]]
    times, side = [], half
    for _ in range(args.times):
        side = -side
        released = [move(name, side, y, 0.025) for name, y in zip(order, lanes)]
        times += np.diff(released).tolist()  # from release to release: empty return and loaded move
    return {'cycles': len(times), 'payload_kg': 1.0, 'mean_s': round(float(np.mean(times)), 3),
            'max_s': round(max(times), 3), 'per_minute': round(60 / float(np.mean(times)), 1),
            'note': 'the empty return is 315 mm long, because the lanes are 80 mm apart'}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('what', choices=['sort', 'pack', 'door', 'cycle'])
    parser.add_argument('--speed', type=float, default=0.25, help='belt speed, m/s')
    parser.add_argument('--items', type=int, default=300)
    parser.add_argument('--trays', type=int, default=5)
    parser.add_argument('--rows', type=int, default=4)
    parser.add_argument('--cols', type=int, default=6)
    parser.add_argument('--times', type=int, default=20, help='door openings, or rounds of 3 items')
    parser.add_argument('--results', type=lambda p: Path(p).expanduser(), default='~/delta_results',
                        help='results_dir of the launch file')
    args = parser.parse_args()
    rclpy.init()
    cell = CellClient()
    cell.ready()
    wall, sim = time.monotonic(), cell.now
    result = {'test': args.what, **globals()[args.what](cell, args)}
    result['real_time_factor'] = round((cell.now - sim) / (time.monotonic() - wall), 2)
    text = json.dumps(result, indent=2)
    print(text)
    args.results.mkdir(parents=True, exist_ok=True)
    (args.results / f'benchmark_{args.what}_{time.strftime("%Y%m%d_%H%M%S")}.json').write_text(text)
    cell.close()
