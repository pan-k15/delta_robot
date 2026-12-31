"""Interfaces survive a real action, topic and service round trip."""
import threading

import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.serialization import deserialize_message, serialize_message
from robot_interfaces.action import PackTrays, PickPlace, SortItems
from robot_interfaces.msg import (ClassBin, ConveyorState, DetectedItem, DetectedItemArray,
                                  FailureReason, PlacementResult, ReasonCount)
from robot_interfaces.srv import SetConveyorSpeed


@pytest.fixture
def node():
    context = rclpy.Context()
    context.init()
    n = rclpy.create_node('test_interfaces', context=context)
    executor = MultiThreadedExecutor(context=context)
    executor.add_node(n)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    yield n
    executor.shutdown()
    context.shutdown()
    thread.join(timeout=5)


def wait(future, timeout=10.0):
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    assert done.wait(timeout), 'timed out'
    return future.result()


def test_failure_codes_are_unique():
    codes = {k: getattr(FailureReason, k) for k in
             ('NONE', 'OUT_OF_WORKSPACE', 'JOINT_LIMIT', 'BALL_JOINT_LIMIT', 'LEFT_ZONE',
              'PAYLOAD_TOO_HIGH', 'VACUUM_NOT_HELD', 'ITEM_DROPPED', 'SAFETY_STOP', 'CANCELED',
              'CONTROLLER_ERROR', 'NOT_DETECTED', 'NO_TARGET', 'ITEM_TOO_SMALL')}
    assert len(set(codes.values())) == len(codes)
    assert FailureReason().code == FailureReason.NONE


def test_messages_serialise():
    item = DetectedItem(item_id='i7', item_class='red_box')
    item.header.stamp.sec = 12
    item.pose.position.x = -0.2
    item.size.z = 0.08
    placed = PlacementResult(item_id='i7', tray=4, row=3, col=5, error_x=1e-4)
    result = SortItems.Result(by_reason=[
        ReasonCount(reason=FailureReason(code=FailureReason.LEFT_ZONE), count=3)])
    for msg in (DetectedItemArray(items=[item]), ConveyorState(position=1.5, speed=0.5),
                PackTrays.Result(placements=[placed]), result,
                SortItems.Goal(class_to_bin=[ClassBin(item_class='red_box', bin_id='bin_1')])):
        assert deserialize_message(serialize_message(msg), type(msg)) == msg


def test_pick_place_action_round_trip(node):
    def execute(handle):
        handle.publish_feedback(PickPlace.Feedback(phase=PickPlace.Feedback.PHASE_PICK))
        ok = handle.request.pick_on_moving_belt and handle.request.payload == 0.5
        handle.succeed()
        return PickPlace.Result(success=ok, cycle_time=0.25, failure=FailureReason(
            code=FailureReason.LEFT_ZONE, message=handle.request.item_id))

    ActionServer(node, PickPlace, 'pick_place', execute)
    client = ActionClient(node, PickPlace, 'pick_place')
    assert client.wait_for_server(timeout_sec=10.0)
    phases = []
    goal = PickPlace.Goal(item_id='i7', payload=0.5, pick_on_moving_belt=True)
    handle = wait(client.send_goal_async(
        goal, feedback_callback=lambda m: phases.append(m.feedback.phase)))
    assert handle.accepted
    result = wait(handle.get_result_async()).result
    assert result.success and result.cycle_time == 0.25
    assert result.failure.code == FailureReason.LEFT_ZONE and result.failure.message == 'i7'
    assert all(p == PickPlace.Feedback.PHASE_PICK for p in phases)


def test_conveyor_service_round_trip(node):
    def serve(request, response):
        response.success = request.speed == 0.5
        return response

    node.create_service(SetConveyorSpeed, 'set_speed', serve)
    client = node.create_client(SetConveyorSpeed, 'set_speed')
    assert client.wait_for_service(timeout_sec=10.0)
    assert wait(client.call_async(SetConveyorSpeed.Request(speed=0.5))).success
