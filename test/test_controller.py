import os
import time
from pathlib import Path

import pytest
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Int32
from std_srvs.srv import SetBool

from musashi_movebase.movebase_node import MoveBase


@pytest.fixture
def rig(request):
    config = Path(__file__).resolve().parents[1] / 'config' / 'movebase.yaml'
    prefix = f'/musashi_movebase_test_{os.getpid()}'
    rclpy.init(args=[
        '--ros-args', '--params-file', str(config),
        '-r', f'/musashi_movebase/enable:={prefix}/base_enable',
        '-r', f'/cmd_vel:={prefix}/cmd_vel',
        '-p', 'hardware_configuration_confirmed:=' + str(
            getattr(request, 'param', True)).lower(),
        '-p', 'cmd_timeout_sec:=0.4',
        '-p', 'service_timeout_sec:=1.0',
        '-p', f'wheels.left.namespace:={prefix}/left_wheel',
        '-p', f'wheels.right.namespace:={prefix}/right_wheel',
        '-p', f'wheels.rear.namespace:={prefix}/rear_wheel',
    ])
    controller = MoveBase()
    fake = Node('fake_epos')
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(controller)
    executor.add_node(fake)
    calls = []
    messages = [[], [], []]
    fail = set()
    delay = set()
    for index, name in enumerate(('left_wheel', 'right_wheel', 'rear_wheel')):
        namespace = prefix + '/' + name

        def motor(request, response, index=index):
            calls.append((index, request.data))
            if (index, request.data) in delay:
                time.sleep(1.4)
            response.success = (index, request.data) not in fail
            response.message = 'ok' if response.success else 'simulated failure'
            return response

        fake.create_service(SetBool, namespace + '/enable', motor)
        fake.create_subscription(
            Int32, namespace + '/cmd_vel_rpm',
            lambda msg, index=index: messages[index].append(msg.data), 10)
    client = fake.create_client(SetBool, prefix + '/base_enable')
    publisher = fake.create_publisher(Twist, prefix + '/cmd_vel', 1)

    def wait(predicate, timeout=6.0):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        assert predicate()

    def enable(value):
        wait(client.service_is_ready)
        request = SetBool.Request()
        request.data = value
        result = client.call_async(request)
        wait(result.done)
        return result.result()

    yield fake, calls, messages, fail, delay, publisher, wait, enable
    executor.shutdown()
    controller.destroy_node()
    fake.destroy_node()
    rclpy.shutdown()


def test_commands_timeout_invalid_and_disable(rig):
    _, calls, messages, _, _, publisher, wait, enable = rig
    assert enable(True).success
    assert calls[:3] == [(0, True), (1, True), (2, True)]
    wait(lambda: publisher.get_subscription_count() > 0)
    command = Twist()
    command.linear.x = 0.1
    command.linear.y = 0.04
    publisher.publish(command)
    wait(lambda: all(any(value != 0 for value in motor) for motor in messages))
    wait(lambda: all(motor[-1] == 0 for motor in messages), timeout=2.0)
    publisher.publish(command)
    wait(lambda: all(motor[-1] != 0 for motor in messages))
    command.linear.x = float('nan')
    publisher.publish(command)
    wait(lambda: all(motor[-1] == 0 for motor in messages))
    assert enable(False).success
    assert calls[-3:] == [(0, False), (1, False), (2, False)]


def test_failed_enable_rolls_back_and_requires_fresh_command(rig):
    _, calls, messages, fail, _, publisher, wait, enable = rig
    fail.add((1, True))
    result = enable(True)
    assert not result.success
    assert 'simulated failure' in result.message
    assert calls == [(0, True), (1, True), (0, False), (1, False), (2, False)]
    fail.clear()
    command = Twist()
    command.linear.x = 0.5
    command.linear.y = 0.04
    publisher.publish(command)
    assert enable(True).success
    wait(lambda: all(motor for motor in messages))
    assert all(motor[-1] == 0 for motor in messages)
    publisher.publish(command)
    wait(lambda: all(motor[-1] != 0 for motor in messages))


def test_timed_out_enable_prevents_reenable_and_requests_disable(rig):
    _, calls, _, _, delay, _, wait, enable = rig
    delay.add((0, True))
    result = enable(True)
    assert not result.success
    assert 'timed out' in result.message
    assert 'uncertain' in result.message
    wait(lambda: calls.count((0, False)) >= 2)
    assert not enable(True).success


def test_failed_disable_locks_out_enabling(rig):
    _, _, _, fail, _, _, _, enable = rig
    assert enable(True).success
    fail.add((1, False))
    result = enable(False)
    assert not result.success
    assert 'uncertain' in result.message
    fail.clear()
    assert not enable(True).success


@pytest.mark.parametrize('rig', [False], indirect=True)
def test_unconfirmed_configuration_cannot_enable(rig):
    _, calls, _, _, _, _, _, enable = rig
    assert not enable(True).success
    assert not calls
