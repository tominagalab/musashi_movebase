import os
import time
from pathlib import Path

import pytest
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import SetBool

from musashi_movebase.active_finger_node import ActiveFinger


@pytest.fixture
def rig():
    config = Path(__file__).resolve().parents[1] / 'config' / 'active_finger.yaml'
    prefix = f'/musashi_finger_test_{os.getpid()}'
    rclpy.init(args=[
        '--ros-args', '--params-file', str(config),
        '-r', f'/musashi_active_finger/enable:={prefix}/finger_enable',
        '-p', 'service_timeout_sec:=1.0',
        '-p', f'odom_topic:={prefix}/odom',
        '-p', f'left_namespace:={prefix}/left_active_finger',
        '-p', f'right_namespace:={prefix}/right_active_finger',
    ])
    controller = ActiveFinger()
    fake = Node('fake_finger_epos')
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(controller)
    executor.add_node(fake)
    calls = []
    failures = set()
    delays = set()
    for index, name in enumerate(('left_active_finger', 'right_active_finger')):
        def motor(request, response, index=index):
            calls.append((index, request.data))
            if index in delays:
                time.sleep(1.4)
            response.success = index not in failures
            response.message = 'ok' if response.success else 'simulated failure'
            return response

        fake.create_service(SetBool, prefix + '/' + name + '/enable', motor)
    client = fake.create_client(SetBool, prefix + '/finger_enable')
    publisher = fake.create_publisher(Odometry, prefix + '/odom', 10)

    def wait(predicate, timeout=6.0):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        assert predicate()

    def enable(value):
        wait(lambda: client.service_is_ready() and
             all(motor.service_is_ready() for motor in controller._motors._clients))
        request = SetBool.Request()
        request.data = value
        result = client.call_async(request)
        wait(result.done)
        return result.result()

    yield controller, fake, calls, failures, delays, publisher, wait, enable, prefix
    executor.shutdown()
    controller.destroy_node()
    fake.destroy_node()
    rclpy.shutdown()


def test_node_name_service_and_yaml_parameters(tmp_path):
    config = Path(__file__).resolve().parents[1] / 'config' / 'active_finger.yaml'
    config_text = config.read_text(encoding='utf-8').replace(
        'odom_topic: /odom', 'odom_topic: /finger_test_odom')
    config_path = tmp_path / 'active_finger.yaml'
    config_path.write_text(config_text, encoding='utf-8')
    rclpy.init(args=['--ros-args', '--params-file', str(config_path)])
    controller = None
    try:
        controller = ActiveFinger()
        assert controller.get_name() == 'musashi_active_finger'
        assert controller.get_parameter('odom_topic').value == '/finger_test_odom'
        assert '/musashi_active_finger/enable' in dict(controller.get_service_names_and_types())
    finally:
        if controller is not None:
            controller.destroy_node()
        rclpy.shutdown()


def test_enable_rejected_and_odometry_does_not_command_motors(rig):
    controller, fake, calls, _, _, publisher, wait, enable, prefix = rig
    assert not enable(True).success
    assert not calls
    wait(lambda: publisher.get_subscription_count() > 0)
    message = Odometry()
    message.twist.twist.linear.x = 1.2
    message.twist.twist.angular.z = 0.3
    publisher.publish(message)
    wait(lambda: controller._last_odometry is not None)
    assert controller._last_odometry.twist.twist.linear.x == 1.2
    assert fake.count_publishers(prefix + '/left_active_finger/cmd_vel_rpm') == 0
    assert fake.count_publishers(prefix + '/right_active_finger/cmd_vel_rpm') == 0
    assert not calls


def test_disable_calls_both_motors_and_reports_failures(rig):
    _, _, calls, failures, _, _, _, enable, _ = rig
    assert enable(False).success
    assert calls == [(0, False), (1, False)]
    calls.clear()
    failures.add(0)
    result = enable(False)
    assert not result.success
    assert 'simulated failure' in result.message
    assert calls == [(0, False), (1, False)]


def test_disable_timeout_still_attempts_other_motor(rig):
    _, _, calls, _, delays, _, _, enable, _ = rig
    delays.add(0)
    result = enable(False)
    assert not result.success
    assert 'timed out' in result.message
    assert calls == [(0, False), (1, False)]
