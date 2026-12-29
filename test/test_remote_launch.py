import os
from pathlib import Path
import signal
import subprocess
import time

from geometry_msgs.msg import Twist
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Joy


PACKAGE = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize(
    ('scale_x', 'scale_y', 'scale_yaw', 'button'),
    [(0.1, 0.1, 0.3, 9), (0.2, 0.1, 0.4, 10)],
)
def test_remote_launch_mapping_and_enable(tmp_path, monkeypatch, scale_x, scale_y, scale_yaw, button):
    domain = 100 + os.getpid() % 100
    env = os.environ.copy()
    env.update(
        ROS_DOMAIN_ID=str(domain),
        ROS_LOCALHOST_ONLY='1',
        ROS_LOG_DIR=str(tmp_path / 'ros-log'),
        PYTHONDONTWRITEBYTECODE='1',
    )
    env.pop('ROS_NAMESPACE', None)
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    config = (PACKAGE / 'config' / 'dualsense.yaml').read_text(encoding='utf-8')
    config = config.replace('device_id: 0', 'device_id: 2147483647')
    config = config.replace('enable_button: 9', f'enable_button: {button}')
    config = config.replace('x: 0.1', f'x: {scale_x}')
    config = config.replace('y: 0.1', f'y: {scale_y}')
    config = config.replace('yaw: 0.3', f'yaw: {scale_yaw}')
    config_path = tmp_path / 'dualsense.yaml'
    config_path.write_text(config, encoding='utf-8')
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    node = rclpy.create_node('remote_launch_test', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    received = []
    node.create_subscription(Twist, '/cmd_vel', received.append, 10)
    publisher = node.create_publisher(Joy, '/joy', 10)

    log_path = tmp_path / 'launch.log'
    with log_path.open('w+', encoding='utf-8') as log:
        process = subprocess.Popen(
            ['ros2', 'launch', str(PACKAGE / 'launch' / 'bringup_remote.launch.py'),
             f'config:={config_path}'],
            env=env, stdout=log, stderr=subprocess.STDOUT,
        )

        def wait_for(expected):
            received.clear()
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline and process.poll() is None:
                publisher.publish(message)
                executor.spin_once(timeout_sec=0.1)
                if any((value.linear.x, value.linear.y, value.angular.z) ==
                       pytest.approx(expected, abs=1e-6) for value in received):
                    return
            log.flush()
            pytest.fail('Expected command not received:\n' + log_path.read_text(encoding='utf-8'))

        try:
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline and process.poll() is None:
                executor.spin_once(timeout_sec=0.1)
                if publisher.get_subscription_count() and {
                    'game_controller', 'teleop_twist_joy'
                }.issubset(node.get_node_names()):
                    break
            else:
                log.flush()
                pytest.fail('Remote nodes did not start:\n' + log_path.read_text(encoding='utf-8'))
            message = Joy()
            message.axes = [1.0, 1.0, 1.0, 0.0, 0.0, 0.0]
            message.buttons = [0] * 21
            deadline = time.monotonic() + 0.5
            while time.monotonic() < deadline:
                publisher.publish(message)
                executor.spin_once(timeout_sec=0.1)
            assert not any(
                value.linear.x or value.linear.y or value.angular.z for value in received)
            message.buttons[button] = 1
            wait_for((scale_x, scale_y, scale_yaw))
            message.axes = [-1.0, -1.0, -1.0, 0.0, 0.0, 0.0]
            wait_for((-scale_x, -scale_y, -scale_yaw))
            message.buttons[button] = 0
            wait_for((0.0, 0.0, 0.0))
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)
