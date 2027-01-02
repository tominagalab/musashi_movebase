import os
from pathlib import Path
import time

from epos2_driver.msg import MotorFeedback
from musashi_movebase.movebase_node import MoveBase
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node


def test_feedback_to_odometry_and_stale_recovery():
    config = Path(__file__).resolve().parents[1] / 'config' / 'movebase.yaml'
    prefix = f'/wheel_odom_test_{os.getpid()}'
    rclpy.init(args=[
        '--ros-args', '--params-file', str(config),
        '-r', f'/musashi_movebase/enable:={prefix}/enable',
        '-r', f'/cmd_vel:={prefix}/cmd_vel',
        '-r', f'/odom:={prefix}/odom',
        '-p', f'wheels.left.namespace:={prefix}/left',
        '-p', f'wheels.right.namespace:={prefix}/right',
        '-p', f'wheels.rear.namespace:={prefix}/rear',
        '-p', 'odom.feedback_timeout_sec:=0.5',
        '-p', 'odom.max_feedback_skew_sec:=0.2',
    ])
    controller = MoveBase()
    fake = Node('fake_wheel_feedback')
    executor = SingleThreadedExecutor()
    executor.add_node(controller)
    executor.add_node(fake)
    received = []
    fake.create_subscription(Odometry, prefix + '/odom', received.append, 10)
    publishers = [
        fake.create_publisher(MotorFeedback, prefix + '/' + name + '/feedback', 10)
        for name in ('left', 'right', 'rear')
    ]

    def wait(predicate, timeout=5.0):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        assert predicate()

    def spin_for(duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)

    def feedback(indices, stamp=None, rpms=(173, -173, 0)):
        if stamp is None:
            stamp = fake.get_clock().now().to_msg()
        for index in indices:
            message = MotorFeedback()
            message.header.stamp = stamp
            message.velocity_actual = rpms[index]
            publishers[index].publish(message)
        return stamp

    try:
        wait(lambda: all(publisher.get_subscription_count() for publisher in publishers))
        feedback((0, 1))
        spin_for(0.2)
        assert not received
        stamp = feedback((0, 1, 2))
        wait(lambda: bool(received))
        odom = received[-1]
        assert odom.header.stamp == stamp
        assert (odom.header.frame_id, odom.child_frame_id) == ('odom', 'base_link')
        assert odom.twist.twist.linear.x == pytest.approx(0.1, abs=0.001)
        assert odom.twist.twist.linear.y == pytest.approx(0.0, abs=0.001)
        assert odom.twist.twist.angular.z == pytest.approx(0.0, abs=0.001)
        assert odom.pose.pose.orientation.w == 1.0
        assert all(odom.pose.covariance[i] == 1e6 for i in (0, 7, 14, 21, 28, 35))
        assert all(odom.twist.covariance[i] == 1e6 for i in (0, 7, 14, 21, 28, 35))

        for rpms, expected in (
                ((-100, -100, 199), (0.0, 0.1, 0.0)),
                ((-40, -40, -40), (0.0, 0.0, 0.1))):
            received.clear()
            stamp = feedback((0, 1, 2), rpms=rpms)
            wait(lambda: any(message.header.stamp == stamp for message in received))
            twist = received[-1].twist.twist
            assert (twist.linear.x, twist.linear.y, twist.angular.z) == \
                pytest.approx(expected, abs=0.001)

        spin_for(0.7)
        received.clear()
        feedback((0, 1, 2), stamp)
        spin_for(0.2)
        assert not received
        feedback((0, 1))
        spin_for(0.2)
        assert not received
        feedback((0, 1, 2))
        wait(lambda: bool(received))

        spin_for(0.7)
        received.clear()
        old_stamp = (fake.get_clock().now() - Duration(seconds=0.3)).to_msg()
        feedback((0,), old_stamp)
        feedback((1, 2))
        spin_for(0.15)
        assert not received
        future_stamp = (fake.get_clock().now() + Duration(seconds=10.0)).to_msg()
        feedback((0,), future_stamp)
        feedback((0, 1, 2))
        wait(lambda: bool(received))
    finally:
        executor.shutdown()
        controller.destroy_node()
        fake.destroy_node()
        rclpy.shutdown()
