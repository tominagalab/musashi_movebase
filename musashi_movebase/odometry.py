"""Publish body-frame velocity estimated from wheel feedback."""

import math
import time

from epos2_driver.msg import MotorFeedback
from musashi_movebase.kinematics import body_velocity
from nav_msgs.msg import Odometry


class WheelOdometry:
    """Estimate velocity using configured wheel geometry and motor polarity."""

    def __init__(self, node, wheels, clock):
        self._node = node
        self._wheels = wheels
        self._timeout = self._positive('odom.feedback_timeout_sec', 0.5)
        self._max_skew = self._positive('odom.max_feedback_skew_sec', 0.2)
        rate = self._positive('odom.publish_rate_hz', 10.0)
        if not 0.1 <= rate <= 100.0:
            raise ValueError('odom.publish_rate_hz must be between 0.1 and 100 Hz')
        body_velocity((0, 0, 0), wheels)
        self._feedback = [None, None, None]
        self._last_published_stamp_ns = 0
        self._last_ros_now_ns = node.get_clock().now().nanoseconds
        self._publisher = node.create_publisher(Odometry, 'odom', 10)
        self._subscriptions = [
            node.create_subscription(
                MotorFeedback, wheel.namespace + '/feedback',
                lambda message, i=index: self._on_feedback(i, message), 10)
            for index, wheel in enumerate(wheels)
        ]
        self._timer = node.create_timer(1.0 / rate, self._publish, clock=clock)

    def _positive(self, name, default):
        value = self._node.declare_parameter(name, default).value
        if not math.isfinite(value) or value <= 0.0:
            raise ValueError(f'{name} must be finite and positive')
        return value

    def _on_feedback(self, index, message):
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        previous = self._feedback[index]
        if (stamp_ns <= 0 or stamp_ns > self._node.get_clock().now().nanoseconds or
                (previous is not None and stamp_ns <= previous[1])):
            self._node.get_logger().warning(
                'Ignoring wheel feedback with an invalid, future, or non-increasing timestamp',
                throttle_duration_sec=5.0)
            return
        self._feedback[index] = (message.velocity_actual, stamp_ns, time.monotonic())

    def _publish(self):
        ros_now_ns = self._node.get_clock().now().nanoseconds
        if ros_now_ns < self._last_ros_now_ns:
            self._feedback = [None, None, None]
            self._last_published_stamp_ns = 0
            self._node.get_logger().warning(
                'ROS time moved backwards; waiting for new wheel feedback')
        self._last_ros_now_ns = ros_now_ns
        if any(sample is None for sample in self._feedback):
            self._node.get_logger().warning(
                'Waiting for feedback from all three wheels', throttle_duration_sec=5.0)
            return
        now = time.monotonic()
        stamps = [sample[1] for sample in self._feedback]
        if (any(now - sample[2] > self._timeout for sample in self._feedback) or
                any(ros_now_ns < stamp or ros_now_ns - stamp > self._timeout * 1e9
                    for stamp in stamps) or
                max(stamps) - min(stamps) > self._max_skew * 1e9):
            self._node.get_logger().warning(
                'Wheel feedback is stale, out of sync, or has a future timestamp; '
                'odometry publication is paused',
                throttle_duration_sec=5.0)
            return
        stamp_ns = max(stamps)
        if stamp_ns <= self._last_published_stamp_ns:
            return
        try:
            vx, vy, wz = body_velocity(
                [sample[0] for sample in self._feedback], self._wheels)
        except (ValueError, OverflowError, ZeroDivisionError) as error:
            self._node.get_logger().error(
                f'Cannot calculate odometry: {error}', throttle_duration_sec=5.0)
            return

        message = Odometry()
        message.header.stamp.sec = stamp_ns // 1_000_000_000
        message.header.stamp.nanosec = stamp_ns % 1_000_000_000
        message.header.frame_id = 'odom'
        message.child_frame_id = 'base_link'
        message.pose.pose.orientation.w = 1.0
        for index in (0, 7, 14, 21, 28, 35):
            message.pose.covariance[index] = 1e6
            message.twist.covariance[index] = 1e6
        message.twist.twist.linear.x = vx
        message.twist.twist.linear.y = vy
        message.twist.twist.angular.z = wz
        self._publisher.publish(message)
        self._last_published_stamp_ns = stamp_ns
