import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_srvs.srv import SetBool

from musashi_movebase.motor_services import MotorServices


class ActiveFinger(Node):
    def __init__(self):
        super().__init__('musashi_active_finger')
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._group = ReentrantCallbackGroup()
        timeout = self.declare_parameter('service_timeout_sec', 5.0).value
        if not math.isfinite(timeout) or timeout <= 0.0:
            raise ValueError('service_timeout_sec must be finite and positive')
        namespaces = [
            self.declare_parameter('left_namespace', '/epos2/left_active_finger').value,
            self.declare_parameter('right_namespace', '/epos2/right_active_finger').value,
        ]
        if (len(set(namespaces)) != 2 or any(
                not name.startswith('/') or name.endswith('/') for name in namespaces)):
            raise ValueError('finger namespaces must be distinct absolute names without trailing /')
        odom_topic = self.declare_parameter('odom_topic', '/odom').value
        self._motors = MotorServices(self, namespaces, timeout, self._group, self._steady_clock)
        self._last_odometry = None
        self._busy = False
        self.create_subscription(Odometry, odom_topic, self._on_odometry, 10)
        self.create_service(SetBool, '~/enable', self._on_enable, callback_group=self._group)
        self.get_logger().warning(
            'No trained model is configured; inference and motor enabling are unavailable.')

    def _on_odometry(self, message):
        self._last_odometry = message

    async def _on_enable(self, request, response):
        if self._busy:
            response.message = 'Another motor operation is in progress'
            return response
        if request.data:
            response.message = 'Motor enabling is unavailable until model and safety settings are implemented'
            return response
        self._busy = True
        failures = []
        try:
            for index in range(2):
                success, message, _ = await self._motors.request(index, False)
                if not success:
                    failures.append(message)
            response.success = not failures
            response.message = '; '.join(failures) if failures else 'Both motors disabled'
            if failures:
                self.get_logger().error(response.message)
            return response
        finally:
            self._busy = False


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ActiveFinger()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
