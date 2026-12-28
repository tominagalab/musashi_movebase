from rclpy.task import Future
from std_srvs.srv import SetBool


class MotorServices:
    def __init__(self, node, namespaces, timeout, group, clock):
        self._node = node
        self._namespaces = namespaces
        self._timeout = timeout
        self._group = group
        self._clock = clock
        self._clients = [
            node.create_client(SetBool, name + '/enable', callback_group=group)
            for name in namespaces
        ]

    async def request(self, index, enabled):
        client = self._clients[index]
        name = self._namespaces[index]
        if not client.service_is_ready():
            return False, f'{name}: enable service is unavailable', False
        request = SetBool.Request()
        request.data = enabled
        pending = client.call_async(request)
        completion = Future()

        def finish(future):
            if completion.done():
                if enabled:
                    self._node.get_logger().error(
                        f'{name}: late enable response; requesting disable again')
                    self._late_disable(index)
                return
            try:
                response = future.result()
                completion.set_result((response.success, f'{name}: {response.message}', False))
            except Exception as error:
                completion.set_result((False, f'{name}: service error: {error}', True))

        def timed_out():
            if not completion.done():
                completion.set_result((False, f'{name}: service timed out', True))

        timer = self._node.create_timer(
            self._timeout, timed_out, callback_group=self._group, clock=self._clock)
        pending.add_done_callback(finish)
        try:
            return await completion
        finally:
            self._node.destroy_timer(timer)

    def _late_disable(self, index):
        request = SetBool.Request()
        request.data = False
        future = self._clients[index].call_async(request)

        def report(result):
            try:
                response = result.result()
                if not response.success:
                    self._node.get_logger().error(f'Late disable failed: {response.message}')
            except Exception as error:
                self._node.get_logger().error(f'Late disable failed: {error}')

        future.add_done_callback(report)
