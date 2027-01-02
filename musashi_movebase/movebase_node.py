"""3輪オムニ台車の速度指令をEPOS2ドライバへ中継するROS 2ノード。

``cmd_vel`` を購読し、各車輪のモータ軸速度をrpmで発行する。
``~/enable`` サービスは3台の車輪をまとめて有効・無効にする。
車輪フィードバックから車体速度を推定し、``odom`` を発行する。
車輪速度の計算はkinematics.py、ドライバへのサービス要求は
motor_services.pyに分けている。
"""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Int32
from std_srvs.srv import SetBool

from musashi_movebase.kinematics import Wheel, wheel_commands
from musashi_movebase.motor_services import MotorServices
from musashi_movebase.odometry import WheelOdometry


class MoveBase(Node):
    """パラメータ、ROS通信、車輪の指令状態を管理する。"""

    def __init__(self):
        # Node名はROS上では通常 /musashi_movebase になる。
        # launch時の名前変更や名前空間によって実際の名前は変わる。
        super().__init__('musashi_movebase')

        # 指令途絶とサービス応答の待ち時間は、ROS時刻の停止や巻き戻りに
        # 影響されない単調時計で測る。ReentrantCallbackGroupにより、
        # サービス応答待ち中もクライアントやタイマーの処理を進められる。
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._group = ReentrantCallbackGroup()

        # declare_parameterはパラメータをノードに登録する。.valueで、起動時に
        # 指定されたYAMLの値、指定がなければ第2引数の既定値を取り出せる。
        # hardware_configuration_confirmedがfalseの間は車輪を有効化しない。
        self._confirmed = self.declare_parameter(
            'hardware_configuration_confirmed', False).value

        # cmd_timeout_sec: cmd_velの受信が途絶えてから停止指令に切り替える秒数。
        # service_timeout_sec: 各車輪ドライバのサービス応答を待つ秒数。
        # publish_rate_hz: 車輪速度指令を繰り返し送る頻度[Hz]。
        self._timeout = self._positive('cmd_timeout_sec', 3.0)
        self._service_timeout = self._positive('service_timeout_sec', 5.0)
        rate = self._positive('publish_rate_hz', 10.0)
        if not 0.1 <= rate <= 100.0:
            raise ValueError('publish_rate_hz must be between 0.1 and 100 Hz')

        # 台車の並進速度の大きさ[m/s]と角速度[rad/s]の上限。
        # 運動学側で指令を制限するが、設定自体も機体の上限を超えないよう検証する。
        self._max_linear = self._positive('max_linear_speed', 3.0)
        self._max_angular = self._positive('max_angular_speed', 2.0 * math.pi)
        if self._max_linear > 3.0 or self._max_angular > 2.0 * math.pi:
            raise ValueError('velocity limits exceed 3 m/s or 2*pi rad/s')

        # wheels.left / right / rear の設定を読み、重複する接続先を拒否する。
        # 各車輪の具体的なパラメータの単位と検証は _read_wheel を参照。
        self._wheels = [self._read_wheel(name) for name in ('left', 'right', 'rear')]
        if len({wheel.namespace for wheel in self._wheels}) != 3:
            raise ValueError('wheel namespaces must be distinct')

        # Publisherはトピックへメッセージを送るためのROS通信口。
        # 各ドライバの <namespace>/cmd_vel_rpm へInt32型で送る。
        # 最後の1は送信キューの深さで、古い指令を長く保持しないために小さくする。
        self._publishers = [
            self.create_publisher(Int32, wheel.namespace + '/cmd_vel_rpm', 1)
            for wheel in self._wheels
        ]

        # MotorServicesは各ドライバの <namespace>/enable を呼び出す
        # サービスクライアントを管理し、非同期の応答とタイムアウトを扱う。
        self._motors = MotorServices(
            self, [wheel.namespace for wheel in self._wheels],
            self._service_timeout, self._group, self._steady_clock)

        # 起動時は有効化せず、新しいcmd_velを受け取るまで速度0とする。
        # _busyは車輪の操作中、_uncertainはドライバ応答などから実状態を
        # 確定できない状態を表す。これらはモータからの状態フィードバックではない。
        self._enabled = False
        self._busy = False
        self._uncertain = False
        self._last_command = None
        self._command = (0.0, 0.0, 0.0)

        # Subscriptionは受信時にコールバックを呼ぶ。ここではTwist型の
        # cmd_velを受け取り、_on_commandで内容と受信時刻を保存する。
        # ~/enableの「~」は自ノード名を表し、既定では /musashi_movebase/enable。
        self.create_subscription(Twist, 'cmd_vel', self._on_command, 1)
        self.create_service(
            SetBool, '~/enable', self._on_enable, callback_group=self._group)

        # タイマーが一定周期で_publishを呼ぶ。時計を指定することで、
        # シミュレーション時刻が停止していても指令の期限を確認できる。
        self.create_timer(1.0 / rate, self._publish, clock=self._steady_clock)
        try:
            self._odometry = WheelOdometry(self, self._wheels, self._steady_clock)
        except ValueError as error:
            self._odometry = None
            self.get_logger().error(f'Odometry is disabled: {error}')
        if not self._confirmed:
            self.get_logger().warning(
                'Hardware configuration is unconfirmed; motor enabling is blocked.')

    def _positive(self, name, default):
        """有限かつ正の数値パラメータを宣言して返す。"""
        value = self.declare_parameter(name, default).value
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f'{name} must be finite and positive')
        return value

    def _read_wheel(self, name):
        """1車輪の設定を検証し、運動学計算用のWheelにまとめる。"""
        prefix = f'wheels.{name}.'

        # namespaceはドライバのトピックとサービスの接続先。
        # 「/」から始まり、末尾に「/」を付けない絶対名を使う。
        namespace = self.declare_parameter(prefix + 'namespace', '').value
        if not namespace.startswith('/') or namespace.endswith('/'):
            raise ValueError(f'{prefix}namespace must be absolute without a trailing slash')
        # 古い直交座標の設定を検出するためだけにx・yを宣言する。
        # 極座標と併記された場合も無視せず、誤った配置での起動を防ぐ。
        for legacy_name in ('x', 'y'):
            legacy = self.declare_parameter(prefix + legacy_name, Parameter.Type.DOUBLE)
            if legacy.type_ != Parameter.Type.NOT_SET:
                raise ValueError(
                    f'{prefix}{legacy_name} is no longer supported; '
                    'use position_radius and position_angle')
        # position_radiusはbase_link原点から車輪中心までの距離[m]（0以上）、
        # position_angleは+x方向から反時計回りを正とする位置角[rad]。
        # 型だけを指定して既定値を設けず、設定漏れを起動時に検出する。
        position_radius = self.declare_parameter(
            prefix + 'position_radius', Parameter.Type.DOUBLE).value
        position_angle = self.declare_parameter(
            prefix + 'position_angle', Parameter.Type.DOUBLE).value
        if (position_radius is None or not math.isfinite(position_radius) or
                position_radius < 0.0):
            raise ValueError(f'{prefix}position_radius must be finite and non-negative')
        if position_angle is None or not math.isfinite(position_angle):
            raise ValueError(f'{prefix}position_angle must be finite')
        # drive_angle[rad]は車輪の正回転による台車の駆動方向であり、
        # 車輪の位置角position_angleとは別の値。
        angle = self.declare_parameter(prefix + 'drive_angle', 0.0).value
        if not math.isfinite(angle):
            raise ValueError(f'{prefix}drive_angle must be finite')
        # 運動学計算では直交座標を使うため、極座標をbase_linkのx・yに変換する。
        x = position_radius * math.cos(position_angle)
        y = position_radius * math.sin(position_angle)

        # 旧gear_ratioは合計比のため、新しい2つの比と混同しないよう拒否する。
        legacy = self.declare_parameter(prefix + 'gear_ratio', Parameter.Type.DOUBLE)
        if legacy.type_ != Parameter.Type.NOT_SET:
            raise ValueError(
                f'{prefix}gear_ratio is no longer supported; '
                'use gearhead_ratio and belt_ratio')
        # radiusは車輪半径[m]。各比は入力軸回転数÷出力軸回転数。
        # directionは駆動方向に対応するモータ指令の符号（1または-1）、
        # max_motor_rpmはモータ軸の速度上限[rpm]。ドライバの設定にも合わせる。
        radius = self._positive(prefix + 'radius', 0.1)
        ratios = []
        for ratio_name in ('gearhead_ratio', 'belt_ratio'):
            ratio = self.declare_parameter(prefix + ratio_name, Parameter.Type.DOUBLE).value
            if ratio is None or not math.isfinite(ratio) or ratio <= 0.0:
                raise ValueError(f'{prefix}{ratio_name} must be finite and positive')
            ratios.append(ratio)
        if not math.isfinite(ratios[0] * ratios[1]) or ratios[0] * ratios[1] == 0.0:
            raise ValueError(f'{prefix}combined gear ratio must be finite and positive')
        direction = self.declare_parameter(prefix + 'direction', 1).value
        limit = self.declare_parameter(prefix + 'max_motor_rpm', 8000).value
        if direction not in (-1, 1) or not 1 <= limit <= 2147483647:
            raise ValueError(f'{prefix}direction or max_motor_rpm is invalid')
        return Wheel(namespace, x, y, angle, radius, *ratios, direction, limit)

    def _on_command(self, message):
        """cmd_velの受信時に呼ばれ、平面速度と受信時刻を保存する。"""
        # Twistのlinearは並進速度[m/s]、angularは角速度[rad/s]。
        # この台車で使用するのはlinear.x、linear.y、angular.zだけ。
        values = (
            message.linear.x, message.linear.y, message.linear.z,
            message.angular.x, message.angular.y, message.angular.z,
        )
        # NaNや無限大、平面外の指令は使わない。有効中なら速度0を送る。
        if not all(math.isfinite(value) for value in values) or any(
                value != 0.0 for value in (values[2], values[3], values[4])):
            self.get_logger().error('Invalid or non-planar cmd_vel; stopping.')
            self._last_command = None
            self._publish()
            return
        # 無効中や有効・無効の切替中に受けた指令は保存しない。
        # 有効化後に改めて指令を受ける必要がある。
        if self._enabled and not self._busy:
            self._command = (values[0], values[1], values[5])
            self._last_command = time.monotonic()

    def _publish(self):
        """定期的に車輪速度を送る。期限切れや切替中は速度0を送る。"""
        # 無効かつ操作中でもない場合は送信しない。
        if not self._enabled and not self._busy:
            return

        # 新しい有効な指令がある場合のみ運動学計算を行う。
        # それ以外は0のままにする。期限の判定には単調時刻を使う。
        commands = [0, 0, 0]
        if (self._enabled and not self._busy and self._last_command is not None and
                time.monotonic() - self._last_command < self._timeout):
            # wheel_commandsは台車速度を各モータ軸のrpmへ変換し、
            # 台車と各車輪に設定された速度上限を適用する。
            try:
                commands = wheel_commands(
                    *self._command, self._wheels, self._max_linear, self._max_angular)
            except (OverflowError, ValueError, ZeroDivisionError) as error:
                self._last_command = None
                self.get_logger().error(f'Cannot calculate wheel commands: {error}')
        # 車輪ごとにInt32メッセージを作り、対応するPublisherから送信する。
        # 送信自体は実機での実行成功を保証しない。独立した非常停止が必要。
        for publisher, rpm in zip(self._publishers, commands):
            message = Int32()
            message.data = rpm
            publisher.publish(message)

    async def _on_enable(self, request, response):
        """SetBool要求に応じて、車輪3台を順に有効・無効にする。"""
        # サービスの要求値dataがtrueなら有効化、falseなら無効化。
        # 応答を待つ間にも別の要求が届き得るため、操作の重複を拒否する。
        if self._busy:
            response.message = 'Another motor operation is in progress'
            return response
        # 実機設定が未確認、またはモータ状態が不明な場合は有効化を拒否する。
        # 他の操作中でなければ、無効化要求はどちらの場合でも試行できる。
        if request.data and (not self._confirmed or self._uncertain):
            response.message = (
                'Hardware configuration is unconfirmed or motor state is uncertain')
            return response
        # 操作前に保存済み指令を破棄し、速度0を送ってからドライバへ要求する。
        self._busy = True
        self._enabled = False
        self._last_command = None
        self._publish()
        failures = []
        try:
            # awaitで応答を待つ間、ROSの他のコールバックも実行できる。
            # 無効化時は失敗があっても残りの車輪への要求を続ける。
            for index in range(len(self._wheels)):
                success, message, uncertain = await self._motors.request(index, request.data)
                self._uncertain |= uncertain or (not request.data and not success)
                if not success:
                    failures.append(message)
                    if request.data:
                        break
            # 一部の有効化に失敗した場合、既に有効化された車輪も含めて
            # 全車輪の無効化を試みる。失敗や通信途絶時の成功は保証されない。
            if request.data and failures:
                for index in range(len(self._wheels)):
                    success, message, uncertain = await self._motors.request(index, False)
                    self._uncertain |= uncertain or not success
                    if not success:
                        failures.append('rollback: ' + message)
            # タイムアウトなどで状態が不明になった場合は、成功を返さず、
            # このノードの再起動まで再有効化を拒否する。
            if self._uncertain:
                failures.append(
                    'Motor state uncertain; inspect hardware and restart controller and driver')
            response.success = not failures
            response.message = '; '.join(failures) if failures else (
                'All motors enabled; a new cmd_vel is required' if request.data
                else 'All motors disabled')
            self._enabled = response.success and request.data
            if failures:
                self.get_logger().error(response.message)
            return response
        finally:
            # 成否にかかわらず操作中フラグを解除する。
            self._busy = False


def main(args=None):
    """ROS通信を初期化し、停止要求までノードの処理を続ける。"""
    # console_scriptsからこのmainが呼ばれる。rclpy.initでROS通信を準備する。
    rclpy.init(args=args)
    node = None
    try:
        node = MoveBase()
        # spinは購読・サービス・タイマーのコールバックを処理し続ける。
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Ctrl-Cやエラー時にもノードとROS通信の資源を解放する。
        # 終了時の実機停止は保証しないため、別途安全対策が必要。
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
