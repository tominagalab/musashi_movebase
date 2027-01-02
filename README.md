# musashi_movebase

## 1. 概要

3輪オムニ移動台車向けのROS 2パッケージです。移動台車ノードは`geometry_msgs/msg/Twist`の
`cmd_vel`を受け取り、各車輪のモータ軸速度を`epos2_driver`の
`<namespace>/cmd_vel_rpm`（`std_msgs/msg/Int32`）へ送ります。3台の
`<namespace>/enable`サービスを一括操作します。3車輪のモータ速度フィードバックから
車体速度を推定し、記録用の`/odom`を発行します。

車輪直径115 mmと中心距離200 mmは実測値で、車輪の取付角と回転方向は確認済みです。
**速度単位や速度上限なども実機に合わせて確認してください。既定ではモータを
有効化できません。** 台車を安全に浮かせ、低速度から
動作と方向を確認してください。非常停止装置を別途用意してください。
このノードは安全認証された制御装置ではありません。

### 車輪用モータ・ギアヘッド

| 項目 | 仕様 |
|---|---|
| 組み合わせ製品番号 | 402385 |
| モータ | Maxon RE 40、150 W |
| ギアヘッド | プラネタリギアヘッド GP 42 C、製品番号 260551、減速比 6:1 |
| エンコーダ | HEDL 5540、500カウント、3チャンネル |

ギアヘッド出力軸から車輪軸へベルト・プーリを介して2:1で減速して伝達します。
仕様とドライバ側の設定も実機と照合してください。

### ノード構成

| 実行ファイル・ROSノード名 | 役割 |
|---|---|
| `movebase`・`musashi_movebase` | 3輪の速度指令・有効無効と車体速度の推定を管理 |

`movebase`のエントリポイントは
[`musashi_movebase/movebase_node.py`](./musashi_movebase/movebase_node.py)の`main`です。
[`launch/musashi_movebase.launch.py`](./launch/musashi_movebase.launch.py)は
台車ノードを起動します。`epos2_driver`は別途起動してください。
[`launch/bringup_remote.launch.py`](./launch/bringup_remote.launch.py)はリモート操作用の
`joy`と`teleop_twist_joy`のみを起動します。

![musashi_movebaseとepos2_driver間のトピックとサービス](./docs/images/node_interfaces.svg)

#### movebaseノードのトピック・サービス

次はルート名前空間・既定設定での名前です。車輪の名前空間は
[`config/movebase.yaml`](./config/movebase.yaml)の`wheels.<名前>.namespace`で変更できます。

| 種別 | 名前 | 型 | 用途 |
|---|---|---|---|
| Subscribe | `/cmd_vel` | `geometry_msgs/msg/Twist` | 台車の速度指令。`linear.x`・`linear.y`は並進速度[m/s]、`angular.z`は旋回速度[rad/s] |
| Subscribe | `/epos2/left_wheel/feedback` | `epos2_driver/msg/MotorFeedback` | 左車輪モータの実測値 |
| Subscribe | `/epos2/right_wheel/feedback` | `epos2_driver/msg/MotorFeedback` | 右車輪モータの実測値 |
| Subscribe | `/epos2/rear_wheel/feedback` | `epos2_driver/msg/MotorFeedback` | 後方車輪モータの実測値 |
| Publish | `/odom` | `nav_msgs/msg/Odometry` | 車体座標系の推定速度。位置・姿勢は未推定 |
| Publish | `/epos2/left_wheel/cmd_vel_rpm` | `std_msgs/msg/Int32` | 左車輪のモータ軸速度指令[rpm] |
| Publish | `/epos2/right_wheel/cmd_vel_rpm` | `std_msgs/msg/Int32` | 右車輪のモータ軸速度指令[rpm] |
| Publish | `/epos2/rear_wheel/cmd_vel_rpm` | `std_msgs/msg/Int32` | 後方車輪のモータ軸速度指令[rpm] |
| Service（サーバ） | `/musashi_movebase/enable` | `std_srvs/srv/SetBool` | `true`で3輪を有効化、`false`で停止・無効化 |
| Service（クライアント） | `/epos2/left_wheel/enable` | `std_srvs/srv/SetBool` | 左車輪のドライバに有効・無効を要求 |
| Service（クライアント） | `/epos2/right_wheel/enable` | `std_srvs/srv/SetBool` | 右車輪のドライバに有効・無効を要求 |
| Service（クライアント） | `/epos2/rear_wheel/enable` | `std_srvs/srv/SetBool` | 後方車輪のドライバに有効・無効を要求 |

`/cmd_vel`の全成分は有限値で、未使用の`linear.z`・`angular.x`・`angular.y`は
0である必要があります。不正な指令や指令途絶時は、車輪の有効中に停止指令を出します。
車輪速度の発行と`/cmd_vel`の購読はReliable、Volatile、深さ1です。
サービス応答の`success`と`message`で、操作結果またはエラーを確認してください。

#### 車体速度オドメトリ

各車輪の`velocity_actual`を**モータ軸rpm**として読み、各車輪の半径・取付位置・
駆動方向・符号・ギアヘッド比・ベルト比から、`base_link`における`linear.x`、
`linear.y` [m/s]、`angular.z` [rad/s]を推定します。EPOS2の実際の速度単位がrpm
であることと、フィードバックの符号を実機で確認してください。ドライバの
`output_shaft_velocity`は使用しません。

車輪の空転・滑りなどを考慮しない推定値であり、地面に対する車体速度の直接計測値
ではありません。車輪直径115 mmと中心距離200 mmは実測値で、位置角・駆動方向・
回転符号も確認済みです。フィードバックの符号と伝達比は実機設定と照合してください。
エンコーダ分解能は速度
フィードバックを利用するこの換算には直接使用しません。

`header.frame_id`は`odom`、`child_frame_id`は`base_link`です。`header.stamp`は
使用した3車輪のフィードバック取得完了時刻のうち最新の時刻です。各車輪・各値は
逐次取得され、同時刻の測定ではありません。ドライバと本ノードのROS時刻の同期が
必要です。3車輪すべての値が揃い、受信・時刻が新鮮で、測定時刻の差が設定範囲内
の場合だけ発行します。時刻が未来、巻き戻り、またはフィードバックが途絶した場合は
発行を停止し、新しい有効なデータが揃ったら再開します。同じ時刻の再送は新しい
測定として扱いません。

位置・姿勢は積分せず、位置0・単位クォータニオンは未推定を示すプレースホルダです。
姿勢・速度共分散の対角成分は未校正を表す大きな仮値`1e6`で、実測した誤差では
ありません。TFも発行しないため、この出力を位置推定・ナビゲーションや安全確認の
根拠にしないでください。

`odom.publish_rate_hz`（初期値10 Hz）、`odom.feedback_timeout_sec`（0.5秒）、
`odom.max_feedback_skew_sec`（0.2秒）を変更できます。ドライバの通信負荷により
フィードバックが遅れると発行が止まります。車輪配置から3自由度を推定できない場合や
オドメトリ設定が不正な場合はエラーをログに出し、速度指令機能は維持したまま
オドメトリの発行を無効にします。

`/odom`を発行する他のノードと同時に使用するとデータが混在します。
`ros2 topic info /odom --verbose`で発行元を確認し、必要に応じてリマップしてください。
記録例は`ros2 bag record /odom`、配信周期の確認は`ros2 topic hz /odom`です。

### 設定項目

[`config/movebase.yaml`](./config/movebase.yaml)を実機に合わせて編集し、内容を確認してから
`hardware_configuration_confirmed: true`に変更します。変更後はビルド・
再起動してください。

#### 車輪の位置・駆動方向とbase_link

次の上面図は車輪半径・中心距離と、設定された取付角度・駆動方向を表します。
`position_radius`は`base_link`原点から
車輪中心までの距離、`position_angle`は+x方向から車輪中心までの位置角です。
`drive_angle`は車輪の駆動方向の角度であり、位置角とは別に指定します。どちらの角度も
+x方向を0とし、反時計回りを正とするラジアン単位です。駆動方向は車輪の取付姿勢そのものではありません。
`direction`は、その駆動方向とモータ指令の符号を対応させます。
本ノードは設定値を直接使い、TFから車輪の位置や姿勢を取得しません。
`left`・`right`・`rear`は設定上のキー名であり、実際の取付位置を保証するものではありません。
車輪の位置・半径・駆動方向の初期値は`musashi_description`と一致しますが、
設定は自動同期されません。変更時は両方を確認してください。
車輪直径115 mm（`radius: 0.0575`）と`base_link`中心から車輪中心までの距離
200 mm（`position_radius: 0.2`）は実測値です。車輪半径は速度・RPM換算に、
車輪中心距離は旋回時の運動学計算に使われます。ギア比とRPM上限は実機で確認してください。

![base_linkから見た車輪配置と各車輪の駆動方向](./docs/images/base_link_wheel_geometry.svg)

* `wheels.<名前>.position_radius`: `base_link`原点から車輪中心までの距離[m]（0以上）。
* `wheels.<名前>.position_angle`: +x方向から車輪中心への方向[rad]。
  前方をx正、左をy正として、反時計回りを正とします。
* `drive_angle`: 車輪の正回転による地面に対する台車の駆動方向[rad]。
  x正方向が0、y正方向がπ/2です。実車の取付位置とローラー配置から確認します。
* `radius`: 車輪半径[m]。
* `gearhead_ratio`: モータ軸回転数÷ギアヘッド出力軸回転数（6:1なら`6.0`）。
  ドライバの該当モータの`gear_ratio`と合わせます。
* `belt_ratio`: ギアヘッド出力軸回転数÷車輪軸回転数。
  滑りがない場合、車輪側プーリの歯数÷ギアヘッド側プーリの歯数です。
  設定値は`2.0`です。両方の比は正の有限値を各車輪に必ず指定します。
  モータ軸rpmは車輪軸rpmに`gearhead_ratio * belt_ratio`を掛けて求めます。
* `direction`: 上記の正回転に対応するモータ指令の符号（1または-1）。
* `namespace`: ドライバ側の車輪の名前空間。
  `max_motor_rpm`: モータ軸指令の上限[rpm]。ドライバの該当モータの
  `velocity.max_velocity`以下にしてください。初期値7608 rpmはドライバの設定例に
  合わせた値であり、安全な速度の保証ではありません。
  ドライバは速度制御モードで、EPOS2の速度単位がrpmである必要があります。
* `max_linear_speed`、`max_angular_speed`: 並進速度の大きさと角速度の上限。
  それぞれ最大3.0 m/s、2π rad/sです。車輪上限を超える場合は、3輪を同じ
  比率で縮小するため、これらの速度に到達するとは限りません。
* `cmd_timeout_sec`: 指令途絶から停止指令までの時間（初期値3秒）。
  停止指令は次の送信周期で出るため、最大で送信周期分の遅れがあります。
  `publish_rate_hz`は送信頻度、`service_timeout_sec`は各サービスの応答待ち時間です。

内部では`x = position_radius * cos(position_angle)`、
`y = position_radius * sin(position_angle)`に変換して計算します。
旧設定の`x`・`y`は使用できません。各車輪について`position_radius = hypot(x, y)`、
`position_angle = atan2(y, x)`で移行し、旧キーを削除してください。
旧キーが残っている場合や新しい位置項目が不足している場合、ノードは起動を拒否します。

旧設定の`wheels.<名前>.gear_ratio`はモータ軸から車輪軸までの合計比です。
旧キーを削除し、各車輪に`gearhead_ratio`と`belt_ratio`を設定してください。
実機確認済みの旧合計比を維持する場合は、
`belt_ratio = 旧gear_ratio / gearhead_ratio`です。旧キーが残っている場合や新しい比が
不足・不正な場合は起動を拒否します。旧既定値26.0から実機のベルト比は推定できません。
現在の設定の合計比は12.0のため、同じ台車速度に対するモータ指令は旧既定値と異なります。

ドライバが扱うモータは`epos2_driver`側の設定で選択します。車輪3台を
velocityモードで含み、名前空間と速度上限が本パッケージの設定と一致することを
確認してください。

## 2. 必要なもの

- ROS 2、Python 3、`colcon`
- `epos2_driver`とMaxon EPOS Command Library
- 実機を使用する場合は、EPOS2、モータ、接続機器と独立した非常停止装置

EPOS2のライブラリ、接続機器、USBアクセス権の準備については、
`epos2_driver`のREADMEを参照してください。

## 3. インストール・ビルド方法

### 3.1 パッケージのビルド

両パッケージをワークスペースの`src`以下に置き、ビルドします。

```bash
cd ~/ros2_ws
colcon build --packages-up-to musashi_movebase
source install/setup.bash
```

既存のインストール先に旧版のファイルが残る場合があります。更新時はクリーンな
インストール先に再ビルドし、旧版のノードや設定を使用しないでください。

## 4. How to use

### 4.1 ノードの起動

設定値を実機に合わせて確認し、ドライバを別途起動します。標準設定では
USBゲートウェイにノード4を使用し、車輪のノード1・2・3を制御します。
ノード4・5のモータは無効化を含め操作しないため、状態を別途確認してください。
ドライバは起動時に各モータの無効化を試みます。既にドライバが起動している
場合は重複して起動しないでください。

```bash
ros2 launch epos2_driver epos2_driver.launch.py
```

別端末で次を実行します。

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch musashi_movebase musashi_movebase.launch.py
```

別の台車設定を使う場合は、パラメータファイルを指定できます。

```bash
ros2 launch musashi_movebase musashi_movebase.launch.py \
  config:=/absolute/path/to/movebase.yaml
```

ドライバの初期化には時間がかかるため、各サービスが利用可能になってから
操作してください。
起動時にモータは自動有効化しません。ソフトウェアから3台まとめて操作します。

### 4.2 モータを有効にする

```bash
ros2 service call /musashi_movebase/enable std_srvs/srv/SetBool '{data: true}'
```

サービス応答の`success: true`を確認してから速度指令を送ってください。

### 4.3 速度を指令する

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.1, y: 0.0}, angular: {z: 0.0}}'
```

### 4.4 モータを停止・無効化する

指令の配信を停止してから、次のサービスを呼び出します。

```bash
ros2 service call /musashi_movebase/enable std_srvs/srv/SetBool '{data: false}'
```

有効化後は新しい`cmd_vel`を受け取るまで停止指令を出します。無効化や
不正な指令でも停止指令を出します。有効化の途中で失敗した場合、全車輪に
無効化を試みます。無効化失敗やサービス応答のタイムアウト時はモータ状態が
不明なため再有効化を拒否します。実機の状態を確認し、ドライバと本ノードを
再起動してください。遅延した有効化応答には再度無効化を試みますが、通信障害時の
停止や無効化の成功は保証できません。

`cmd_vel`タイムアウトは**本ノードが正常に稼働し、ドライバと通信できる場合**
に限ります。本ノードの停止・クラッシュ、通信途絶、ドライバの不具合、EPOS2への
指令失敗による停止は保証されません。ドライバは速度指令の実行結果をこのノードに
返しません。独立した非常停止と、モータ側の適切なウォッチドッグ等を用意してください。

### 4.5 DualSenseによるリモート操作

PS5のDualSenseを使い、`joy`の`game_controller_node`から`/joy`を受け取り、
`teleop_twist_joy`で`/cmd_vel`に変換して車体を操作します。

> **安全上の注意:** 以下の設定例の操作許可ボタンは非常停止装置の代わりには
> なりません。独立した非常停止とモータ側の
> ウォッチドッグを用意し、周囲の安全を確保して台車を浮かせた状態から確認してください。
> コントローラの切断・再接続、通信障害やノード停止による停止は保証されません。

#### 1. 準備

車体側の[`config/movebase.yaml`](./config/movebase.yaml)で、初回確認用の低速上限として
`max_linear_speed: 0.1` [m/s]、`max_angular_speed: 0.3` [rad/s]を設定します。
実機の取付角度、車輪の駆動方向、速度上限と非常停止を確認するまで、車輪を有効化
しないでください。確認後に`hardware_configuration_confirmed`を`true`にし、
再ビルドしてから4.1節のドライバと`musashi_movebase`を起動します。

操作するPCに`joy`と`teleop_twist_joy`を用意します。
ROS 2 Jazzyのdebパッケージを使用する場合の例です。

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install ros-$ROS_DISTRO-joy ros-$ROS_DISTRO-teleop-twist-joy
cd ~/ros2_ws
colcon build --packages-select musashi_movebase
source install/setup.bash
```

操作PCのワークスペースにも`musashi_movebase`を置いてください。各端末でROS 2と
使用するワークスペースの`setup.bash`を読み込みます。操作PCと車体側PCが別の場合、
同じROSドメインIDを使い、DDSの検出・通信が相互に可能なことを確認します。
localhost限定設定では別PCと通信できません。

DualSenseを操作PCにUSB接続するか、Bluetoothでペアリングします。SDLによる認識と
デバイスIDを確認します。

```bash
ros2 run joy joy_enumerate_devices
```

認識されない場合は接続、OSの入力デバイス権限、SDLの対応状況を確認してください。
IDは`/dev/input/js*`の番号とは限りません。

#### 2. 低速・操作許可ボタンの設定例

[`config/dualsense.yaml`](./config/dualsense.yaml)で`device_id`、操作許可ボタン、
スティックの軸番号、デッドゾーンと速度スケールを設定します。既定ではSDLの標準配置に
おけるL1（ボタン9）を押している間に、左スティック上下で前後、左右で横移動、
右スティック左右で旋回します。`device_id`は上の一覧に合わせて変更します。
ボタン番号や軸・符号はコントローラと接続環境で確認してください。

各軸の速度指令は、正規化入力`[-1, 1]`に`scale_linear`または`scale_angular`を
掛けた値です。既定の範囲は`linear.x`・`linear.y`が各−0.1〜+0.1 m/s、
`angular.z`が−0.3〜+0.3 rad/sです。スケールの絶対値で対称な最小・最大を
設定し、符号で方向を反転できます。最小と最大を非対称には設定できません。
`teleop_twist_joy`の並進スケールは各軸の値なので、斜め入力時の`/cmd_vel`の
並進速度の大きさは0.1 m/sを超えることがあります。独立した速度制限ノードはなく、
movebase側の`max_linear_speed`が車輪指令への変換時に大きさを制限します。
設定を編集した場合は再ビルド・再起動してください。

#### 3. 入力と速度指令の確認

スティックを中央に戻し、車輪を無効にした状態で操作PCから起動します。
ROS 2とワークスペースの`setup.bash`を読み込んでください。

```bash
ros2 launch musashi_movebase bringup_remote.launch.py
```

別の設定ファイルを使う場合は、絶対パスを指定します。

```bash
ros2 launch musashi_movebase bringup_remote.launch.py \
  config:=/absolute/path/to/dualsense.yaml
```

別端末で次をそれぞれ確認します。

```bash
ros2 topic echo /joy
# 別端末:
ros2 topic echo /cmd_vel
```

L1を押すと`/joy`の`buttons[9]`が1、離すと0になることを確認します。
L1を押しながら、左スティック前・左、右スティック左でそれぞれ`linear.x`・
`linear.y`・`angular.z`が正になり、中央ではゼロになることを確認します。
スティックを倒した状態でL1を離してゼロ指令になることも確認してください。
軸や符号が違う場合は設定を修正し、launchを再起動して再確認します。
`/cmd_vel`の型は`geometry_msgs/msg/Twist`です。

他の速度指令元と同時に使うと指令が競合します。例えば4.3節の`ros2 topic pub`は
終了し、次のコマンドで意図しないパブリッシャがないことを確認してください。
この構成には指令元の優先順位付けはありません。

```bash
ros2 topic info /cmd_vel --verbose
```

#### 4. 有効化・操作・停止

車体を浮かせ、スティックを中央にしてL1を離した状態で、4.2節のサービスを呼び出し、
`success: true`を確認します。L1を押しながら各方向を少しずつ操作し、車輪の回転方向と
停止を確認してください。車輪の回転方向が逆なら、対応する`direction`を修正します。
安全を確認できるまで接地走行しないでください。

停止時はスティックを中央に戻してL1を離し、4.4節のサービスで3輪を無効化してから
操作PC側のlaunchを終了します。操作中に異常があれば独立した非常停止を使用します。
`cmd_vel`が途絶えた場合のmovebase側タイムアウトは初期値3秒に最大1送信周期が
加わり、指令が途絶えない故障や通信・ドライバ障害では停止を保証しません。

現時点では位置・姿勢のオドメトリ、TF、Nav2連携、Gazeboプラグインは実装していません。
速度指令をROSトピックに分離しているため、将来シミュレータ用の車輪インターフェースを
別途追加できます。

## 5. トラブルシューティング

- **車輪の有効化が拒否される**  
  実機設定を確認し、`hardware_configuration_confirmed`を設定したうえで、
  ドライバの各モータのサービスが利用可能か確認してください。
- **モータ状態が不明と表示される**  
  サービスの失敗やタイムアウト後は、実機の状態を確認し、ドライバと本ノードを
  再起動してください。通信障害時の停止・無効化は保証されません。
- **車輪が動かない、または停止する**  
  サービス応答、ドライバのログ、`cmd_vel`の配信とタイムアウトを確認してください。
  設定した名前空間・制御モード・速度単位がドライバ側と一致することも確認してください。
