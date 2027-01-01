# rabbits_interface

[![CI](https://github.com/rabbits-robotics/rabbits_interface/actions/workflows/ci.yml/badge.svg)](https://github.com/rabbits-robotics/rabbits_interface/actions/workflows/ci.yml)

人の操作（ゲームパッド、ゲーム側の入力）や、決まった指令の並びを、機体への指令 `rabbits_msgs/ReferenceCommand` にして出すノード。

## 構成

| ノード | 役割 |
|---|---|
| `gamepad_node` | ゲームパッドの入力を指令に変換する |
| `game_client_node` | ATTRACTS のゲーム側の入力（キーボードとマウス）を指令に変換する |
| `sequence_node` | 決まった指令の並びを流し、関節の応答を測る。モータ単体の試験とゲインの調整用 |

ゲームパッドの軸とボタンの番号は、`config/gamepad/<名前>.yaml` に置く。指令の並びは、`config/sequence/<名前>.yaml` に置く。

## インターフェース

### gamepad_node

| 向き | トピック | 型 | 内容 |
|---|---|---|---|
| 入力 | `joy` | `sensor_msgs/Joy` | ゲームパッド |
| 入力 | `firmware_reboot` | `std_msgs/Empty` | ファームウェアの再起動の通知 |
| 出力 | `reference_command` | `rabbits_msgs/ReferenceCommand` | 機体への指令 |

### game_client_node

| 向き | トピック | 型 | 内容 |
|---|---|---|---|
| 入力 | `game_data_input` | `rabbits_msgs/GameDataInput` | キーとマウス |
| 入力 | `game_data_robot` | `rabbits_msgs/GameDataRobot` | HP と熱量 |
| 入力 | `firmware_reboot` | `std_msgs/Empty` | ファームウェアの再起動の通知 |
| 出力 | `reference_command` | `rabbits_msgs/ReferenceCommand` | 機体への指令 |

### パラメータ（`gamepad_node` と `game_client_node` で共通）

| パラメータ | 内容 |
|---|---|
| `max_omni_vel` / `max_omni_rot_vel` | 走りの並進 [m/s] と旋回 [rad/s] の速度。並進は、斜めでも大きさがこの値まで |
| `max_yaw_rot_vel` / `max_pitch_rot_vel` | 視点を動かす速度 [rad/s] |
| `walk_scale` | 歩きの速度の倍率 |
| `body_height_default` | 通常の車高（0〜1）。0 との差がしゃがみの幅になる |
| `lean_roll` | リーンの傾きの上限 [rad]。車高で出せる傾きを超える分は、機体の側で切られる |
| `fire_heat` | 1 発あたりの熱量（`game_client_node` だけ） |

### sequence_node

| 向き | トピック | 型 | 内容 |
|---|---|---|---|
| 入力 | `motor_commands` | `sensor_msgs/JointState` | 機体がモータに送った指令。位置を、関節の目標として使う |
| 入力 | `joint_states` | `sensor_msgs/JointState` | 関節の実際の位置と effort |
| 入力 | `imu/data` | `sensor_msgs/Imu` | IMU の向き |
| 出力 | `reference_command` | `rabbits_msgs/ReferenceCommand` | 機体への指令 |

| パラメータ | 既定 | 内容 |
|---|---|---|
| `joints` | `yaw_joint`、`pitch_joint` | 指令に載せる関節名の並び |
| `steps` | 無し（必須） | 指令の並び。1 step を 1 行の文字列で書く。書き方は「指令の並び」 |
| `repeat` | 1 | 並び全体を繰り返す回数。0 は、止めるまで繰り返す |
| `settle_time` | 1.0 | 始めの値を送ってから、1 つ目の step を始めるまでの時間 [s] |
| `initial.<チャンネル>` | 0（`body_height` は 0.75） | 始めの値 |
| `limit.<チャンネル>` | 無し | 値の範囲 `[下限, 上限]`。並び（繰り返す分も含む）のどこかで出るなら、始めない |
| `gains.<関節名>.kp` / `.kd` | 0 | その関節の指令に載せる kp / kd。0 は、ファームウェアの値を使う |
| `measure.<関節名>` | 並びに出てくる関節は true | その関節を動かす step を測るか |
| `imu_axis.<関節名>` | 無し | その関節の動きを、IMU の向きのどの軸（`yaw` / `pitch` / `roll`）でも測るか |
| `mode_names` | `load`、`fire`、`speed`、`chassis`、`stabilize` | 指令に載せるモード名の並び |
| `modes.<モード名>` | 0（`stabilize` は 1） | 始めのモードの値（0〜255）。`mode:` の step で変えるまで残る |
| `modes_on_exit.<モード名>` | 0（`stabilize` は `modes` と同じ） | 終わるときに送るモードの値 |

チャンネルは、関節名（関節の位置）と、`chassis_x` / `chassis_y` / `chassis_wz`（車体の速度）、`body_height` / `body_roll` / `body_pitch`（車高と傾き）。

## 使い方

```bash
ros2 launch rabbits_interface gamepad.launch.py
ros2 launch rabbits_interface game_client.launch.py
ros2 launch rabbits_interface gamepad.launch.py gamepad:=onefun_ps4
ros2 run rabbits_interface sequence_node --ros-args \
  --params-file $(ros2 pkg prefix --share rabbits_interface)/config/sequence/gamma_gimbal_pitch.yaml \
  -p gains.pitch_joint.kd:=0.5
```

### 操作の割り当て

| 操作 | キーボード・マウス | ゲームパッド |
|---|---|---|
| 並進 | W / A / S / D | 十字キー、左スティック |
| 旋回 | Z / C | L2（左）/ R2（右） |
| 視点 | マウス | 右スティック |
| 射出 | 右クリック | R1 |
| 装填 | 左クリック（右クリック中、熱量に余裕があるとき） | L1 |
| 装填の逆転 | R | ○ |
| 無限回転（押している間） | Space | × |
| しゃがみ（押している間） | Shift | □ |
| 歩き（押している間） | Ctrl | △ |
| リーン 左 / 右（トグル） | Q / E | 背面ボタン |

### ゲームパッドの番号

`joy` の軸とボタンの添字は、機種と Linux のドライバで変わる。組み合わせごとに YAML を置き、launch の `gamepad:=<名前>` で選ぶ。

| YAML | 機種と環境 |
|---|---|
| `dualshock4` | DualShock 4 を専用ドライバ（hid-sony / hid-playstation）で読む環境。既定 |
| `onefun_ps4` | Onefun の PS4 互換機（背面ボタン付き）を WSL2（汎用 HID）で読んだ並び |
| `onefun_ps4_native` | 同じ互換機を Linux の専用ドライバ（hid-playstation）で読む環境 |

新しい機種や環境を足すときは、`ros2 run joy_linux joy_linux_node` と `ros2 topic echo /joy` を動かし、ボタンを 1 つずつ押して変わる添字を記録して、YAML を 1 つ足す。

### 指令の並び

`sequence_node` は、YAML に書いた並びの step を 1 つずつ流す。1 step は、1 つのチャンネルを「動かす量」だけ「速さ」で動かし、「止める時間」の間止める。動かした値は、次に動かすまで残る。動かす量が 0 の step は、止める時間だけ待つ。1 step の長さ（動かす + 止める）は、1 ms 以上にする。

```yaml
steps:
  - "pitch_joint +0.3 0.5 1.0"   # 視点を 0.3 rad 見下ろす向きへ、0.5 rad/s で動かして、1.0 s 止める
  - "pitch_joint -0.3 0.5 1.0"   # 戻す
```

ほかに、次の 2 つの step が使える。時間は 0.05 s 以上。

```yaml
steps:
  - "mode:chassis 1 4.0"   # モード chassis の値を 1 にして、4.0 s 待つ。値は次に変えるまで残る
  - "silence 1.5"          # 1.5 s の間、指令を出さない（指令の途絶を試す）。終わると、同じ値で続ける
```

| YAML | 内容 |
|---|---|
| `gamma_gimbal_yaw` | gamma の首 Yaw の追従の調整。0.5 / 1 / 2 / 4 rad/s |
| `gamma_gimbal_pitch` | gamma の首 Pitch の追従の調整。0.5 / 1 / 2 rad/s |
| `gamma_body` | gamma の脚。リーンとしゃがみ。台上 |
| `gamma_silence` | gamma の指令の途絶と復帰。台上だけ |
| `gamma_feed` | gamma の射出と装填。**弾を撃つ**。弾が外へ出ない囲いの中（車体は動かない） |
| `gamma_drive` | gamma の静止、並進、旋回。接地 |
| `gamma_spin` | gamma の無限回転と、回りながらの並進。接地 |
| `gamma_lean_drive` | gamma のリーンしたままの並進。接地 |

値を 1 つだけ変えて流すときは、`-p` で上書きする。関節の位置を動かす step は、終わるたびに次の数字を 1 行で出し、最後に step ごとの中央値と最大を出す。数字は、動かした向きを正にそろえてある。

| 数字 | 内容 |
|---|---|
| `lag` | 動かしている間の遅れ（目標 − 関節角。動きの後ろ半分の平均）。かっこの中は、速さで割った時間。動かす時間が 0.25 s より短い step は出ない |
| `residual` | 止めた時点の残り |
| `overshoot` | 止めたあとの行き過ぎと、その時刻。行き過ぎなければ 0 以下 |
| `settle` | 止めてから、最後の値の ±0.01 に収まるまでの時間 |
| `swings` | 止めたあと、±0.01 の外へ出た回数（行き過ぎて収まれば 1） |
| `effort max` | その step の間の、effort の絶対値の最大 |
| `imu` | IMU の向きで測った、同じ数字（`imu_axis` を指定した関節だけ） |

Ctrl-C で止めると、その場の位置で止まる。

## ビルド・テスト

```bash
colcon build --packages-up-to rabbits_interface
colcon test --packages-select rabbits_interface
colcon test-result --verbose
```

## 運用上の注意

- Linux の joystick は、トリガーを一度動かすまで半押し相当の値を報告する。まだ報告の無いトリガーは「離している」として扱っている
- Onefun の互換機の背面ボタンは、本体のマクロで L3 / R3 に登録して使う
- 関節名は URDF、モード名は bridge の YAML（`config/機体名.yaml`）と同じにする
- `sequence_node` は、ほかに `reference_command` を出しているノードがあると始めない。操作のノードを止めてから動かす。始めたあとで見つけたときは、終わりの指令を送って止まる
- `sequence_node` は、`limit` を書いていないチャンネルの範囲を確かめない。新しい並びを書くときは、動かすチャンネルに `limit` を付ける
- `ros2 bag record` が `reference_command` を受け始めるまで、送り始めてから 1〜2 s かかることがある。記録しながら流すときは、`settle_time` を 5 s にする。短いと、動き始めの指令が記録から欠ける
- `sequence_node` は、移動した距離と熱量を見ない。走る距離と撃つ数は、並びの側で抑える。接地の並びは 0.9 m の幅の囲いの中心から始める
- `sequence_node` の数字は、bridge が受け取った時刻で測る。時刻は 10〜20 ms 揺れ、止める指令が機体に届くまでの時間も入る。値を変えた前後の比較に使う
- `sequence_node` の `lag` は、ファームウェアが同じ周期に送った目標（`motor_commands`）と関節角（`joint_states`）の差。時刻が関節角のすぐあと（5 ms 以内）の目標を、同じ周期の組とする。組になる目標が半分に満たない step は、`lag` が出ない

## 設計方針

- 符号は REP-103 にそろえる。左旋回が正、見下ろす向きが pitch の正。入力機器の向きの違い（マウスの軸の反転など）は、ここで吸収する
- 車体の速度は視点（カメラ）基準で出す。車体の座標へ回すのはファームウェア
- 視点の目標は、マウスやスティックの相対移動を積分して作る。見上げと見下ろしは、メカの可動角で止める
- ファームウェアの再起動の通知を受けたら、視点の目標を 0 に戻す。ファームウェア側の基準も起動時の向きに戻るため
- ゲームパッドの入力が途絶えたら（USB が抜けたなど）指令を出すのをやめ、機体はファームウェアの途絶監視で止める。ここでは止める指令を作らない
- しゃがみとリーンは、脚の可動域の下側を共用する。しゃがむとリーンは解除し、離しても戻さない。リーンはトグルで、反対側を押すと切り替わる
- 関節の実際の位置（`joint_states`）は出さない。機体のフィードバックから bridge が出す
- `sequence_node` は機体に依らない。何を動かすか（関節名、モード名、並び）は YAML で与える。新しい試験は、YAML を足して作る
- `sequence_node` は、終わるとき（最後まで流れたとき、Ctrl-C）に、車体の速度 0、kp / kd 0、`modes_on_exit` のモードを 0.3 s 送ってから止まる。試験用の値を機体に残さないため。関節の位置は、戻さずにその場で止める
- `sequence_node` の「最後の値」は、止めている間の終わりの 0.2 s の平均にしている。目標の基準が決まっていない信号（IMU の yaw）でも、行き過ぎと収まりを測れる

## ライセンス

MIT。[LICENSE](./LICENSE) を参照。
