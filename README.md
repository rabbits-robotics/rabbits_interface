# rabbits_interface

[![CI](https://github.com/rabbits-robotics/rabbits_interface/actions/workflows/ci.yml/badge.svg)](https://github.com/rabbits-robotics/rabbits_interface/actions/workflows/ci.yml)

人の操作（ゲームパッド、ゲーム側の入力）を、機体への指令 `rabbits_msgs/ReferenceCommand` に変換するノード。

## 構成

| ノード | 役割 |
|---|---|
| `gamepad_node` | ゲームパッドの入力を指令に変換する |
| `game_client_node` | ATTRACTS のゲーム側の入力（キーボードとマウス）を指令に変換する |

ゲームパッドの軸とボタンの番号は、`config/gamepad/<名前>.yaml` に置く。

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

### パラメータ（2 つのノードで共通）

| パラメータ | 内容 |
|---|---|
| `max_omni_vel` / `max_omni_rot_vel` | 走りの並進 [m/s] と旋回 [rad/s] の速度。並進は、斜めでも大きさがこの値まで |
| `max_yaw_rot_vel` / `max_pitch_rot_vel` | 視点を動かす速度 [rad/s] |
| `walk_scale` | 歩きの速度の倍率 |
| `body_height_default` | 通常の車高（0〜1）。0 との差がしゃがみの幅になる |
| `lean_roll` | リーンの傾きの上限 [rad]。車高で出せる傾きを超える分は、機体の側で切られる |
| `fire_heat` | 1 発あたりの熱量（`game_client_node` だけ） |

## 使い方

```bash
ros2 launch rabbits_interface gamepad.launch.py
ros2 launch rabbits_interface game_client.launch.py
ros2 launch rabbits_interface gamepad.launch.py gamepad:=onefun_ps4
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

## 設計方針

- 符号は REP-103 にそろえる。左旋回が正、見下ろす向きが pitch の正。入力機器の向きの違い（マウスの軸の反転など）は、ここで吸収する
- 車体の速度は視点（カメラ）基準で出す。車体の座標へ回すのはファームウェア
- 視点の目標は、マウスやスティックの相対移動を積分して作る。見上げと見下ろしは、メカの可動角で止める
- ファームウェアの再起動の通知を受けたら、視点の目標を 0 に戻す。ファームウェア側の基準も起動時の向きに戻るため
- ゲームパッドの入力が途絶えたら（USB が抜けたなど）指令を出すのをやめ、機体はファームウェアの途絶監視で止める。ここでは止める指令を作らない
- しゃがみとリーンは、脚の可動域の下側を共用する。しゃがむとリーンは解除し、離しても戻さない。リーンはトグルで、反対側を押すと切り替わる
- 関節の実際の位置（`joint_states`）は出さない。機体のフィードバックから bridge が出す

## ライセンス

MIT。[LICENSE](./LICENSE) を参照。
