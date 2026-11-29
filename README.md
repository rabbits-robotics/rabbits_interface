# rabbits_interface

[![CI](https://github.com/rabbits-robotics/rabbits_interface/actions/workflows/ci.yml/badge.svg)](https://github.com/rabbits-robotics/rabbits_interface/actions/workflows/ci.yml)

人の操作（ゲームパッド、ゲーム側の入力）を機体への指令 `rabbits_msgs/ReferenceCommand` に変換するノード。機体への送信は [rabbits_bridge](https://github.com/rabbits-robotics/rabbits_bridge) の `robot_bridge` が行う。

| ノード | 入力 | 出力 |
|---|---|---|
| `gamepad_node` | `joy`（`sensor_msgs/Joy`、joy_linux） | `reference_command` |
| `game_client_node` | `/game_data_input`、`/game_data_robot` | `reference_command` |

`ReferenceCommand` に入れるもの:

- `chassis_vel`: 車体の並進（x, y [m/s]）と回転（z [rad/s]）。視点（カメラ）基準で、ファームが首 Yaw の角度で車体座標系へ回す
- `body_height` / `body_roll` / `body_pitch`: 車高（0〜1）とリーン（カメラ座標系）。ファームは傾きを「片側を下げる」で作る（高い側は車高の位置のまま）ので、しゃがみとリーンで可動域の下側を共用する
- 関節: `yaw_joint` / `pitch_joint` の視点の目標 [rad]（マウスやスティックの相対移動を rabcl の `ViewTarget` で積分。ファームが安定化時は地面基準の向きとして扱う）
- モード: `load` / `fire` / `speed`（0 歩き / 1 走り）/ `chassis`（1 無限回転）/ `stabilize`（常に 1）

関節名は URDF、モード名は bridge の YAML（`config/<機体>.yaml`）と同じにする。共通の組み立ては `include/rabbits_interface/reference_builder.hpp`。

操作の割り当て（機体側の仕様は robot_ws/gamma の README「操作と制御の仕様」）:

| 操作 | キーボード・マウス（`game_client_node`） | ゲームパッド（`gamepad_node`） | 番号のパラメータ |
|---|---|---|---|
| 並進 | W / A / S / D | 十字キー、左スティック | `axis_dpad_x / y`、`axis_left_x / y` |
| 旋回 | Z / C | L2 / R2 | `axis_l2`、`axis_r2`。L2 = 左旋回 = 正、R2 = 右旋回 = 負（REP-103）。Linux の joystick はトリガーを一度動かすまで 0（半押し相当）を報告するので、まだ報告の無いトリガーは「離している」とみなす |
| 視点 | マウス（右 = 右旋回 = yaw 負、下 = 見下ろす = pitch 正。モジュールは右で x 正・下で y 負を送ってくるので両軸を反転。2026-11-29 実測） | 右スティック | `axis_right_x / y`。上 = 見上げる = pitch 負（REP-103）。見上げ 15° / 見下ろし 30° で止める（メカスト、URDF の pitch_joint と同じ） |
| 射出 | 右クリック | R1 | `button_r1` |
| 装填 | 左クリック（右クリック中、熱量に余裕があるとき） | L1 | `button_l1` |
| 逆転 | R | ○ | `button_circle` |
| 無限回転（押している間） | Space | × | `button_cross` |
| しゃがみ（押している間） | Shift | □ | `button_square`。押すとリーンは解除（離しても戻らない） |
| 歩き（押している間） | Ctrl | △ | `button_triangle` |
| リーン 左 / 右（トグル） | Q / E | 背面ボタン | `lean_left_button` / `lean_right_button`（-1 = 無し）。押した瞬間で入 / 切、反対側で切り替え、両方同時の瞬間は無視。しゃがみ・ファーム再起動・入力の途絶（game_client、0.5 s）で解除。`reference_builder.hpp` の `LeanToggle` |

ゲームパッドの番号（joy の `axes` / `buttons` の添字）は機種と Linux のドライバで変わるので、組み合わせを `config/gamepad/<名前>.yaml` に置き、launch の `gamepad:=<名前>` で選ぶ（既定 `dualshock4`）。

| YAML | 機種と環境 |
|---|---|
| `dualshock4` | DualShock 4 を専用ドライバ（hid-sony / hid-playstation）で読む環境。`gamepad_node` の既定値と同じ |
| `onefun_ps4` | Onefun の PS4 互換機（背面ボタン付き）を WSL2（汎用 HID）で読んだ並び。背面ボタンは本体のマクロで L3 / R3 に登録 |
| `onefun_ps4_native` | 同じ Onefun の互換機を Linux の専用ドライバ（hid-playstation）で読む環境（Raspberry Pi 5 + Ubuntu 24.04、Bluetooth。2026-11-16 記録）。並びは `dualshock4` と同じで、背面ボタンが 11 / 12（L3 / R3） |

新しい機種や環境を足すとき: `ros2 run joy_linux joy_linux_node` と `ros2 topic echo /joy` を動かし、ボタンを 1 つずつ押して変わる添字を記録 → YAML を 1 つ足す → この表に 1 行。

bridge の `firmware_reboot`（ファームの再起動検出）を受けたら、視点の目標を 0 に戻す（ファーム側の基準も起動時の向きになるため）。`joy` が 0.2 s 止まったら（USB 抜け）指令を出さず、ファームの途絶（0.5 s）で機体を止める。

パラメータ（launch の引数）: `max_omni_vel` [m/s]、`max_omni_rot_vel` [rad/s]、`max_yaw_rot_vel`、`max_pitch_rot_vel`、`walk_scale`（歩きの速度倍率、既定 0.4）、`body_height_default`（既定 0.75。しゃがみ 0 との差がしゃがみ幅 35 mm。リーンは片側を下げるので上側の余裕は要らない）、`lean_roll`（既定 0.15 rad。0.75 で使い切る値）、`fire_heat`（game_client のみ）、`lean_left_button` / `lean_right_button`（gamepad のみ）。

```bash
ros2 launch rabbits_interface gamepad.launch.py
ros2 launch rabbits_interface game_client.launch.py
```

関節の実際の位置（`joint_states`）は機体のフィードバックから `robot_bridge` が出すので、ここでは出さない。

## テスト

```bash
colcon build --packages-up-to rabbits_interface
colcon test --packages-select rabbits_interface
colcon test-result --verbose
```
