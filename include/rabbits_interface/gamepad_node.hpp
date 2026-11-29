#ifndef RABBITS_INTERFACE__GAMEPAD_NODE_HPP_
#define RABBITS_INTERFACE__GAMEPAD_NODE_HPP_

#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/empty.hpp>

#include <rabbits_msgs/msg/reference_command.hpp>

#include <rabcl/controller/view_target.hpp>

#include "rabbits_interface/reference_builder.hpp"

// ゲームパッド（sensor_msgs/Joy）を ReferenceCommand に変換して reference_command に出す。デバッグ用。
// 割り当て: 十字キー / 左スティック並進、L2 / R2 旋回（L2 左 = 正、R2 右 = 負。REP-103）、右スティック視点
//   （上 = 見上げる = pitch 負。見上げ 15° / 見下ろし 30° で止める）、R1 射出、L1 装填、○ 逆転、
//   × 無限回転、△ 歩き、□ しゃがみ（リーンは解除）、リーン左 / 右は lean_left_button / lean_right_button
//   （-1 = 無し。トグル。ファーム再起動で解除）。
// 軸とボタンの番号（joy の axes / buttons の添字）は機種とドライバで変わるので axis_* / button_* パラメータで
// 受ける。組み合わせは config/gamepad/<機種>.yaml に置く。既定は Linux の DS4 専用ドライバの並び
class Gamepad : public rclcpp::Node
{
public:
  explicit Gamepad(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  void JoyCB(const sensor_msgs::msg::Joy::SharedPtr msg);
  // ファームの再起動（bridge の firmware_reboot）: 視点の目標を 0 に戻し、リーンを解除
  void FirmwareRebootCB(const std_msgs::msg::Empty::SharedPtr msg);
  void TimerCB();
  // joy_msg_ から指令を組み立てて cmd に入れ、配信する
  void UpdateCmdVel(rabbits_msgs::msg::ReferenceCommand & cmd);

private:
  // 軸とボタンの番号。構築時に axis_* / button_* パラメータで決まる
  struct Layout
  {
    int left_x, left_y, l2, right_x, right_y, r2, dpad_x, dpad_y;
    int cross, circle, triangle, square, l1, r1;
  };
  // 既定（Linux の DS4 専用ドライバ hid-sony / hid-playstation の並び）
  static constexpr Layout DEFAULT_LAYOUT = {0, 1, 2, 3, 4, 5, 6, 7, 0, 1, 2, 3, 4, 5};

  int DeclareIndex(const char * name, int default_value);
  float Axis(int axis) const;  // 範囲外は 0
  // トリガー軸（離して +1、全押しで −1）。Linux の joystick は一度動かすまで 0 を報告するので、
  // まだ 0 以外を見ていない間は「離している」= +1 として扱う
  float Trigger(int axis, bool seen) const;
  static constexpr double JOY_TIMEOUT_S = 0.2;  // joy がこれだけ止まったら（USB 抜け）指令を出さない → ファームの途絶で止まる
  static constexpr double YAW_RAD_PER_UNIT = 1.0 / 10.0;    // 右スティック X 1.0 で 1 周期あたり
  static constexpr double PITCH_RAD_PER_UNIT = 1.0 / 20.0;  // 右スティック Y

  bool Pressed(int button) const;  // 範囲外・-1 は false

  rclcpp::Publisher<rabbits_msgs::msg::ReferenceCommand>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr firmware_reboot_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  double max_omni_vel_;      // m/s
  double max_omni_rot_vel_;  // rad/s
  double max_yaw_rot_vel_;   // rad/s
  double max_pitch_rot_vel_;  // rad/s
  double walk_scale_;  // 歩き（△）のときの速度倍率
  double body_height_default_;  // 通常時の車高（0〜1）
  double lean_roll_;  // リーンのロール [rad]
  int lean_left_button_;   // -1 = 無し
  int lean_right_button_;  // -1 = 無し
  Layout layout_;

  sensor_msgs::msg::Joy joy_msg_;
  bool l2_seen_ = false;  // L2 軸が一度でも 0 以外を報告したか
  bool r2_seen_ = false;
  rclcpp::Time last_joy_time_{0, 0, RCL_ROS_TIME};
  rabcl::ViewTarget view_;  // 視点の目標（右スティックで積分）
  rabbits_interface::LeanToggle lean_;  // リーンのトグル。joy 受信ごとに更新
};

#endif  // RABBITS_INTERFACE__GAMEPAD_NODE_HPP_
