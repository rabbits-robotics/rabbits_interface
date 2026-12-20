#include "rabbits_interface/gamepad_node.hpp"

#include <cmath>
#include <functional>

#include <rabcl/utils/utils.hpp>

#include "rabbits_interface/reference_builder.hpp"

using rabbits_interface::MODE_CHASSIS;
using rabbits_interface::MODE_FIRE;
using rabbits_interface::MODE_LOAD;
using rabbits_interface::MODE_SPEED;
using rabbits_interface::PITCH_JOINT;
using rabbits_interface::YAW_JOINT;

Gamepad::Gamepad(const rclcpp::NodeOptions & options)
: Node("gamepad_node", options)
{
  max_omni_vel_ = this->declare_parameter("max_omni_vel", 0.0);
  max_omni_rot_vel_ = this->declare_parameter("max_omni_rot_vel", 0.0);
  max_yaw_rot_vel_ = this->declare_parameter("max_yaw_rot_vel", 0.0);
  max_pitch_rot_vel_ = this->declare_parameter("max_pitch_rot_vel", 0.0);
  walk_scale_ = this->declare_parameter("walk_scale", 0.4);
  body_height_default_ = this->declare_parameter("body_height_default", 0.75);
  lean_roll_ = this->declare_parameter("lean_roll", 0.15);
  lean_left_button_ = DeclareIndex("lean_left_button", -1);
  lean_right_button_ = DeclareIndex("lean_right_button", -1);
  layout_.left_x = DeclareIndex("axis_left_x", DEFAULT_LAYOUT.left_x);
  layout_.left_y = DeclareIndex("axis_left_y", DEFAULT_LAYOUT.left_y);
  layout_.l2 = DeclareIndex("axis_l2", DEFAULT_LAYOUT.l2);
  layout_.right_x = DeclareIndex("axis_right_x", DEFAULT_LAYOUT.right_x);
  layout_.right_y = DeclareIndex("axis_right_y", DEFAULT_LAYOUT.right_y);
  layout_.r2 = DeclareIndex("axis_r2", DEFAULT_LAYOUT.r2);
  layout_.dpad_x = DeclareIndex("axis_dpad_x", DEFAULT_LAYOUT.dpad_x);
  layout_.dpad_y = DeclareIndex("axis_dpad_y", DEFAULT_LAYOUT.dpad_y);
  layout_.cross = DeclareIndex("button_cross", DEFAULT_LAYOUT.cross);
  layout_.circle = DeclareIndex("button_circle", DEFAULT_LAYOUT.circle);
  layout_.triangle = DeclareIndex("button_triangle", DEFAULT_LAYOUT.triangle);
  layout_.square = DeclareIndex("button_square", DEFAULT_LAYOUT.square);
  layout_.l1 = DeclareIndex("button_l1", DEFAULT_LAYOUT.l1);
  layout_.r1 = DeclareIndex("button_r1", DEFAULT_LAYOUT.r1);

  // pitch は REP-103（前が下がると正）。見上げ 15°、見下ろし 30° まで（メカストと URDF の pitch_joint に合わせる）
  view_.SetPitchLimits(-static_cast<float>(M_PI) / 12.0f, static_cast<float>(M_PI) / 6.0f);

  cmd_pub_ = this->create_publisher<rabbits_msgs::msg::ReferenceCommand>("reference_command", 10);
  joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
    "joy", 10,
    std::bind(&Gamepad::JoyCB, this, std::placeholders::_1));
  firmware_reboot_sub_ = this->create_subscription<std_msgs::msg::Empty>(
    "firmware_reboot", 10,
    std::bind(&Gamepad::FirmwareRebootCB, this, std::placeholders::_1));
  using namespace std::chrono_literals;
  timer_ = this->create_wall_timer(10ms, std::bind(&Gamepad::TimerCB, this));
}

void Gamepad::JoyCB(const sensor_msgs::msg::Joy::SharedPtr msg)
{
  joy_msg_ = *msg;
  last_joy_time_ = this->now();
  l2_seen_ = l2_seen_ || Axis(layout_.l2) != 0.0f;
  r2_seen_ = r2_seen_ || Axis(layout_.r2) != 0.0f;
  lean_.Update(Pressed(lean_left_button_), Pressed(lean_right_button_), Pressed(layout_.square));
}

void Gamepad::FirmwareRebootCB(const std_msgs::msg::Empty::SharedPtr)
{
  RCLCPP_INFO(this->get_logger(), "firmware rebooted: resetting view target and lean");
  view_.Reset({0.0f, 0.0f, 0.0f});
  lean_.Reset();
}

int Gamepad::DeclareIndex(const char * name, int default_value)
{
  return static_cast<int>(this->declare_parameter<int64_t>(name, default_value));
}

void Gamepad::TimerCB()
{
  rabbits_msgs::msg::ReferenceCommand cmd;
  if (joy_msg_.axes.empty() || joy_msg_.buttons.empty()) {
    return;  // joy をまだ受けていない
  }
  if ((this->now() - last_joy_time_).seconds() > JOY_TIMEOUT_S) {
    return;  // joy が止まった（USB 抜け）: 指令を出さず、ファームの途絶（0.5 s）で止める
  }
  UpdateCmdVel(cmd);
}

bool Gamepad::Pressed(int button) const
{
  return button >= 0 && static_cast<size_t>(button) < joy_msg_.buttons.size() &&
         joy_msg_.buttons[static_cast<size_t>(button)] != 0;
}

float Gamepad::Axis(int axis) const
{
  return (axis >= 0 && static_cast<size_t>(axis) < joy_msg_.axes.size()) ?
         joy_msg_.axes[static_cast<size_t>(axis)] : 0.0f;
}

float Gamepad::Trigger(int axis, bool seen) const
{
  return seen ? Axis(axis) : 1.0f;
}

void Gamepad::UpdateCmdVel(rabbits_msgs::msg::ReferenceCommand & cmd)
{
  rabbits_interface::InitReference(cmd, body_height_default_);

  // --- 足回り（△ で歩き: 速度を落として speed = 0）
  const bool walk = Pressed(layout_.triangle);
  const double vel = max_omni_vel_ * (walk ? walk_scale_ : 1.0);
  const double rot = max_omni_rot_vel_ * (walk ? walk_scale_ : 1.0);
  // 並進（左スティック基本、十字キーで上書き）
  cmd.chassis_vel.x = vel * Axis(layout_.left_y);
  cmd.chassis_vel.y = vel * Axis(layout_.left_x);
  if (Axis(layout_.dpad_y) != 0.0f) {
    cmd.chassis_vel.x = vel * Axis(layout_.dpad_y);
  }
  if (Axis(layout_.dpad_x) != 0.0f) {
    cmd.chassis_vel.y = vel * Axis(layout_.dpad_x);
  }
  // 斜めでも並進の大きさは vel まで（向きは保つ）
  rabcl::Utils::LimitNorm(cmd.chassis_vel.x, cmd.chassis_vel.y, vel);
  // 旋回（トリガーは離して +1、全押しで -1）。L2 = 左旋回 = 正、R2 = 右旋回 = 負（REP-103）
  cmd.chassis_vel.z = rot * 0.5 * (1.0 - Trigger(layout_.l2, l2_seen_)) -
    rot * 0.5 * (1.0 - Trigger(layout_.r2, r2_seen_));

  // --- 車体姿勢（□ でしゃがみ、背面ボタンでリーンのトグル。状態は JoyCB で lean_ に更新済み）
  if (Pressed(layout_.square)) {
    cmd.body_height = 0.0f;
  }
  cmd.body_roll = static_cast<float>(lean_.side() * lean_roll_);

  // --- 視点（右スティック分を積分）。上 = 見上げる = pitch 負（REP-103）
  view_.AddDelta(
    static_cast<float>(Axis(layout_.right_x) * YAW_RAD_PER_UNIT),
    static_cast<float>(-Axis(layout_.right_y) * PITCH_RAD_PER_UNIT));
  const rabcl::Attitude view = view_.Get();
  rabbits_interface::SetJointPosition(cmd, YAW_JOINT, view.yaw);
  rabbits_interface::SetJointPosition(cmd, PITCH_JOINT, view.pitch);

  // --- 動作モード
  rabbits_interface::SetMode(cmd, MODE_FIRE, Pressed(layout_.r1) ? 1 : 0);
  uint8_t load = Pressed(layout_.l1) ? 1 : 0;
  if (Pressed(layout_.circle)) {
    load = 2;
  }
  rabbits_interface::SetMode(cmd, MODE_LOAD, load);
  rabbits_interface::SetMode(cmd, MODE_SPEED, walk ? 0 : 1);
  rabbits_interface::SetMode(cmd, MODE_CHASSIS, Pressed(layout_.cross) ? 1 : 0);

  cmd.header.stamp = get_clock()->now();
  cmd_pub_->publish(cmd);
}

#ifndef RABBITS_INTERFACE_EXCLUDE_MAIN
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Gamepad>());
  rclcpp::shutdown();
  return 0;
}
#endif
