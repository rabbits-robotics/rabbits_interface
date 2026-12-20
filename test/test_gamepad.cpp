#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/empty.hpp>

#include "rabbits_interface/gamepad_node.hpp"
#include "rabbits_interface/reference_builder.hpp"

using rabbits_interface::GetJointPosition;
using rabbits_interface::GetMode;
using rabbits_msgs::msg::ReferenceCommand;

class GamepadTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    MakeNode(-1, -1);
  }

  // lean_left_button / lean_right_button（と追加のパラメータ）を指定してノードを作り直す
  void MakeNode(int lean_left, int lean_right, std::vector<rclcpp::Parameter> extra = {})
  {
    node_.reset();
    std::vector<rclcpp::Parameter> params = {
      rclcpp::Parameter("max_omni_vel", 1.0),
      rclcpp::Parameter("max_omni_rot_vel", 2.0),
      rclcpp::Parameter("max_yaw_rot_vel", 3.0),
      rclcpp::Parameter("max_pitch_rot_vel", 3.0),
      rclcpp::Parameter("walk_scale", 0.4),
      rclcpp::Parameter("body_height_default", 0.5),
      rclcpp::Parameter("lean_roll", 0.15),
      rclcpp::Parameter("lean_left_button", lean_left),
      rclcpp::Parameter("lean_right_button", lean_right),
    };
    params.insert(params.end(), extra.begin(), extra.end());
    node_ = std::make_shared<Gamepad>(rclcpp::NodeOptions().parameter_overrides(params));
  }

  // 汎用 HID で読まれた DS4 互換機（config/gamepad/onefun_ps4.yaml と同じ並び）
  void MakeOnefunNode()
  {
    MakeNode(10, 11, {
      rclcpp::Parameter("axis_right_x", 2),
      rclcpp::Parameter("axis_l2", 3),
      rclcpp::Parameter("axis_r2", 4),
      rclcpp::Parameter("axis_right_y", 5),
      rclcpp::Parameter("button_square", 0),
      rclcpp::Parameter("button_cross", 1),
      rclcpp::Parameter("button_circle", 2),
      rclcpp::Parameter("button_triangle", 3),
      });
  }

  void TearDown() override
  {
    node_.reset();
  }

  // DualShock 4（joy_linux）: axes 8、buttons 13。背面ボタン付きの機種では buttons が増える
  static sensor_msgs::msg::Joy MakeJoy()
  {
    sensor_msgs::msg::Joy joy;
    joy.axes.resize(8, 0.0f);
    joy.buttons.resize(13, 0);
    return joy;
  }

  ReferenceCommand Update(const sensor_msgs::msg::Joy & joy)
  {
    node_->JoyCB(std::make_shared<sensor_msgs::msg::Joy>(joy));
    ReferenceCommand cmd;
    node_->UpdateCmdVel(cmd);
    return cmd;
  }

  std::shared_ptr<Gamepad> node_;
};

TEST_F(GamepadTest, DpadUpSetsChassisFwd)
{
  auto joy = MakeJoy();
  joy.axes[7] = 1.0f;
  EXPECT_DOUBLE_EQ(1.0, Update(joy).chassis_vel.x);
}

TEST_F(GamepadTest, DpadDownSetsChassisBwd)
{
  auto joy = MakeJoy();
  joy.axes[7] = -1.0f;
  EXPECT_DOUBLE_EQ(-1.0, Update(joy).chassis_vel.x);
}

TEST_F(GamepadTest, DpadLeftSetsChassisLeft)
{
  auto joy = MakeJoy();
  joy.axes[6] = 1.0f;
  EXPECT_DOUBLE_EQ(1.0, Update(joy).chassis_vel.y);
}

TEST_F(GamepadTest, DpadRightSetsChassisRight)
{
  auto joy = MakeJoy();
  joy.axes[6] = -1.0f;
  EXPECT_DOUBLE_EQ(-1.0, Update(joy).chassis_vel.y);
}

TEST_F(GamepadTest, LeftStickSetsChassis)
{
  auto joy = MakeJoy();
  joy.axes[1] = 0.5f;
  joy.axes[0] = -0.5f;
  const auto cmd = Update(joy);
  EXPECT_DOUBLE_EQ(0.5, cmd.chassis_vel.x);
  EXPECT_DOUBLE_EQ(-0.5, cmd.chassis_vel.y);
}

// 斜めでも並進の大きさは max_omni_vel まで（向きは保つ）
TEST_F(GamepadTest, LeftStickDiagonalKeepsSpeedWithinMax)
{
  auto joy = MakeJoy();
  joy.axes[1] = 1.0f;
  joy.axes[0] = -1.0f;
  const auto cmd = Update(joy);
  EXPECT_NEAR(std::sqrt(0.5), cmd.chassis_vel.x, 1e-9);
  EXPECT_NEAR(-std::sqrt(0.5), cmd.chassis_vel.y, 1e-9);
}

TEST_F(GamepadTest, DpadDiagonalKeepsSpeedWithinMax)
{
  auto joy = MakeJoy();
  joy.axes[7] = -1.0f;
  joy.axes[6] = 1.0f;
  const auto cmd = Update(joy);
  EXPECT_NEAR(-std::sqrt(0.5), cmd.chassis_vel.x, 1e-9);
  EXPECT_NEAR(std::sqrt(0.5), cmd.chassis_vel.y, 1e-9);
}

TEST_F(GamepadTest, WalkDiagonalKeepsSpeedWithinWalkSpeed)
{
  auto joy = MakeJoy();
  joy.axes[7] = 1.0f;
  joy.axes[6] = 1.0f;
  joy.buttons[2] = 1;
  const auto cmd = Update(joy);
  EXPECT_NEAR(0.4, std::hypot(cmd.chassis_vel.x, cmd.chassis_vel.y), 1e-9);
  EXPECT_NEAR(cmd.chassis_vel.x, cmd.chassis_vel.y, 1e-9);
}

TEST_F(GamepadTest, R2TurnsRight)
{
  auto joy = MakeJoy();
  joy.axes[2] = 1.0f;   // L2 離し
  joy.axes[5] = -1.0f;  // R2 全押し → 右旋回 = REP-103 で負
  EXPECT_DOUBLE_EQ(-2.0, Update(joy).chassis_vel.z);
}

TEST_F(GamepadTest, L2TurnsLeft)
{
  auto joy = MakeJoy();
  joy.axes[2] = -1.0f;  // L2 全押し → 左旋回 = 正
  joy.axes[5] = 1.0f;   // R2 離し
  EXPECT_DOUBLE_EQ(2.0, Update(joy).chassis_vel.z);
}

// Linux の joystick はトリガー軸を一度動かすまで 0（半押し相当）と報告する。
// まだ一度も 0 以外を見ていないトリガーは「離している」とみなす
TEST_F(GamepadTest, UntouchedTriggerCountsAsReleased)
{
  auto joy = MakeJoy();   // L2 = R2 = 0（未報告）
  EXPECT_DOUBLE_EQ(0.0, Update(joy).chassis_vel.z);
  joy.axes[5] = -1.0f;    // R2 だけ全押し。L2 は未報告のまま
  EXPECT_DOUBLE_EQ(-2.0, Update(joy).chassis_vel.z);
  joy.axes[5] = 1.0f;     // R2 を離す → 旋回 0 に戻る（L2 の 0 を半押しと読まない）
  EXPECT_DOUBLE_EQ(0.0, Update(joy).chassis_vel.z);
}

TEST_F(GamepadTest, TouchedTriggerAtZeroIsHalfPressed)
{
  auto joy = MakeJoy();
  joy.axes[2] = 1.0f;   // L2 離し（報告済み）
  joy.axes[5] = -1.0f;  // R2 を一度全押し
  Update(joy);
  joy.axes[5] = 0.0f;   // 報告済みの R2 が 0 → 本当の半押し
  EXPECT_DOUBLE_EQ(-1.0, Update(joy).chassis_vel.z);
}

TEST_F(GamepadTest, CrossSetsInfiniteRotation)
{
  auto joy = MakeJoy();
  joy.buttons[0] = 1;
  EXPECT_EQ(1, GetMode(Update(joy), "chassis"));
}

TEST_F(GamepadTest, TriangleWalks)
{
  auto joy = MakeJoy();
  joy.axes[7] = 1.0f;
  joy.buttons[2] = 1;
  const auto cmd = Update(joy);
  EXPECT_DOUBLE_EQ(0.4, cmd.chassis_vel.x);
  EXPECT_EQ(0, GetMode(cmd, "speed"));
}

TEST_F(GamepadTest, SquareCrouches)
{
  auto joy = MakeJoy();
  joy.buttons[3] = 1;
  EXPECT_FLOAT_EQ(0.0f, Update(joy).body_height);
}

TEST_F(GamepadTest, DefaultIsRunAndDefaultHeight)
{
  const auto cmd = Update(MakeJoy());
  EXPECT_EQ(1, GetMode(cmd, "speed"));
  EXPECT_FLOAT_EQ(0.5f, cmd.body_height);
  EXPECT_FLOAT_EQ(0.0f, cmd.body_roll);
  EXPECT_EQ(1, GetMode(cmd, "stabilize"));
}

TEST_F(GamepadTest, LeanDisabledWhenButtonsUnassigned)
{
  auto joy = MakeJoy();
  for (auto & b : joy.buttons) {
    b = 1;
  }
  EXPECT_FLOAT_EQ(0.0f, Update(joy).body_roll);
}

// リーンはトグル（設計 2026-11-30-lean-toggle-design.md）。game_client と同じ挙動
TEST_F(GamepadTest, LeanButtonsToggle)
{
  MakeNode(8, 9);
  auto joy = MakeJoy();
  joy.buttons[8] = 1;
  EXPECT_FLOAT_EQ(-0.15f, Update(joy).body_roll);
  EXPECT_FLOAT_EQ(-0.15f, Update(joy).body_roll);  // 押し続けても変わらない
  joy.buttons[8] = 0;
  EXPECT_FLOAT_EQ(-0.15f, Update(joy).body_roll);  // 離しても保持
  joy.buttons[9] = 1;
  EXPECT_FLOAT_EQ(0.15f, Update(joy).body_roll);  // 反対側で切り替え
  joy.buttons[9] = 0;
  Update(joy);
  joy.buttons[9] = 1;
  EXPECT_FLOAT_EQ(0.0f, Update(joy).body_roll);  // 同じ側でもう一度 → 切
}

TEST_F(GamepadTest, LeanButtonsSameFrameIgnored)
{
  MakeNode(8, 9);
  auto joy = MakeJoy();
  joy.buttons[8] = 1;
  joy.buttons[9] = 1;
  EXPECT_FLOAT_EQ(0.0f, Update(joy).body_roll);
}

TEST_F(GamepadTest, SquareClearsLean)
{
  MakeNode(8, 9);
  auto joy = MakeJoy();
  joy.buttons[8] = 1;
  Update(joy);
  joy.buttons[8] = 0;
  ASSERT_FLOAT_EQ(-0.15f, Update(joy).body_roll);
  joy.buttons[3] = 1;  // □
  auto cmd = Update(joy);
  EXPECT_FLOAT_EQ(0.0f, cmd.body_roll);
  EXPECT_FLOAT_EQ(0.0f, cmd.body_height);
  joy.buttons[3] = 0;
  cmd = Update(joy);
  EXPECT_FLOAT_EQ(0.0f, cmd.body_roll);
  EXPECT_FLOAT_EQ(0.5f, cmd.body_height);
}

TEST_F(GamepadTest, LeanWhileSquareDoesNotLean)
{
  MakeNode(8, 9);
  auto joy = MakeJoy();
  joy.buttons[3] = 1;
  Update(joy);
  joy.buttons[8] = 1;
  EXPECT_FLOAT_EQ(0.0f, Update(joy).body_roll);
}

TEST_F(GamepadTest, RebootClearsLean)
{
  MakeNode(8, 9);
  auto joy = MakeJoy();
  joy.buttons[8] = 1;
  Update(joy);
  joy.buttons[8] = 0;
  ASSERT_FLOAT_EQ(-0.15f, Update(joy).body_roll);
  node_->FirmwareRebootCB(std::make_shared<std_msgs::msg::Empty>());
  EXPECT_FLOAT_EQ(0.0f, Update(joy).body_roll);
}

TEST_F(GamepadTest, DefaultHeightParameterIs075)
{
  auto node = std::make_shared<Gamepad>(rclcpp::NodeOptions());
  EXPECT_DOUBLE_EQ(0.75, node->get_parameter("body_height_default").as_double());
}

TEST_F(GamepadTest, LeanButtonOutOfRangeIsIgnored)
{
  MakeNode(20, 21);  // buttons は 13 個しか無い
  auto joy = MakeJoy();
  EXPECT_FLOAT_EQ(0.0f, Update(joy).body_roll);
}

TEST_F(GamepadTest, LayoutParametersRemapAxes)
{
  MakeOnefunNode();
  auto joy = MakeJoy();
  joy.axes[2] = 10.0f;  // 右スティック X → yaw 1.0
  joy.axes[3] = 1.0f;   // L2 離し
  joy.axes[4] = -1.0f;  // R2 全押し → 右旋回 −2.0
  const auto cmd = Update(joy);
  EXPECT_DOUBLE_EQ(1.0, GetJointPosition(cmd, "yaw_joint"));
  EXPECT_DOUBLE_EQ(-2.0, cmd.chassis_vel.z);
}

TEST_F(GamepadTest, LayoutParametersRemapButtons)
{
  MakeOnefunNode();
  auto joy = MakeJoy();
  joy.buttons[1] = 1;  // ×
  EXPECT_EQ(1, GetMode(Update(joy), "chassis"));
  joy.buttons[1] = 0;
  joy.buttons[0] = 1;  // □
  EXPECT_FLOAT_EQ(0.0f, Update(joy).body_height);
  joy.buttons[0] = 0;
  joy.buttons[2] = 1;  // ○
  EXPECT_EQ(2, GetMode(Update(joy), "load"));
  joy.buttons[2] = 0;
  joy.buttons[3] = 1;  // △
  EXPECT_EQ(0, GetMode(Update(joy), "speed"));
}

TEST_F(GamepadTest, LayoutDefaultIsDualShock4)
{
  auto joy = MakeJoy();
  joy.buttons[0] = 1;  // × は 0 のまま
  joy.axes[3] = 10.0f;  // 右スティック X は 3 のまま
  const auto cmd = Update(joy);
  EXPECT_EQ(1, GetMode(cmd, "chassis"));
  EXPECT_DOUBLE_EQ(1.0, GetJointPosition(cmd, "yaw_joint"));
}

TEST_F(GamepadTest, Axis3SetsYaw)
{
  auto joy = MakeJoy();
  joy.axes[3] = 10.0f;  // yaw = 0 + 10/10 = 1.0
  EXPECT_DOUBLE_EQ(1.0, GetJointPosition(Update(joy), "yaw_joint"));
}

TEST_F(GamepadTest, YawWrapsToPlusMinusPi)
{
  auto joy = MakeJoy();
  joy.axes[3] = -50.0f;  // yaw = -5.0 → +1.28 に wrap
  const double yaw = GetJointPosition(Update(joy), "yaw_joint");
  EXPECT_NEAR(yaw, -5.0 + 2.0 * M_PI, 1e-5);
}

// 右スティック上 = 見上げる。pitch は REP-103（前が下がると正）なので負に積む
TEST_F(GamepadTest, RightStickUpLooksUp)
{
  auto joy = MakeJoy();
  joy.axes[4] = 1.0f;  // 上 → pitch = 0 - 1/20
  EXPECT_NEAR(-1.0 / 20.0, GetJointPosition(Update(joy), "pitch_joint"), 1e-6);
}

TEST_F(GamepadTest, PitchClampedLookingUp)
{
  auto joy = MakeJoy();
  joy.axes[4] = 1000.0f;  // 上に振り切り → 見上げ 15° で止まる
  EXPECT_NEAR(-M_PI / 12, GetJointPosition(Update(joy), "pitch_joint"), 1e-6);
}

TEST_F(GamepadTest, PitchClampedLookingDown)
{
  auto joy = MakeJoy();
  joy.axes[4] = -1000.0f;  // 下に振り切り → 見下ろし 30° で止まる
  EXPECT_NEAR(M_PI / 6, GetJointPosition(Update(joy), "pitch_joint"), 1e-6);
}

TEST_F(GamepadTest, RebootResetsView)
{
  auto joy = MakeJoy();
  joy.axes[3] = 10.0f;
  EXPECT_DOUBLE_EQ(1.0, GetJointPosition(Update(joy), "yaw_joint"));
  node_->FirmwareRebootCB(std::make_shared<std_msgs::msg::Empty>());
  joy.axes[3] = 0.0f;
  EXPECT_DOUBLE_EQ(0.0, GetJointPosition(Update(joy), "yaw_joint"));
}

TEST_F(GamepadTest, FireButtonSetsFireMode)
{
  auto joy = MakeJoy();
  joy.buttons[5] = 1;
  const auto cmd = Update(joy);
  EXPECT_EQ(1, GetMode(cmd, "fire"));
  EXPECT_EQ(1, cmd.mode_value[1]);  // mode_name[1] == "fire"
}

TEST_F(GamepadTest, Button4SetsLoad)
{
  auto joy = MakeJoy();
  joy.buttons[4] = 1;
  EXPECT_EQ(1, GetMode(Update(joy), "load"));
}

TEST_F(GamepadTest, CircleSetsLoad2)
{
  auto joy = MakeJoy();
  joy.buttons[1] = 1;
  EXPECT_EQ(2, GetMode(Update(joy), "load"));
}

TEST_F(GamepadTest, ReferenceCarriesYawPitchAndModes)
{
  const auto cmd = Update(MakeJoy());
  ASSERT_EQ(cmd.joint_name.size(), 2u);
  EXPECT_EQ(cmd.joint_name[0], "yaw_joint");
  EXPECT_EQ(cmd.joint_name[1], "pitch_joint");
  EXPECT_EQ(cmd.joint_position.size(), 2u);
  EXPECT_EQ(cmd.joint_velocity.size(), 2u);
  EXPECT_EQ(cmd.joint_effort.size(), 2u);
  EXPECT_EQ(cmd.joint_kp.size(), 2u);
  EXPECT_EQ(cmd.joint_kd.size(), 2u);
  ASSERT_EQ(cmd.mode_name.size(), 5u);
  EXPECT_EQ(cmd.mode_name[0], "load");
  EXPECT_EQ(cmd.mode_name[1], "fire");
  EXPECT_EQ(cmd.mode_name[2], "speed");
  EXPECT_EQ(cmd.mode_name[3], "chassis");
  EXPECT_EQ(cmd.mode_name[4], "stabilize");
  EXPECT_EQ(cmd.mode_value.size(), 5u);
}

TEST_F(GamepadTest, TimerCBWithEmptyJoyNoOp)
{
  // joy_msg_ is default (empty axes/buttons) → condition fails → no crash
  EXPECT_NO_THROW(node_->TimerCB());
}

TEST_F(GamepadTest, TimerCBPublishesReferenceCommand)
{
  ReferenceCommand::SharedPtr received;
  auto sub = node_->create_subscription<ReferenceCommand>(
    "reference_command", 10, [&](ReferenceCommand::SharedPtr msg) {received = msg;});
  node_->JoyCB(std::make_shared<sensor_msgs::msg::Joy>(MakeJoy()));
  node_->TimerCB();
  const auto start = std::chrono::steady_clock::now();
  while (received == nullptr &&
    std::chrono::steady_clock::now() - start < std::chrono::milliseconds(200))
  {
    rclcpp::spin_some(node_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_NE(received, nullptr);
  EXPECT_EQ(received->joint_name.size(), 2u);
}

TEST_F(GamepadTest, StaleJoyStopsPublishing)
{
  // joy が止まった（USB 抜け）ら指令を出さない → ファームの途絶で止まる
  int count = 0;
  auto sub = node_->create_subscription<ReferenceCommand>(
    "reference_command", 10, [&](ReferenceCommand::SharedPtr) {count++;});
  node_->JoyCB(std::make_shared<sensor_msgs::msg::Joy>(MakeJoy()));
  std::this_thread::sleep_for(std::chrono::milliseconds(250));  // JOY_TIMEOUT_S = 0.2
  node_->TimerCB();
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < std::chrono::milliseconds(100)) {
    rclcpp::spin_some(node_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_EQ(count, 0);
}

TEST_F(GamepadTest, NoJointStatesPublished)
{
  int count = 0;
  auto sub = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10, [&](sensor_msgs::msg::JointState::SharedPtr) {count++;});
  node_->JoyCB(std::make_shared<sensor_msgs::msg::Joy>(MakeJoy()));
  node_->TimerCB();
  const auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < std::chrono::milliseconds(100)) {
    rclcpp::spin_some(node_);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_EQ(count, 0);
}
