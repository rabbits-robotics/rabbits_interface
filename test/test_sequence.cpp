#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include "rabbits_interface/sequence.hpp"

using rabbits_interface::AngleUnwrap;
using rabbits_interface::ChannelLimit;
using rabbits_interface::ChannelNames;
using rabbits_interface::CheckLimits;
using rabbits_interface::Euler;
using rabbits_interface::EulerFromQuaternion;
using rabbits_interface::Median;
using rabbits_interface::ParseSequenceStep;
using rabbits_interface::ParseStep;
using rabbits_interface::StepAction;
using rabbits_interface::WriteChannels;
using rabcl::MotionStep;

namespace
{
const std::vector<std::string> JOINTS = {"yaw_joint", "pitch_joint"};
// yaw_joint 0, pitch_joint 1, chassis_x 2, chassis_y 3, chassis_wz 4, body_height 5, body_roll 6, body_pitch 7
const std::vector<std::string> CHANNELS = ChannelNames(JOINTS);
}  // namespace

TEST(Sequence, ChannelNamesListJointsThenFixedChannels)
{
  const std::vector<std::string> expected = {
    "yaw_joint", "pitch_joint", "chassis_x", "chassis_y", "chassis_wz",
    "body_height", "body_roll", "body_pitch"};
  EXPECT_EQ(CHANNELS, expected);
  EXPECT_EQ(ChannelNames({}).size(), rabbits_interface::FIXED_CHANNEL_COUNT);
}

TEST(Sequence, ParseStepReadsFourFields)
{
  MotionStep step = {};
  std::string error;
  ASSERT_TRUE(ParseStep("pitch_joint +0.3 0.5 1.0", CHANNELS, step, error)) << error;
  EXPECT_EQ(step.channel, 1);
  EXPECT_FLOAT_EQ(step.delta, 0.3f);
  EXPECT_FLOAT_EQ(step.rate, 0.5f);
  EXPECT_FLOAT_EQ(step.hold, 1.0f);
  ASSERT_TRUE(ParseStep("  yaw_joint\t-1.6   2  0 ", CHANNELS, step, error)) << error;
  EXPECT_EQ(step.channel, 0);
  EXPECT_FLOAT_EQ(step.delta, -1.6f);
  EXPECT_FLOAT_EQ(step.rate, 2.0f);
  EXPECT_FLOAT_EQ(step.hold, 0.0f);
  ASSERT_TRUE(ParseStep("chassis_wz 1.5 3.0 2.0", CHANNELS, step, error)) << error;
  EXPECT_EQ(step.channel, 4);
  ASSERT_TRUE(ParseStep("body_height -0.75 1e1 0.5", CHANNELS, step, error)) << error;
  EXPECT_EQ(step.channel, 5);
  EXPECT_FLOAT_EQ(step.rate, 10.0f);
}

// 動かす量が 0 の step は、待つだけ（速さは 0 でもよい）
TEST(Sequence, ParseStepAcceptsWaitStep)
{
  MotionStep step = {};
  std::string error;
  ASSERT_TRUE(ParseStep("yaw_joint 0 0 0.5", CHANNELS, step, error)) << error;
  EXPECT_FLOAT_EQ(step.delta, 0.0f);
  EXPECT_FLOAT_EQ(step.hold, 0.5f);
}

TEST(Sequence, ParseSequenceStepReadsModeSilenceAndMove)
{
  const std::vector<std::string> modes = {"load", "fire", "chassis"};
  MotionStep step = {};
  StepAction action;
  std::string error;
  ASSERT_TRUE(ParseSequenceStep("mode:chassis 1 4.0", CHANNELS, modes, step, action, error)) <<
    error;
  EXPECT_EQ(action.kind, StepAction::Kind::MODE);
  EXPECT_EQ(action.mode, 2);
  EXPECT_EQ(action.value, 1);
  EXPECT_FLOAT_EQ(step.delta, 0.0f);
  EXPECT_FLOAT_EQ(step.hold, 4.0f);
  ASSERT_TRUE(ParseSequenceStep("mode:load 255 0.05", CHANNELS, modes, step, action, error)) <<
    error;
  EXPECT_EQ(action.value, 255);
  ASSERT_TRUE(ParseSequenceStep("silence 1.5", CHANNELS, modes, step, action, error)) << error;
  EXPECT_EQ(action.kind, StepAction::Kind::SILENCE);
  EXPECT_FLOAT_EQ(step.hold, 1.5f);
  ASSERT_TRUE(
    ParseSequenceStep("pitch_joint 0.3 0.5 1.0", CHANNELS, modes, step, action, error)) << error;
  EXPECT_EQ(action.kind, StepAction::Kind::MOVE);
  EXPECT_EQ(step.channel, 1);
}

TEST(Sequence, ParseSequenceStepRejectsBadLines)
{
  const std::vector<std::string> modes = {"load", "fire", "chassis"};
  const std::vector<std::string> bad = {
    "", "mode:spin 1 1.0", "mode: 1 1.0", "mode:chassis 1", "mode:chassis 1 1.0 2.0",
    "mode:chassis 256 1.0", "mode:chassis -1 1.0", "mode:chassis 0.5 1.0", "mode:chassis on 1.0",
    "mode:chassis 1 0.04", "mode:chassis 1 nan", "silence", "silence 0", "silence -1.0",
    "silence 1.0 1.0", "silence long", "elbow_joint 0.3 0.5 1.0"};
  for (const std::string & line : bad) {
    MotionStep step = {};
    StepAction action;
    std::string error;
    EXPECT_FALSE(ParseSequenceStep(line, CHANNELS, modes, step, action, error)) << line;
    EXPECT_FALSE(error.empty()) << line;
  }
}

TEST(Sequence, ParseStepRejectsBadLines)
{
  const std::vector<std::string> bad = {
    "",
    "pitch_joint",
    "pitch_joint 0.3 0.5",            // 3 つしか無い
    "pitch_joint 0.3 0.5 1.0 extra",  // 5 つある
    "elbow_joint 0.3 0.5 1.0",        // 知らないチャンネル
    "pitch_joint abc 0.5 1.0",
    "pitch_joint 0.3x 0.5 1.0",
    "pitch_joint 0.3 0 1.0",          // 動かすのに、速さが 0
    "pitch_joint 0.3 -0.5 1.0",
    "pitch_joint 0.3 0.5 -1.0",       // 止める時間が負
    "pitch_joint nan 0.5 1.0",
    "pitch_joint 0.3 inf 1.0",
    "pitch_joint 0 0.5 0",            // 長さが 0
  };
  for (const std::string & line : bad) {
    MotionStep step = {};
    std::string error;
    EXPECT_FALSE(ParseStep(line, CHANNELS, step, error)) << "'" << line << "'";
    EXPECT_FALSE(error.empty()) << "'" << line << "'";
  }
}

class SequenceLimits : public ::testing::Test
{
protected:
  std::vector<double> initial_ = std::vector<double>(CHANNELS.size(), 0.0);
  std::vector<ChannelLimit> limits_ = std::vector<ChannelLimit>(CHANNELS.size());
  std::string error_;

  void SetUp() override
  {
    initial_[1] = -0.1;
    limits_[1] = ChannelLimit{true, -0.2, 0.45};
  }
};

TEST_F(SequenceLimits, AcceptsStepsInsideLimits)
{
  const std::vector<MotionStep> steps = {{1, 0.3f, 0.5f, 1.0f}, {1, -0.3f, 0.5f, 1.0f}};
  EXPECT_TRUE(CheckLimits(steps, 1, initial_, limits_, CHANNELS, error_)) << error_;
  EXPECT_TRUE(CheckLimits(steps, 100, initial_, limits_, CHANNELS, error_)) << error_;
  EXPECT_TRUE(CheckLimits(steps, 0, initial_, limits_, CHANNELS, error_)) << error_;
}

TEST_F(SequenceLimits, RejectsStepLeavingLimits)
{
  // −0.1 → +0.5（上限 0.45 を超える）→ −0.1
  const std::vector<MotionStep> steps = {{1, 0.6f, 0.5f, 1.0f}, {1, -0.6f, 0.5f, 1.0f}};
  EXPECT_FALSE(CheckLimits(steps, 1, initial_, limits_, CHANNELS, error_));
  EXPECT_NE(error_.find("pitch_joint"), std::string::npos) << error_;
  const std::vector<MotionStep> down = {{1, -0.2f, 0.5f, 1.0f}};  // −0.3（下限 −0.2 を超える）
  EXPECT_FALSE(CheckLimits(down, 1, initial_, limits_, CHANNELS, error_));
}

TEST_F(SequenceLimits, RejectsInitialValueOutsideLimits)
{
  initial_[1] = 0.5;
  EXPECT_FALSE(CheckLimits({{0, 0.3f, 0.5f, 1.0f}}, 1, initial_, limits_, CHANNELS, error_));
  EXPECT_NE(error_.find("pitch_joint"), std::string::npos) << error_;
}

// 1 周で +0.1 ずつずれる並び: 3 周までは収まり、4 周で上限を超える
TEST_F(SequenceLimits, CountsRepeats)
{
  const std::vector<MotionStep> steps = {{1, 0.3f, 0.5f, 1.0f}, {1, -0.2f, 0.5f, 1.0f}};
  EXPECT_TRUE(CheckLimits(steps, 3, initial_, limits_, CHANNELS, error_)) << error_;  // 最大 0.4
  EXPECT_FALSE(CheckLimits(steps, 5, initial_, limits_, CHANNELS, error_));  // 最大 0.6
  // 止めるまで繰り返すなら、1 周で元に戻らない並びは受けない
  EXPECT_FALSE(CheckLimits(steps, 0, initial_, limits_, CHANNELS, error_));
}

// 範囲の無いチャンネルは、どれだけ動いてもよい（Yaw を回し続ける、など）
TEST_F(SequenceLimits, IgnoresChannelsWithoutLimits)
{
  const std::vector<MotionStep> steps = {{0, 3.0f, 2.0f, 0.5f}};
  EXPECT_TRUE(CheckLimits(steps, 0, initial_, limits_, CHANNELS, error_)) << error_;
  EXPECT_TRUE(CheckLimits(steps, 1000, initial_, limits_, CHANNELS, error_)) << error_;
}

TEST_F(SequenceLimits, RejectsInvertedLimit)
{
  limits_[1] = ChannelLimit{true, 0.45, -0.2};
  EXPECT_FALSE(CheckLimits({{0, 0.3f, 0.5f, 1.0f}}, 1, initial_, limits_, CHANNELS, error_));
}

TEST(Sequence, WriteChannelsFillsCommandFields)
{
  rabbits_msgs::msg::ReferenceCommand cmd;
  cmd.joint_position.assign(2, 0.0f);
  WriteChannels({0.1, -0.2, 0.3, 0.4, 0.5, 0.6, 0.07, 0.08}, 2, cmd);
  EXPECT_FLOAT_EQ(cmd.joint_position[0], 0.1f);
  EXPECT_FLOAT_EQ(cmd.joint_position[1], -0.2f);
  EXPECT_DOUBLE_EQ(cmd.chassis_vel.x, 0.3);
  EXPECT_DOUBLE_EQ(cmd.chassis_vel.y, 0.4);
  EXPECT_DOUBLE_EQ(cmd.chassis_vel.z, 0.5);
  EXPECT_FLOAT_EQ(cmd.body_height, 0.6f);
  EXPECT_FLOAT_EQ(cmd.body_roll, 0.07f);
  EXPECT_FLOAT_EQ(cmd.body_pitch, 0.08f);
}

TEST(Sequence, AngleUnwrapContinuesAcrossPi)
{
  AngleUnwrap unwrap;
  EXPECT_FALSE(unwrap.has_value());
  EXPECT_DOUBLE_EQ(unwrap.Update(3.0), 3.0);
  EXPECT_TRUE(unwrap.has_value());
  EXPECT_NEAR(unwrap.Update(-3.0), 3.0 + (2.0 * M_PI - 6.0), 1e-9);  // π を越えて 0.283 進んだ
  EXPECT_NEAR(unwrap.Update(-2.0), 4.283185, 1e-5);
  EXPECT_NEAR(unwrap.Update(3.0), 3.0, 1e-9);  // 戻る
  unwrap.Reset();
  EXPECT_FALSE(unwrap.has_value());
  EXPECT_DOUBLE_EQ(unwrap.Update(-1.0), -1.0);
}

// bridge が IMU の向きをクォータニオンにする式（yaw, pitch, roll の順に回す）の逆
TEST(Sequence, EulerFromQuaternionRoundTrip)
{
  const double cases[][3] = {{0.0, 0.0, 0.0}, {1.0, 0.2, -0.1}, {-2.5, -0.4, 0.3}, {3.0, 0.5, 0.0}};
  for (const auto & c : cases) {
    const double cy = std::cos(c[0] * 0.5), sy = std::sin(c[0] * 0.5);
    const double cp = std::cos(c[1] * 0.5), sp = std::sin(c[1] * 0.5);
    const double cr = std::cos(c[2] * 0.5), sr = std::sin(c[2] * 0.5);
    const double w = cy * cr * cp + sy * sr * sp;
    const double x = cy * sr * cp - sy * cr * sp;
    const double y = cy * cr * sp + sy * sr * cp;
    const double z = sy * cr * cp - cy * sr * sp;
    const Euler e = EulerFromQuaternion(x, y, z, w);
    EXPECT_NEAR(e.yaw, c[0], 1e-9);
    EXPECT_NEAR(e.pitch, c[1], 1e-9);
    EXPECT_NEAR(e.roll, c[2], 1e-9);
  }
}

TEST(Sequence, MedianOfValues)
{
  EXPECT_DOUBLE_EQ(Median({3.0, 1.0, 2.0}), 2.0);
  EXPECT_DOUBLE_EQ(Median({4.0, 1.0, 2.0, 3.0}), 2.5);
  EXPECT_DOUBLE_EQ(Median({5.0}), 5.0);
  EXPECT_TRUE(std::isnan(Median({})));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
