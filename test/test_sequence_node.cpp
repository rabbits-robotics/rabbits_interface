#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "rabbits_interface/reference_builder.hpp"
#include "rabbits_interface/sequence_node.hpp"

using rabbits_interface::GetJointPosition;
using rabbits_interface::GetMode;
using rabbits_msgs::msg::ReferenceCommand;
using Phase = SequencePlayer::Phase;

class SequenceNodeTest : public ::testing::Test
{
protected:
  static constexpr double DT = 0.01;

  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void TearDown() override
  {
    node_.reset();
  }

  static rclcpp::Parameter Steps(const std::vector<std::string> & steps)
  {
    return rclcpp::Parameter("steps", steps);
  }

  void Make(const std::vector<rclcpp::Parameter> & params)
  {
    node_.reset();
    node_ = std::make_shared<SequencePlayer>(rclcpp::NodeOptions().parameter_overrides(params));
  }

  void Tick(int n)
  {
    for (int i = 0; i < n; ++i) {
      node_->Tick(DT);
    }
  }

  // phase になるまで進める。進めた回数を返す（max 回で変わらなければ −1）
  int TickUntil(Phase phase, int max = 100000)
  {
    for (int i = 0; i <= max; ++i) {
      if (node_->phase() == phase) {
        return i;
      }
      node_->Tick(DT);
    }
    return -1;
  }

  double Joint(const std::string & name) const
  {
    return GetJointPosition(node_->command(), name);
  }

  std::shared_ptr<SequencePlayer> node_;
};

// 始める前に、ほかのノードが見つかるのを待つ。その間は指令を出さない
TEST_F(SequenceNodeTest, WaitsBeforePublishing)
{
  Make({Steps({"yaw_joint 0.2 1.0 0.1"})});
  EXPECT_TRUE(node_->ok());
  Tick(40);
  EXPECT_EQ(node_->phase(), Phase::WAIT);
  EXPECT_EQ(node_->published(), 0u);
  EXPECT_NEAR(TickUntil(Phase::SETTLE), 10, 1);
}

// 始めの値を settle_time の間送る。kp / kd とモードは、パラメータどおり
TEST_F(SequenceNodeTest, SettleSendsInitialValuesGainsAndModes)
{
  Make({
    Steps({"pitch_joint 0.3 1.0 0.1"}),
    rclcpp::Parameter("settle_time", 0.2),
    rclcpp::Parameter("initial.pitch_joint", -0.1),
    rclcpp::Parameter("gains.yaw_joint.kp", 2000.0),
    rclcpp::Parameter("gains.pitch_joint.kd", 0.5),
    rclcpp::Parameter(
      "mode_names",
      std::vector<std::string>{"load", "fire", "speed", "chassis", "stabilize", "yaw_ff",
        "imu_lead"}),
    rclcpp::Parameter("modes.yaw_ff", 50),
    rclcpp::Parameter("modes.imu_lead", 40),
  });
  ASSERT_TRUE(node_->ok());
  ASSERT_GE(TickUntil(Phase::SETTLE), 0);
  Tick(1);
  const ReferenceCommand & cmd = node_->command();
  EXPECT_EQ(node_->published(), 1u);
  ASSERT_EQ(cmd.joint_name, (std::vector<std::string>{"yaw_joint", "pitch_joint"}));
  ASSERT_EQ(cmd.joint_position.size(), 2u);
  ASSERT_EQ(cmd.joint_velocity.size(), 2u);
  ASSERT_EQ(cmd.joint_effort.size(), 2u);
  ASSERT_EQ(cmd.joint_kp.size(), 2u);
  ASSERT_EQ(cmd.joint_kd.size(), 2u);
  EXPECT_FLOAT_EQ(cmd.joint_position[0], 0.0f);
  EXPECT_FLOAT_EQ(cmd.joint_position[1], -0.1f);
  EXPECT_FLOAT_EQ(cmd.joint_velocity[1], 0.0f);
  EXPECT_FLOAT_EQ(cmd.joint_effort[1], 0.0f);
  EXPECT_FLOAT_EQ(cmd.joint_kp[0], 2000.0f);
  EXPECT_FLOAT_EQ(cmd.joint_kd[0], 0.0f);
  EXPECT_FLOAT_EQ(cmd.joint_kp[1], 0.0f);
  EXPECT_FLOAT_EQ(cmd.joint_kd[1], 0.5f);
  EXPECT_DOUBLE_EQ(cmd.chassis_vel.x, 0.0);
  EXPECT_DOUBLE_EQ(cmd.chassis_vel.y, 0.0);
  EXPECT_DOUBLE_EQ(cmd.chassis_vel.z, 0.0);
  EXPECT_FLOAT_EQ(cmd.body_height, 0.75f);
  EXPECT_FLOAT_EQ(cmd.body_roll, 0.0f);
  EXPECT_FLOAT_EQ(cmd.body_pitch, 0.0f);
  ASSERT_EQ(cmd.mode_name.size(), 7u);
  ASSERT_EQ(cmd.mode_value.size(), 7u);
  EXPECT_EQ(GetMode(cmd, "load"), 0);
  EXPECT_EQ(GetMode(cmd, "fire"), 0);
  EXPECT_EQ(GetMode(cmd, "chassis"), 0);
  EXPECT_EQ(GetMode(cmd, "stabilize"), 1);
  EXPECT_EQ(GetMode(cmd, "yaw_ff"), 50);
  EXPECT_EQ(GetMode(cmd, "imu_lead"), 40);
  // 始めの値のまま、0.2 s
  EXPECT_NEAR(TickUntil(Phase::RUN), 19, 1);
  EXPECT_FLOAT_EQ(node_->command().joint_position[1], -0.1f);
}

// 関節の位置、車体の速度、車高のどのチャンネルも、指令の正しい場所に載る。動かした値は、次に動かすまで残る
TEST_F(SequenceNodeTest, PlaysStepsOnEachKindOfChannel)
{
  Make({
    Steps({"pitch_joint 0.3 1.0 0.1", "chassis_x 0.2 1.0 0.2", "body_height -0.25 1.0 0.25"}),
    rclcpp::Parameter("settle_time", 0.0),
    rclcpp::Parameter("initial.pitch_joint", -0.1),
  });
  ASSERT_TRUE(node_->ok());
  ASSERT_GE(TickUntil(Phase::RUN), 0);
  Tick(15);  // 0.15 s: pitch を動かしている
  EXPECT_NEAR(Joint("pitch_joint"), 0.05, 0.011);
  EXPECT_DOUBLE_EQ(node_->command().chassis_vel.x, 0.0);
  Tick(35);  // 0.5 s: 2 つ目の step に入って 0.1 s
  EXPECT_NEAR(Joint("pitch_joint"), 0.2, 1e-6);
  EXPECT_NEAR(node_->command().chassis_vel.x, 0.1, 0.011);
  EXPECT_FLOAT_EQ(node_->command().body_height, 0.75f);
  Tick(40);  // 0.9 s: 3 つ目の step に入って 0.1 s
  EXPECT_NEAR(Joint("pitch_joint"), 0.2, 1e-6);
  EXPECT_NEAR(node_->command().chassis_vel.x, 0.2, 1e-6);
  EXPECT_NEAR(node_->command().body_height, 0.65, 0.011);
  EXPECT_EQ(node_->phase(), Phase::RUN);
  EXPECT_TRUE(node_->reports().empty());  // 目標も関節角も届いていないが、関節の step は 1 つ終わっている
}

// 終わったら、車体の速度 0、kp / kd 0、modes_on_exit の値を 0.3 s 送る。関節の位置は最後の値のまま
TEST_F(SequenceNodeTest, FinishesWithExitCommand)
{
  Make({
    Steps({"yaw_joint 0.2 1.0 0.1", "chassis_wz 1.0 10.0 0.1"}),
    rclcpp::Parameter("settle_time", 0.0),
    rclcpp::Parameter("gains.yaw_joint.kp", 2000.0),
    rclcpp::Parameter("gains.yaw_joint.kd", 300.0),
    rclcpp::Parameter(
      "mode_names",
      std::vector<std::string>{"load", "fire", "speed", "chassis", "stabilize", "yaw_ff"}),
    rclcpp::Parameter("modes.yaw_ff", 50),
    rclcpp::Parameter("modes.speed", 1),
    rclcpp::Parameter("modes.stabilize", 0),
    rclcpp::Parameter("modes_on_exit.yaw_ff", 255),
  });
  ASSERT_TRUE(node_->ok());
  ASSERT_GE(TickUntil(Phase::RUN), 0);
  Tick(45);
  EXPECT_EQ(node_->phase(), Phase::RUN);
  EXPECT_NEAR(node_->command().chassis_vel.z, 1.0, 1e-6);
  EXPECT_EQ(GetMode(node_->command(), "speed"), 1);
  EXPECT_EQ(GetMode(node_->command(), "stabilize"), 0);
  EXPECT_NEAR(TickUntil(Phase::EXIT), 5, 2);
  Tick(1);
  const ReferenceCommand cmd = node_->command();
  EXPECT_DOUBLE_EQ(cmd.chassis_vel.z, 0.0);
  EXPECT_NEAR(Joint("yaw_joint"), 0.2, 1e-6);
  EXPECT_FLOAT_EQ(cmd.joint_kp[0], 0.0f);
  EXPECT_FLOAT_EQ(cmd.joint_kd[0], 0.0f);
  EXPECT_EQ(GetMode(cmd, "yaw_ff"), 255);
  EXPECT_EQ(GetMode(cmd, "speed"), 0);       // 指定の無いモードは 0
  EXPECT_EQ(GetMode(cmd, "stabilize"), 0);   // 安定化は、流していた間の値のまま
  EXPECT_FALSE(node_->done());
  EXPECT_NEAR(TickUntil(Phase::DONE), 29, 2);
  EXPECT_TRUE(node_->done());
  EXPECT_TRUE(node_->ok());
  const size_t published = node_->published();
  Tick(10);
  EXPECT_EQ(node_->published(), published);  // 終わったあとは出さない
}

// モードを変える step。値は次に変えるまで残り、次の周へも持ち越す。終わりは modes_on_exit
TEST_F(SequenceNodeTest, ModeStepsChangeModes)
{
  Make({
    Steps({"chassis_x 0 0 0.1", "mode:chassis 1 0.2", "chassis_x 0.2 100.0 0.1",
      "mode:fire 1 0.1"}),
    rclcpp::Parameter("settle_time", 0.0),
    rclcpp::Parameter("repeat", 2),
  });
  ASSERT_TRUE(node_->ok());
  ASSERT_GE(TickUntil(Phase::RUN), 0);
  Tick(8);
  EXPECT_EQ(GetMode(node_->command(), "chassis"), 0);
  Tick(5);  // 0.13 s
  EXPECT_EQ(GetMode(node_->command(), "chassis"), 1);
  EXPECT_EQ(GetMode(node_->command(), "fire"), 0);
  Tick(22);  // 0.35 s: 並進の step でも、値は残る
  EXPECT_EQ(GetMode(node_->command(), "chassis"), 1);
  EXPECT_NEAR(node_->command().chassis_vel.x, 0.2, 1e-6);
  Tick(10);  // 0.45 s
  EXPECT_EQ(GetMode(node_->command(), "fire"), 1);
  Tick(10);  // 0.55 s: 2 周目の最初の step
  EXPECT_EQ(GetMode(node_->command(), "chassis"), 1);
  EXPECT_EQ(GetMode(node_->command(), "fire"), 1);
  ASSERT_GE(TickUntil(Phase::EXIT), 0);
  EXPECT_EQ(GetMode(node_->command(), "chassis"), 0);
  EXPECT_EQ(GetMode(node_->command(), "fire"), 0);
  EXPECT_DOUBLE_EQ(node_->command().chassis_vel.x, 0.0);
}

// 並びの最初の step がモードでも、始まりから効く
TEST_F(SequenceNodeTest, FirstStepCanBeMode)
{
  Make({Steps({"mode:fire 1 0.1"}), rclcpp::Parameter("settle_time", 0.0)});
  ASSERT_TRUE(node_->ok());
  ASSERT_GE(TickUntil(Phase::RUN), 0);
  Tick(1);
  EXPECT_EQ(GetMode(node_->command(), "fire"), 1);
}

// 1 回でいくつも step が進んでも、間のモードの変更が抜けない
TEST_F(SequenceNodeTest, ModeStepsAreNotSkippedByALongTick)
{
  Make({
    Steps({"chassis_x 0 0 0.1", "mode:fire 1 0.05", "mode:load 1 0.05", "mode:load 2 0.05",
      "chassis_x 0 0 1.0"}),
    rclcpp::Parameter("settle_time", 0.0),
  });
  ASSERT_TRUE(node_->ok());
  ASSERT_GE(TickUntil(Phase::RUN), 0);
  node_->Tick(0.5);
  EXPECT_EQ(GetMode(node_->command(), "fire"), 1);
  EXPECT_EQ(GetMode(node_->command(), "load"), 2);
}

// 送信を止める step の間は 1 つも出さない。終わると、同じ値で続ける
TEST_F(SequenceNodeTest, SilenceStopsPublishing)
{
  Make({
    Steps({"chassis_x 0.3 100.0 0.1", "silence 0.5", "chassis_x 0 0 0.2"}),
    rclcpp::Parameter("settle_time", 0.0),
  });
  ASSERT_TRUE(node_->ok());
  ASSERT_GE(TickUntil(Phase::RUN), 0);
  Tick(15);
  const size_t before = node_->published();
  Tick(40);
  EXPECT_EQ(node_->published(), before);
  EXPECT_EQ(node_->phase(), Phase::RUN);
  Tick(10);
  EXPECT_GT(node_->published(), before);
  EXPECT_NEAR(node_->command().chassis_vel.x, 0.3, 1e-6);
}

// 送信を止めている間の Ctrl-C でも、終わりの指令を出す
TEST_F(SequenceNodeTest, StopDuringSilenceSendsExitCommand)
{
  Make({
    Steps({"mode:fire 1 0.1", "chassis_x 0.3 100.0 0.1", "silence 5.0"}),
    rclcpp::Parameter("settle_time", 0.0),
  });
  ASSERT_TRUE(node_->ok());
  ASSERT_GE(TickUntil(Phase::RUN), 0);
  Tick(50);
  const size_t before = node_->published();
  EXPECT_EQ(GetMode(node_->command(), "fire"), 1);
  node_->RequestStop();
  Tick(1);
  EXPECT_GT(node_->published(), before);
  EXPECT_DOUBLE_EQ(node_->command().chassis_vel.x, 0.0);
  EXPECT_EQ(GetMode(node_->command(), "fire"), 0);
  EXPECT_GE(TickUntil(Phase::DONE), 0);
}

// config/sequence/ の並びが、どれも読めて最後まで流れる。車体を動かす並びは、指令の速度を足し合わせた位置が
// 中心から 0.13 m を超えず、中心に戻る（台上だけで流す gamma_silence は除く）
TEST_F(SequenceNodeTest, ConfigFilesPlayToTheEnd)
{
  for (const std::string name : {"gamma_gimbal_yaw", "gamma_gimbal_pitch", "gamma_body",
      "gamma_silence", "gamma_feed", "gamma_drive", "gamma_spin", "gamma_lean_drive"})
  {
    node_.reset();
    node_ = std::make_shared<SequencePlayer>(
      rclcpp::NodeOptions().arguments(
        {"--ros-args", "--params-file", std::string(SEQUENCE_CONFIG_DIR) + "/" + name + ".yaml"}));
    ASSERT_TRUE(node_->ok()) << name;
    ASSERT_GE(TickUntil(Phase::RUN), 0) << name;
    double x = 0.0;
    double y = 0.0;
    double wz = 0.0;
    double far = 0.0;
    for (int i = 0; i < 100000 && node_->phase() == Phase::RUN; ++i) {
      node_->Tick(DT);
      const ReferenceCommand & cmd = node_->command();
      x += cmd.chassis_vel.x * DT;
      y += cmd.chassis_vel.y * DT;
      wz += cmd.chassis_vel.z * DT;
      far = std::max(far, std::hypot(x, y));
    }
    ASSERT_EQ(node_->phase(), Phase::EXIT) << name;
    for (const std::string mode : {"load", "fire", "chassis"}) {
      EXPECT_EQ(GetMode(node_->command(), mode), 0) << name;
    }
    if (name != "gamma_silence") {
      EXPECT_LE(far, 0.13) << name;
      EXPECT_NEAR(std::hypot(x, y), 0.0, 0.02) << name;
      EXPECT_NEAR(wz, 0.0, 0.05) << name;
    }
  }
}

TEST_F(SequenceNodeTest, RepeatsTheSequence)
{
  Make({
    Steps({"yaw_joint 0.1 1.0 0.0", "yaw_joint -0.1 1.0 0.0"}),
    rclcpp::Parameter("settle_time", 0.0),
    rclcpp::Parameter("repeat", 3),
  });
  ASSERT_TRUE(node_->ok());
  ASSERT_GE(TickUntil(Phase::RUN), 0);
  EXPECT_NEAR(TickUntil(Phase::EXIT), 60, 2);  // 1 周 0.2 s × 3
  EXPECT_NEAR(Joint("yaw_joint"), 0.0, 1e-6);
}

// repeat 0 は、止めるまで繰り返す
TEST_F(SequenceNodeTest, RepeatZeroRunsUntilStopped)
{
  Make({
    Steps({"yaw_joint 0.1 1.0 0.0", "yaw_joint -0.1 1.0 0.0"}),
    rclcpp::Parameter("settle_time", 0.0),
    rclcpp::Parameter("repeat", 0),
  });
  ASSERT_TRUE(node_->ok());
  ASSERT_GE(TickUntil(Phase::RUN), 0);
  Tick(2005);
  EXPECT_EQ(node_->phase(), Phase::RUN);
  const double yaw = Joint("yaw_joint");
  EXPECT_GT(yaw, 0.02);
  node_->RequestStop();
  EXPECT_EQ(node_->phase(), Phase::EXIT);
  Tick(1);
  EXPECT_NEAR(Joint("yaw_joint"), yaw, 1e-6);  // 止めた所で保持（戻さない）
  EXPECT_GE(TickUntil(Phase::DONE), 0);
  EXPECT_TRUE(node_->ok());
}

TEST_F(SequenceNodeTest, StopWhileWaitingEndsWithoutPublishing)
{
  Make({Steps({"yaw_joint 0.2 1.0 0.1"})});
  Tick(10);
  node_->RequestStop();
  EXPECT_TRUE(node_->done());
  EXPECT_EQ(node_->published(), 0u);
}

// パラメータがおかしいときは、指令を出さずに終わる
TEST_F(SequenceNodeTest, RefusesBadParameters)
{
  const std::vector<std::vector<rclcpp::Parameter>> cases = {
    {},                                                  // steps が無い
    {Steps({"yaw_joint 0.2 1.0 0.1", "yaw_joint 0.2"})},  // 読めない step
    {Steps({"elbow_joint 0.2 1.0 0.1"})},                 // 知らないチャンネル
    {Steps({"mode:spin 1 1.0"})},                         // 知らないモード
    {Steps({"silence 0.01"})},                            // 短すぎる
    {Steps({"pitch_joint 0.6 1.0 0.1"}),                  // limit を超える
      rclcpp::Parameter("limit.pitch_joint", std::vector<double>{-0.2, 0.45})},
    {Steps({"pitch_joint 0.1 1.0 0.1"}),                  // 繰り返すと limit を超える
      rclcpp::Parameter("repeat", 10),
      rclcpp::Parameter("limit.pitch_joint", std::vector<double>{-0.2, 0.45})},
    {Steps({"pitch_joint 0.1 1.0 0.1"}),                  // limit の数が 2 つでない
      rclcpp::Parameter("limit.pitch_joint", std::vector<double>{0.45})},
    {Steps({"yaw_joint 0.2 1.0 0.1"}), rclcpp::Parameter("imu_axis.yaw_joint", "heading")},
    {Steps({"yaw_joint 0.2 1.0 0.1"}), rclcpp::Parameter("modes.load", 300)},
    {Steps({"yaw_joint 0.2 1.0 0.1"}), rclcpp::Parameter("modes_on_exit.load", -1)},
    {Steps({"yaw_joint 0.2 1.0 0.1"}), rclcpp::Parameter("gains.yaw_joint.kp", -1.0)},
    {Steps({"yaw_joint 0.2 1.0 0.1"}), rclcpp::Parameter("settle_time", -1.0)},
    {Steps({"yaw_joint 0.2 1.0 0.1"}), rclcpp::Parameter("initial.yaw_joint", "left")},
  };
  for (size_t i = 0; i < cases.size(); ++i) {
    Make(cases[i]);
    EXPECT_FALSE(node_->ok()) << i;
    EXPECT_TRUE(node_->done()) << i;
    Tick(200);
    EXPECT_EQ(node_->published(), 0u) << i;
  }
}

// 数のパラメータは、整数で書いても受ける（YAML で 0 や [-1, 1] と書ける）
TEST_F(SequenceNodeTest, AcceptsIntegersForNumbers)
{
  Make({
    Steps({"pitch_joint 1 1 0"}),
    rclcpp::Parameter("settle_time", 0),
    rclcpp::Parameter("initial.pitch_joint", -1),
    rclcpp::Parameter("limit.pitch_joint", std::vector<int64_t>{-1, 1}),
    rclcpp::Parameter("gains.pitch_joint.kp", 12),
  });
  ASSERT_TRUE(node_->ok());
  ASSERT_GE(TickUntil(Phase::RUN), 0);
  Tick(1);
  EXPECT_FLOAT_EQ(node_->command().joint_kp[1], 12.0f);
  EXPECT_NEAR(Joint("pitch_joint"), -0.99, 1e-6);
}

// ほかに reference_command を出しているノードがあれば、指令を出さずに終わる
TEST_F(SequenceNodeTest, RefusesWhenAnotherNodePublishes)
{
  auto other = std::make_shared<rclcpp::Node>("other_operator");
  auto other_pub = other->create_publisher<ReferenceCommand>("reference_command", 10);
  Make({Steps({"yaw_joint 0.2 1.0 0.1"})});
  ASSERT_TRUE(node_->ok());
  for (int i = 0; i < 200 && node_->count_publishers("reference_command") < 2; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_GE(node_->count_publishers("reference_command"), 2u);
  Tick(100);
  EXPECT_TRUE(node_->done());
  EXPECT_FALSE(node_->ok());
  EXPECT_EQ(node_->published(), 0u);
  // 次のテストのノードに、消したノードが見えないようにする
  other_pub.reset();
  other.reset();
  for (int i = 0; i < 200 && node_->count_publishers("reference_command") > 1; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_LE(node_->count_publishers("reference_command"), 1u);
}

// 始めたあとで、ほかのノードが指令を出し始めたら、終わりの指令を送って止まる（始めの値を送っている間も、流している間も）
TEST_F(SequenceNodeTest, StopsWhenAnotherNodeStartsPublishing)
{
  for (const bool during_settle : {true, false}) {
    Make({
      Steps({"yaw_joint 0.1 1.0 0.0", "yaw_joint -0.1 1.0 0.0"}),
      rclcpp::Parameter("settle_time", during_settle ? 5.0 : 0.0),
      rclcpp::Parameter("repeat", 0),
      rclcpp::Parameter("gains.yaw_joint.kp", 2000.0),
    });
    ASSERT_TRUE(node_->ok());
    ASSERT_GE(TickUntil(during_settle ? Phase::SETTLE : Phase::RUN), 0);
    Tick(5);
    ASSERT_EQ(node_->phase(), during_settle ? Phase::SETTLE : Phase::RUN);
    EXPECT_FLOAT_EQ(node_->command().joint_kp[0], 2000.0f);

    auto other = std::make_shared<rclcpp::Node>("other_operator");
    auto other_pub = other->create_publisher<ReferenceCommand>("reference_command", 10);
    for (int i = 0; i < 200 && node_->count_publishers("reference_command") < 2; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_GE(node_->count_publishers("reference_command"), 2u);
    Tick(1);
    EXPECT_EQ(node_->phase(), Phase::EXIT) << during_settle;
    EXPECT_FALSE(node_->ok()) << during_settle;
    EXPECT_FLOAT_EQ(node_->command().joint_kp[0], 0.0f) << during_settle;
    EXPECT_GE(TickUntil(Phase::DONE, 100), 0) << during_settle;

    other_pub.reset();
    other.reset();
    for (int i = 0; i < 200 && node_->count_publishers("reference_command") > 1; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_LE(node_->count_publishers("reference_command"), 1u);
  }
}

// 関節の目標（motor_commands）と関節角（joint_states）、IMU を流し込んで、step ごとの数字が出る
class SequenceMeasureTest : public SequenceNodeTest
{
protected:
  static constexpr double TAU = 0.1;  // 模擬する関節の遅れ [s]

  static builtin_interfaces::msg::Time Stamp(double t)
  {
    builtin_interfaces::msg::Time stamp;
    const int64_t ns = std::llround(t * 1e9);  // 秒とナノ秒に分ける前に丸める（端数の繰り上がりで 1 秒戻らない）
    stamp.sec = static_cast<int32_t>(ns / 1000000000);
    stamp.nanosec = static_cast<uint32_t>(ns % 1000000000);
    return stamp;
  }

  static double Wrap(double angle)
  {
    return std::remainder(angle, 2.0 * M_PI);
  }

  // 1 周期: ノードを進め、指令に 1 次遅れでついていく関節を模擬して、目標 / 関節角 / IMU を渡す。
  // IMU の向きは、関節角 + imu_offset（IMU の 0 は関節と合っていない）
  void Step(const std::string & joint, int axis, double imu_offset)
  {
    node_->Tick(DT);
    time_ += DT;
    if (node_->published() == 0) {
      return;
    }
    const double target = GetJointPosition(node_->command(), joint);
    if (!started_) {
      actual_ = target;
      started_ = true;
    }
    for (int k = 0; k < 100; ++k) {
      actual_ += (target - actual_) * (DT / 100.0) / TAU;
    }
    auto state = std::make_shared<sensor_msgs::msg::JointState>();
    state->header.stamp = Stamp(time_);
    state->name = {"other_joint", joint};
    state->position = {0.0, Wrap(actual_)};
    state->velocity = {0.0, 0.0};
    state->effort = {0.0, -100.0 * (target - actual_)};
    // ファームウェアは、関節角 → モータへの指令の順で送る（同じ周期の組）。ブリッジが付ける時刻もその順。
    // ノードに届く順は決まらない（command_first_ で、指令が先に届く場合を試す）
    auto command = std::make_shared<sensor_msgs::msg::JointState>();
    command->header.stamp = Stamp(time_ + 0.0002);
    command->name = {"other_joint", joint};
    command->position = {0.0, Wrap(target)};
    if (send_commands_ && command_first_) {
      node_->MotorCommandCB(command);
    }
    node_->JointStateCB(state);
    if (send_commands_ && !command_first_) {
      node_->MotorCommandCB(command);
    }
    auto imu = std::make_shared<sensor_msgs::msg::Imu>();
    imu->header.stamp = Stamp(time_);
    const double half = (actual_ + imu_offset) * 0.5;
    imu->orientation.w = std::cos(half);
    imu->orientation.x = axis == 2 ? std::sin(half) : 0.0;
    imu->orientation.y = axis == 1 ? std::sin(half) : 0.0;
    imu->orientation.z = axis == 0 ? std::sin(half) : 0.0;
    node_->ImuCB(imu);
  }

  void RunToEnd(const std::string & joint, int axis, double imu_offset)
  {
    for (int i = 0; i < 100000 && node_->phase() != Phase::EXIT; ++i) {
      Step(joint, axis, imu_offset);
    }
    ASSERT_EQ(node_->phase(), Phase::EXIT);
  }

  double time_ = 1000.0;
  double actual_ = 0.0;
  bool started_ = false;
  bool send_commands_ = true;
  bool command_first_ = false;
};

TEST_F(SequenceMeasureTest, ReportsJointAndImuResponsePerStep)
{
  Make({
    Steps({"yaw_joint 0.8 1.0 1.0", "yaw_joint -0.8 1.0 1.0"}),
    rclcpp::Parameter("settle_time", 0.2),
    rclcpp::Parameter("repeat", 2),
    rclcpp::Parameter("imu_axis.yaw_joint", "yaw"),
  });
  ASSERT_TRUE(node_->ok());
  RunToEnd("yaw_joint", 0, 1.0);
  const auto & reports = node_->reports();
  ASSERT_EQ(reports.size(), 4u);
  for (size_t i = 0; i < reports.size(); ++i) {
    const SequencePlayer::StepReport & r = reports[i];
    EXPECT_EQ(r.step, static_cast<int>(i % 2)) << i;
    EXPECT_EQ(r.cycle, static_cast<int>(i / 2)) << i;
    EXPECT_EQ(r.channel, "yaw_joint") << i;
    EXPECT_FLOAT_EQ(r.delta, i % 2 == 0 ? 0.8f : -0.8f) << i;
    EXPECT_FLOAT_EQ(r.rate, 1.0f) << i;
    ASSERT_TRUE(r.joint.valid) << i;
    ASSERT_TRUE(r.joint.lag_valid) << i;
    // 遅れ 0.1 s × 1 rad/s。同じ周期の目標と関節角を比べる（1 周期前の目標と比べると 0.085 になる）
    EXPECT_NEAR(r.joint.lag, 0.095f, 0.005f) << i;
    EXPECT_NEAR(r.joint.final_value, i % 2 == 0 ? 0.8f : 0.0f, 2e-3f) << i;
    EXPECT_LE(r.joint.overshoot, 1e-3f) << i;
    EXPECT_TRUE(r.joint.settled) << i;
    EXPECT_NEAR(r.joint.settle_time, 0.23f, 0.04f) << i;
    EXPECT_EQ(r.joint.swings, 0) << i;
    EXPECT_NEAR(r.effort_max, 10.0f, 1.0f) << i;  // 100 × 遅れ 0.1 rad
    ASSERT_TRUE(r.has_imu) << i;
    ASSERT_TRUE(r.imu.valid) << i;
    EXPECT_FALSE(r.imu.lag_valid) << i;
    EXPECT_NEAR(r.imu.final_value, i % 2 == 0 ? 1.8f : 1.0f, 2e-3f) << i;  // 関節角 + 1.0
    EXPECT_NEAR(r.imu.settle_time, 0.23f, 0.04f) << i;
  }
}

// ±π をまたいで動かしても、同じ数字が出る
TEST_F(SequenceMeasureTest, MeasuresAcrossAngleWrap)
{
  Make({
    Steps({"yaw_joint 0.8 1.0 1.0"}),
    rclcpp::Parameter("settle_time", 0.2),
    rclcpp::Parameter("initial.yaw_joint", 2.8),
    rclcpp::Parameter("imu_axis.yaw_joint", "yaw"),
  });
  ASSERT_TRUE(node_->ok());
  RunToEnd("yaw_joint", 0, 0.2);
  ASSERT_EQ(node_->reports().size(), 1u);
  const SequencePlayer::StepReport & r = node_->reports()[0];
  ASSERT_TRUE(r.joint.lag_valid);
  EXPECT_NEAR(r.joint.lag, 0.1f, 0.01f);
  EXPECT_NEAR(r.joint.residual, 0.09f, 0.02f);
  EXPECT_LE(r.joint.overshoot, 1e-3f);
  EXPECT_EQ(r.joint.swings, 0);
  ASSERT_TRUE(r.has_imu);
  EXPECT_LE(r.imu.overshoot, 1e-3f);
  EXPECT_EQ(r.imu.swings, 0);
}

TEST_F(SequenceMeasureTest, MeasuresPitchWithImuPitchAxis)
{
  Make({
    Steps({"pitch_joint 0.3 1.0 1.0"}),
    rclcpp::Parameter("settle_time", 0.2),
    rclcpp::Parameter("initial.pitch_joint", -0.1),
    rclcpp::Parameter("imu_axis.pitch_joint", "pitch"),
  });
  ASSERT_TRUE(node_->ok());
  RunToEnd("pitch_joint", 1, 0.05);
  ASSERT_EQ(node_->reports().size(), 1u);
  const SequencePlayer::StepReport & r = node_->reports()[0];
  EXPECT_EQ(r.channel, "pitch_joint");
  EXPECT_NEAR(r.joint.final_value, 0.2f, 2e-3f);
  // 動かしている時間が 0.3 s（その間の標本は 0.29 s 分）でも、遅れを測る。追いつく途中なので、0.1 より小さい
  ASSERT_TRUE(r.joint.lag_valid);
  EXPECT_GT(r.joint.lag, 0.06f);
  EXPECT_LT(r.joint.lag, 0.1f);
  ASSERT_TRUE(r.has_imu);
  EXPECT_NEAR(r.imu.final_value, 0.25f, 2e-3f);
}

// 測らない設定の関節、IMU を指定していない関節
TEST_F(SequenceMeasureTest, MeasureAndImuAreOptional)
{
  Make({
    Steps({"yaw_joint 0.4 1.0 0.5"}),
    rclcpp::Parameter("settle_time", 0.0),
    rclcpp::Parameter("measure.yaw_joint", false),
  });
  ASSERT_TRUE(node_->ok());
  RunToEnd("yaw_joint", 0, 0.0);
  EXPECT_TRUE(node_->reports().empty());

  time_ = 2000.0;
  started_ = false;
  Make({Steps({"yaw_joint 0.4 1.0 0.5"}), rclcpp::Parameter("settle_time", 0.0)});
  ASSERT_TRUE(node_->ok());
  RunToEnd("yaw_joint", 0, 0.0);
  ASSERT_EQ(node_->reports().size(), 1u);
  EXPECT_TRUE(node_->reports()[0].joint.valid);
  EXPECT_FALSE(node_->reports()[0].has_imu);
}

// 同じ周期の motor_commands が joint_states より先に届いても、同じ組で遅れを測る
TEST_F(SequenceMeasureTest, PairsCommandThatArrivesFirst)
{
  command_first_ = true;
  Make({Steps({"yaw_joint 0.8 1.0 1.0"}), rclcpp::Parameter("settle_time", 0.2)});
  ASSERT_TRUE(node_->ok());
  RunToEnd("yaw_joint", 0, 0.0);
  ASSERT_EQ(node_->reports().size(), 1u);
  const SequencePlayer::StepReport & r = node_->reports()[0];
  ASSERT_TRUE(r.joint.lag_valid);
  EXPECT_NEAR(r.joint.lag, 0.095f, 0.005f);
}

// motor_commands が来ない関節でも、行き過ぎと収まりは測る（遅れは出ない）
TEST_F(SequenceMeasureTest, MeasuresWithoutMotorCommands)
{
  send_commands_ = false;
  Make({Steps({"yaw_joint 0.8 1.0 1.0"}), rclcpp::Parameter("settle_time", 0.2)});
  ASSERT_TRUE(node_->ok());
  RunToEnd("yaw_joint", 0, 0.0);
  ASSERT_EQ(node_->reports().size(), 1u);
  const SequencePlayer::StepReport & r = node_->reports()[0];
  ASSERT_TRUE(r.joint.valid);
  EXPECT_FALSE(r.joint.lag_valid);
  EXPECT_NEAR(r.joint.final_value, 0.8f, 2e-3f);
  EXPECT_NEAR(r.joint.settle_time, 0.23f, 0.04f);
}

// 待つだけの step（動かす量 0）は、結果に入れない
TEST_F(SequenceMeasureTest, WaitStepsAreNotReported)
{
  Make({
    Steps({"yaw_joint 0 0 0.5", "yaw_joint 0.4 1.0 0.5", "yaw_joint 0 0 0.5"}),
    rclcpp::Parameter("settle_time", 0.0),
  });
  ASSERT_TRUE(node_->ok());
  RunToEnd("yaw_joint", 0, 0.0);
  ASSERT_EQ(node_->reports().size(), 1u);
  EXPECT_EQ(node_->reports()[0].step, 1);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
