#ifndef RABBITS_INTERFACE__SEQUENCE_NODE_HPP_
#define RABBITS_INTERFACE__SEQUENCE_NODE_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <rabbits_msgs/msg/reference_command.hpp>

#include <rabcl/controller/motion_sequence.hpp>
#include <rabcl/utils/response_meter.hpp>

#include "rabbits_interface/sequence.hpp"

// 決まった指令の並びを reference_command に流し、関節の応答を測る。モータ単体の試験とゲインの調整用。
// 並びの 1 step = 1 つのチャンネル（関節の位置、車体の速度、車高と傾き）を、ある量だけ、ある速さで動かして、ある時間止める。
// 並び、始めの値、関節ごとの kp / kd、モードの値は、パラメータ（config/sequence/<名前>.yaml）で与える。
// モードを途中で変える step と、送信を止める step（指令の途絶を試す）も置ける。
// 進み方: 待つ（ほかに指令を出しているノードがあれば、始めずに終わる）→ 始めの値を送る → 並びを流す →
//   終わりの指令（車体の速度 0、kp / kd 0、modes_on_exit）を送る → 終わる。
//   始めたあとで、ほかのノードが指令を出し始めたら、終わりの指令を送って止まる。
// 測るのは、関節の位置を動かす step だけ（待つだけの step は測らない）。目標は motor_commands、実際の値は joint_states、
// IMU は imu/data から取る。目標と関節角は、ファームウェアの同じ周期のものを組にする
class SequencePlayer : public rclcpp::Node
{
public:
  enum class Phase {WAIT, SETTLE, RUN, EXIT, DONE};

  // 1 step の結果（関節の位置を動かした step だけ）
  struct StepReport
  {
    int step;             // 並びの中の番号（0 始まり）
    int cycle;            // 何周目か（0 始まり）
    std::string channel;
    float delta;
    float rate;
    rabcl::ResponseResult joint;  // 目標（motor_commands）に対する関節角（joint_states）
    float effort_max;             // その step の間の、effort（joint_states）の絶対値の最大
    bool has_imu;                 // imu_axis を指定した関節で、IMU でも測った
    rabcl::ResponseResult imu;    // IMU の向き（目標は無いので、遅れは出ない）
  };

  static constexpr double DISCOVERY_WAIT_S = 0.5;  // 始める前に、ほかのノードが見つかるのを待つ時間
  static constexpr double EXIT_TIME_S = 0.3;       // 終わりの指令を送り続ける時間

  explicit SequencePlayer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  void MotorCommandCB(const sensor_msgs::msg::JointState::SharedPtr msg);
  void JointStateCB(const sensor_msgs::msg::JointState::SharedPtr msg);
  void ImuCB(const sensor_msgs::msg::Imu::SharedPtr msg);
  void TimerCB();
  // dt [s] だけ進めて、指令を出す（TimerCB が、前回からの時間で呼ぶ）
  void Tick(double dt);
  // 止める（Ctrl-C）。終わりの指令を送ってから終わる
  void RequestStop();

  // パラメータが正しく、ほかに指令を出しているノードが無かった（false なら、指令を出さずに終わっている）
  bool ok() const {return ok_;}
  bool done() const {return phase_ == Phase::DONE;}
  Phase phase() const {return phase_;}
  const rabbits_msgs::msg::ReferenceCommand & command() const {return cmd_;}  // 最後に出した指令
  size_t published() const {return published_;}  // 出した指令の数
  const std::vector<StepReport> & reports() const {return reports_;}

private:
  struct JointConfig
  {
    double kp = 0.0;
    double kd = 0.0;
    bool measure = false;
    int imu_axis = -1;  // 0 yaw / 1 pitch / 2 roll。-1 = IMU では測らない
  };

  // 関節角の標本。同じ周期の目標（motor_commands）が届くのを待つ間、持っておく
  struct JointSample
  {
    bool valid = false;
    int joint = -1;
    double t = 0.0;       // joint_states の時刻 [s]
    double raw = 0.0;     // 受けた関節角
    double actual = 0.0;  // ±π をつないだ関節角
    bool moving = false;
  };

  // 数のパラメータ（整数で書かれていても受ける）。型が違えば例外
  double DeclareNumber(const std::string & name, double default_value);
  // 数の並びのパラメータ（整数で書かれていても受ける）。無ければ空
  std::vector<double> DeclareNumbers(const std::string & name);
  // モードの値（0〜255）のパラメータ。無ければ default_value
  uint8_t DeclareModeValue(const std::string & name, uint8_t default_value);
  // パラメータを読んで、並びを用意する。おかしければ例外
  void Configure();
  void Fail(const std::string & reason);
  void EnterPhase(Phase phase);
  bool OtherPublisherExists() const;
  // ほかのノードが指令を出していたら、終わりの指令を送って止める。止めたら true
  bool StopIfOtherPublisher();
  void Publish(bool exiting);
  void BeginStep();
  // from 番から count step 分の動作（モードの変更）を、順に行う
  void ApplyActions(int from, int count);
  // いまの step が、送信を止める step か
  bool Silent() const;
  // step を閉じる。report が true なら、測った結果を残して表示する
  void EndStep(bool report);
  void PrintSummary() const;
  // いまの step が、測る関節を動かす step なら、その関節の番号。違えば −1
  int ActiveJoint() const;
  // 標本を測定に足す。target は受けた目標（無ければ NaN）。関節角にいちばん近い向きの差でつなぐ
  void AddJointSample(const JointSample & sample, double target);
  // 目標を待っている標本があれば、目標なしで足す
  void FlushPending();

  rclcpp::Publisher<rabbits_msgs::msg::ReferenceCommand>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr motor_command_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::chrono::steady_clock::time_point last_tick_;
  bool has_last_tick_ = false;

  std::vector<std::string> joints_;
  std::vector<std::string> channels_;
  std::vector<JointConfig> joint_configs_;
  std::vector<std::string> mode_names_;
  std::vector<uint8_t> modes_;  // いまの値（モードを変える step で変わる）
  std::vector<uint8_t> modes_on_exit_;
  std::vector<double> initial_;
  std::vector<rabcl::MotionStep> steps_;
  std::vector<rabbits_interface::StepAction> actions_;  // steps_ と同じ並び
  int repeat_ = 1;
  double settle_time_ = 1.0;

  bool ok_ = true;
  Phase phase_ = Phase::WAIT;
  double phase_time_ = 0.0;
  std::unique_ptr<rabcl::MotionSequence> sequence_;
  std::vector<double> values_;  // チャンネルのいまの値
  rabbits_msgs::msg::ReferenceCommand cmd_;
  size_t published_ = 0;

  // 測定
  int step_started_ = 0;  // BeginStep した step の通し番号（sequence_->started()）
  int step_index_ = 0;
  int step_cycle_ = 0;
  bool step_open_ = false;
  rabcl::ResponseMeter joint_meter_;
  rabcl::ResponseMeter imu_meter_;
  float effort_max_ = 0.0f;
  // 関節ごとの、最後に受けた目標（motor_commands）とその時刻。fresh = まだどの標本とも組にしていない
  std::vector<double> targets_;
  std::vector<double> target_stamps_;
  std::vector<bool> target_fresh_;
  JointSample pending_;  // 目標を待っている標本
  std::vector<rabbits_interface::AngleUnwrap> actual_unwrap_;
  rabbits_interface::AngleUnwrap imu_unwrap_[3];  // yaw / pitch / roll
  std::vector<StepReport> reports_;
};

#endif  // RABBITS_INTERFACE__SEQUENCE_NODE_HPP_
