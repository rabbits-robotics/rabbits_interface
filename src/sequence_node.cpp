#include "rabbits_interface/sequence_node.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <functional>
#include <limits>
#include <stdexcept>

#include "rabbits_interface/reference_builder.hpp"

using rabbits_interface::CHANNEL_BODY_HEIGHT;
using rabbits_interface::ChannelLimit;
using rabbits_interface::FIXED_CHANNEL_COUNT;
using rabbits_interface::StepAction;

namespace
{

// 幅 ±0.01、遅れを測るのは 0.25 s 以上動かした step、最後の値は止めている間の終わりの 0.2 s の平均
constexpr rabcl::ResponseMeterConfig METER_CONFIG = {0.01f, 0.25f, 0.2f};
// 同じ周期（10 ms）の関節角と目標とみなす、時刻の差の上限。ファームウェアは関節角 → 目標の順で続けて送る
constexpr double PAIR_WINDOW_S = 0.005;
constexpr double DEFAULT_BODY_HEIGHT = 0.75;
constexpr double MAX_DT_S = rabbits_interface::MIN_ACTION_TIME_S;  // タイマーが遅れたときに、1 回で進める時間の上限
constexpr const char * IMU_AXES[3] = {"yaw", "pitch", "roll"};
const double NaN = std::numeric_limits<double>::quiet_NaN();

rcl_interfaces::msg::ParameterDescriptor AnyType()
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.dynamic_typing = true;
  return descriptor;
}

double StampSeconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

// 目標の時刻が、関節角の時刻のすぐあと（同じ周期）か
bool SamePeriod(double joint_stamp, double command_stamp)
{
  const double diff = command_stamp - joint_stamp;
  return diff >= 0.0 && diff <= PAIR_WINDOW_S;
}

// 1 step の結果を 1 行にする。with_lag が false なら、遅れと残りは出さない（IMU）
std::string FormatResult(const rabcl::ResponseResult & r, float rate, bool with_lag)
{
  char buffer[256];
  std::string text;
  if (with_lag) {
    if (r.lag_valid) {
      std::snprintf(
        buffer, sizeof(buffer), "lag %.3f (%.3f s) ", r.lag, rate > 0.0f ? r.lag / rate : 0.0f);
      text += buffer;
    } else {
      text += "lag - ";
    }
  }
  if (!r.valid) {
    return text + "no samples while holding";
  }
  std::snprintf(
    buffer, sizeof(buffer), "residual %.3f overshoot %.3f @ %.2f s ", r.residual, r.overshoot,
    r.overshoot_time);
  text += buffer;
  if (r.settled) {
    std::snprintf(buffer, sizeof(buffer), "settle %.2f s ", r.settle_time);
    text += buffer;
  } else {
    text += "settle - (not settled) ";
  }
  std::snprintf(buffer, sizeof(buffer), "swings %d", r.swings);
  return text + buffer;
}

}  // namespace

SequencePlayer::SequencePlayer(const rclcpp::NodeOptions & options)
: Node("sequence_node", options), joint_meter_(METER_CONFIG), imu_meter_(METER_CONFIG)
{
  try {
    Configure();
  } catch (const std::exception & e) {
    Fail(e.what());
    return;
  }
  cmd_pub_ = this->create_publisher<rabbits_msgs::msg::ReferenceCommand>("reference_command", 10);
  motor_command_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "motor_commands", 10,
    std::bind(&SequencePlayer::MotorCommandCB, this, std::placeholders::_1));
  joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "joint_states", 10,
    std::bind(&SequencePlayer::JointStateCB, this, std::placeholders::_1));
  imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
    "imu/data", 10,
    std::bind(&SequencePlayer::ImuCB, this, std::placeholders::_1));
  using namespace std::chrono_literals;
  timer_ = this->create_wall_timer(10ms, std::bind(&SequencePlayer::TimerCB, this));
}

double SequencePlayer::DeclareNumber(const std::string & name, double default_value)
{
  const rclcpp::ParameterValue value =
    this->declare_parameter(name, rclcpp::ParameterValue(default_value), AnyType());
  double number = 0.0;
  if (value.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
    number = value.get<double>();
  } else if (value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
    number = static_cast<double>(value.get<int64_t>());
  } else {
    throw std::runtime_error(name + " must be a number");
  }
  if (!std::isfinite(number)) {
    throw std::runtime_error(name + " must be finite");
  }
  return number;
}

std::vector<double> SequencePlayer::DeclareNumbers(const std::string & name)
{
  const rclcpp::ParameterValue value =
    this->declare_parameter(name, rclcpp::ParameterValue(), AnyType());
  std::vector<double> numbers;
  if (value.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
    numbers = value.get<std::vector<double>>();
  } else if (value.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
    for (int64_t v : value.get<std::vector<int64_t>>()) {
      numbers.push_back(static_cast<double>(v));
    }
  } else if (value.get_type() != rclcpp::ParameterType::PARAMETER_NOT_SET) {
    throw std::runtime_error(name + " must be a list of numbers");
  }
  for (double v : numbers) {
    if (!std::isfinite(v)) {
      throw std::runtime_error(name + " must be finite");
    }
  }
  return numbers;
}

uint8_t SequencePlayer::DeclareModeValue(const std::string & name, uint8_t default_value)
{
  const rclcpp::ParameterValue value =
    this->declare_parameter(name, rclcpp::ParameterValue(), AnyType());
  if (value.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
    return default_value;
  }
  if (value.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
    throw std::runtime_error(name + " must be an integer");
  }
  const int64_t number = value.get<int64_t>();
  if (number < 0 || number > 255) {
    throw std::runtime_error(name + " must be 0 to 255");
  }
  return static_cast<uint8_t>(number);
}

void SequencePlayer::Configure()
{
  joints_ = this->declare_parameter(
    "joints",
    std::vector<std::string>{rabbits_interface::YAW_JOINT, rabbits_interface::PITCH_JOINT});
  channels_ = rabbits_interface::ChannelNames(joints_);
  for (size_t i = 0; i < channels_.size(); ++i) {
    if (std::count(channels_.begin(), channels_.end(), channels_[i]) != 1) {
      throw std::runtime_error("joints: '" + channels_[i] + "' is used twice");
    }
  }
  const size_t joint_count = joints_.size();

  // モード。終わりの値は、指定が無ければ 0（安定化だけは、流している間の値のまま）
  mode_names_ = this->declare_parameter(
    "mode_names",
    std::vector<std::string>{rabbits_interface::MODE_LOAD, rabbits_interface::MODE_FIRE,
      rabbits_interface::MODE_SPEED, rabbits_interface::MODE_CHASSIS,
      rabbits_interface::MODE_STABILIZE});
  for (const std::string & name : mode_names_) {
    const bool stabilize = name == rabbits_interface::MODE_STABILIZE;
    const uint8_t value = DeclareModeValue("modes." + name, stabilize ? 1 : 0);
    modes_.push_back(value);
    modes_on_exit_.push_back(DeclareModeValue("modes_on_exit." + name, stabilize ? value : 0));
  }

  // 並び
  const std::vector<std::string> lines =
    this->declare_parameter("steps", std::vector<std::string>{});
  if (lines.empty()) {
    throw std::runtime_error("steps is empty");
  }
  std::vector<bool> in_steps(channels_.size(), false);
  for (const std::string & line : lines) {
    rabcl::MotionStep step = {};
    std::string error;
    StepAction action;
    if (!rabbits_interface::ParseSequenceStep(
        line, channels_, mode_names_, step, action, error))
    {
      throw std::runtime_error(error);
    }
    steps_.push_back(step);
    actions_.push_back(action);
    in_steps[step.channel] = in_steps[step.channel] || action.kind == StepAction::Kind::MOVE;
  }
  repeat_ = static_cast<int>(this->declare_parameter<int64_t>("repeat", 1));
  settle_time_ = DeclareNumber("settle_time", 1.0);
  if (settle_time_ < 0.0) {
    throw std::runtime_error("settle_time must not be negative");
  }

  // チャンネルごと: 始めの値と範囲
  std::vector<ChannelLimit> limits(channels_.size());
  for (size_t c = 0; c < channels_.size(); ++c) {
    const std::string & name = channels_[c];
    initial_.push_back(
      DeclareNumber("initial." + name, name == CHANNEL_BODY_HEIGHT ? DEFAULT_BODY_HEIGHT : 0.0));
    const std::vector<double> limit = DeclareNumbers("limit." + name);
    if (limit.size() == 2) {
      limits[c] = ChannelLimit{true, limit[0], limit[1]};
    } else if (!limit.empty()) {
      throw std::runtime_error("limit." + name + " must be [lower, upper]");
    }
  }
  std::string error;
  if (!rabbits_interface::CheckLimits(steps_, repeat_, initial_, limits, channels_, error)) {
    throw std::runtime_error(error);
  }

  // 関節ごと: kp / kd、測るか、IMU のどの軸で測るか
  for (size_t j = 0; j < joint_count; ++j) {
    const std::string & name = joints_[j];
    JointConfig config;
    config.kp = DeclareNumber("gains." + name + ".kp", 0.0);
    config.kd = DeclareNumber("gains." + name + ".kd", 0.0);
    if (config.kp < 0.0 || config.kd < 0.0) {
      throw std::runtime_error("gains." + name + " must not be negative");
    }
    config.measure = this->declare_parameter("measure." + name, static_cast<bool>(in_steps[j]));
    const std::string axis = this->declare_parameter("imu_axis." + name, std::string());
    if (!axis.empty()) {
      const auto it = std::find(std::begin(IMU_AXES), std::end(IMU_AXES), axis);
      if (it == std::end(IMU_AXES)) {
        throw std::runtime_error("imu_axis." + name + " must be yaw, pitch or roll");
      }
      config.imu_axis = static_cast<int>(it - std::begin(IMU_AXES));
    }
    joint_configs_.push_back(config);
  }

  values_ = initial_;
  sequence_ = std::make_unique<rabcl::MotionSequence>(
    steps_, static_cast<int>(channels_.size()), repeat_);
  targets_.assign(joint_count, 0.0);
  target_stamps_.assign(joint_count, 0.0);
  target_fresh_.assign(joint_count, false);
  actual_unwrap_.assign(joint_count, rabbits_interface::AngleUnwrap());

  cmd_.joint_name = joints_;
  cmd_.joint_position.assign(joint_count, 0.0f);
  cmd_.joint_velocity.assign(joint_count, 0.0f);
  cmd_.joint_effort.assign(joint_count, 0.0f);
  cmd_.joint_kp.assign(joint_count, 0.0f);
  cmd_.joint_kd.assign(joint_count, 0.0f);
  cmd_.mode_name = mode_names_;
  cmd_.mode_value = modes_;
}

void SequencePlayer::Fail(const std::string & reason)
{
  RCLCPP_ERROR(this->get_logger(), "not started: %s", reason.c_str());
  ok_ = false;
  phase_ = Phase::DONE;
}

void SequencePlayer::EnterPhase(Phase phase)
{
  phase_ = phase;
  phase_time_ = 0.0;
}

bool SequencePlayer::OtherPublisherExists() const
{
  return this->count_publishers(cmd_pub_->get_topic_name()) > 1;
}

bool SequencePlayer::StopIfOtherPublisher()
{
  if (!OtherPublisherExists()) {
    return false;
  }
  RCLCPP_ERROR(this->get_logger(), "another node started publishing reference_command");
  ok_ = false;
  RequestStop();
  Publish(true);
  return true;
}

void SequencePlayer::Publish(bool exiting)
{
  const size_t joint_count = joints_.size();
  if (exiting) {
    // 車体の速度は 0 に戻す。関節の位置、車高、傾きは、最後の値のまま
    for (size_t i = 0; i < 3; ++i) {
      values_[joint_count + i] = 0.0;
    }
  }
  rabbits_interface::WriteChannels(values_, joint_count, cmd_);
  for (size_t j = 0; j < joint_count; ++j) {
    cmd_.joint_kp[j] = exiting ? 0.0f : static_cast<float>(joint_configs_[j].kp);
    cmd_.joint_kd[j] = exiting ? 0.0f : static_cast<float>(joint_configs_[j].kd);
  }
  cmd_.mode_value = exiting ? modes_on_exit_ : modes_;
  cmd_.header.stamp = this->get_clock()->now();
  cmd_pub_->publish(cmd_);
  ++published_;
}

void SequencePlayer::TimerCB()
{
  const auto now = std::chrono::steady_clock::now();
  const double dt = has_last_tick_ ?
    std::clamp(std::chrono::duration<double>(now - last_tick_).count(), 0.0, MAX_DT_S) : 0.0;
  last_tick_ = now;
  has_last_tick_ = true;
  Tick(dt);
}

void SequencePlayer::Tick(double dt)
{
  if (phase_ == Phase::DONE) {
    return;
  }
  phase_time_ += std::isfinite(dt) && dt > 0.0 ? dt : 0.0;
  switch (phase_) {
    case Phase::WAIT:
      // 指令は出さずに、ほかに出しているノードが見つかるのを待つ
      if (OtherPublisherExists()) {
        Fail("another node is publishing reference_command (stop the operator node first)");
      } else if (phase_time_ >= DISCOVERY_WAIT_S) {
        RCLCPP_INFO(this->get_logger(), "sending initial values for %.1f s", settle_time_);
        EnterPhase(Phase::SETTLE);
      }
      break;
    case Phase::SETTLE:
      if (StopIfOtherPublisher()) {
        break;
      }
      Publish(false);
      if (phase_time_ >= settle_time_) {
        RCLCPP_INFO(
          this->get_logger(), "playing %zu steps, repeat %d%s", steps_.size(), repeat_,
          repeat_ <= 0 ? " (until stopped)" : "");
        EnterPhase(Phase::RUN);
        ApplyActions(sequence_->step(), 1);
        BeginStep();
      }
      break;
    case Phase::RUN:
      if (StopIfOtherPublisher()) {
        break;
      }
      sequence_->Update(static_cast<float>(dt));
      if (sequence_->finished() || sequence_->started() != step_started_) {
        EndStep(true);
        // 1 回で 2 step 以上進んでも、間の step の動作を抜かさない
        ApplyActions(step_index_ + 1, sequence_->started() - step_started_);
        if (!sequence_->finished()) {
          BeginStep();
        }
      }
      for (size_t c = 0; c < channels_.size(); ++c) {
        values_[c] = initial_[c] + sequence_->offset(static_cast<int>(c));
      }
      if (sequence_->finished()) {
        PrintSummary();
        EnterPhase(Phase::EXIT);
        Publish(true);
      } else if (!Silent()) {
        Publish(false);
      }
      break;
    case Phase::EXIT:
      Publish(true);
      if (phase_time_ >= EXIT_TIME_S) {
        EnterPhase(Phase::DONE);
      }
      break;
    case Phase::DONE:
      break;
  }
}

void SequencePlayer::RequestStop()
{
  if (phase_ == Phase::WAIT) {
    EnterPhase(Phase::DONE);
  } else if (phase_ == Phase::SETTLE) {
    EnterPhase(Phase::EXIT);
  } else if (phase_ == Phase::RUN) {
    EndStep(false);  // 途中で止めた step は、結果に入れない
    PrintSummary();
    EnterPhase(Phase::EXIT);
  }
}

void SequencePlayer::BeginStep()
{
  step_started_ = sequence_->started();
  step_index_ = sequence_->step();
  step_cycle_ = sequence_->cycle();
  step_open_ = true;
  pending_.valid = false;  // 前の step の標本は、この step に入れない
  const float direction = steps_[step_index_].delta < 0.0f ? -1.0f : 1.0f;
  joint_meter_.Begin(direction);
  imu_meter_.Begin(direction);
  effort_max_ = 0.0f;
}

void SequencePlayer::ApplyActions(int from, int count)
{
  const int n = static_cast<int>(actions_.size());
  // 1 周より多く進んだら、最後の 1 周だけでよい（モードの値は、最後に変えた値で決まる）
  const int skip = std::max(count - n, 0);
  for (int i = 0; i < count - skip; ++i) {
    const StepAction & action = actions_[(from % n + skip % n + i) % n];
    if (action.kind == StepAction::Kind::MODE) {
      modes_[action.mode] = action.value;
      RCLCPP_INFO(
        this->get_logger(), "mode %s = %d", mode_names_[action.mode].c_str(), action.value);
    } else if (action.kind == StepAction::Kind::SILENCE) {
      RCLCPP_INFO(this->get_logger(), "silence");
    }
  }
}

bool SequencePlayer::Silent() const
{
  return actions_[sequence_->step()].kind == StepAction::Kind::SILENCE;
}

int SequencePlayer::ActiveJoint() const
{
  if (phase_ != Phase::RUN || !step_open_) {
    return -1;
  }
  const rabcl::MotionStep & step = steps_[step_index_];
  // 待つだけの step（動かす量 0）は測らない
  if (step.delta == 0.0f || step.channel >= static_cast<int>(joints_.size()) ||
    !joint_configs_[step.channel].measure)
  {
    return -1;
  }
  return step.channel;
}

void SequencePlayer::AddJointSample(const JointSample & sample, double target)
{
  const double unwrapped = std::isfinite(target) ?
    sample.actual + std::remainder(target - sample.raw, 2.0 * M_PI) : NaN;
  joint_meter_.Add(
    sample.t, static_cast<float>(unwrapped), static_cast<float>(sample.actual), sample.moving);
}

void SequencePlayer::FlushPending()
{
  if (pending_.valid) {
    AddJointSample(pending_, NaN);
    pending_.valid = false;
  }
}

void SequencePlayer::EndStep(bool report)
{
  if (!step_open_) {
    return;
  }
  const int joint = ActiveJoint();
  FlushPending();
  step_open_ = false;
  if (!report || joint < 0) {
    return;
  }
  const rabcl::MotionStep & step = steps_[step_index_];
  StepReport r = {};
  r.step = step_index_;
  r.cycle = step_cycle_;
  r.channel = channels_[step.channel];
  r.delta = step.delta;
  r.rate = step.rate;
  r.joint = joint_meter_.Result();
  r.effort_max = effort_max_;
  r.imu = imu_meter_.Result();
  r.has_imu = joint_configs_[joint].imu_axis >= 0 && r.imu.valid;
  if (!r.joint.valid && !r.joint.lag_valid) {
    RCLCPP_WARN(
      this->get_logger(), "step %d cycle %d %s: no joint_states received", r.step, r.cycle,
      r.channel.c_str());
    return;
  }
  std::string line = FormatResult(r.joint, r.rate, true);
  if (r.has_imu) {
    line += " | imu " + FormatResult(r.imu, r.rate, false);
  }
  RCLCPP_INFO(
    this->get_logger(), "step %d cycle %d %s %+.3f @ %.3f | %s | effort max %.2f", r.step,
    r.cycle, r.channel.c_str(), r.delta, r.rate, line.c_str(), r.effort_max);
  reports_.push_back(r);
}

// 並びの中の番号が同じ step をまとめて、中央値と最大を出す
void SequencePlayer::PrintSummary() const
{
  if (reports_.empty()) {
    return;
  }
  RCLCPP_INFO(this->get_logger(), "summary: median / max over the cycles (n = cycles measured)");
  for (size_t index = 0; index < steps_.size(); ++index) {
    std::vector<double> lag, residual, overshoot, settle, imu_overshoot;
    int count = 0;
    int unsettled = 0;
    std::string channel;
    float delta = 0.0f;
    float rate = 0.0f;
    for (const StepReport & r : reports_) {
      if (r.step != static_cast<int>(index)) {
        continue;
      }
      ++count;
      channel = r.channel;
      delta = r.delta;
      rate = r.rate;
      if (r.joint.lag_valid) {
        lag.push_back(r.joint.lag);
      }
      if (r.joint.valid) {
        residual.push_back(r.joint.residual);
        overshoot.push_back(r.joint.overshoot);
        if (r.joint.settled) {
          settle.push_back(r.joint.settle_time);
        } else {
          ++unsettled;
        }
      }
      if (r.has_imu) {
        imu_overshoot.push_back(r.imu.overshoot);
      }
    }
    if (count == 0) {
      continue;
    }
    const auto pair = [](const std::vector<double> & values) {
        char buffer[48];
        if (values.empty()) {
          return std::string("-");
        }
        std::snprintf(
          buffer, sizeof(buffer), "%.3f / %.3f", rabbits_interface::Median(values),
          *std::max_element(values.begin(), values.end()));
        return std::string(buffer);
      };
    RCLCPP_INFO(
      this->get_logger(),
      "step %zu %s %+.3f @ %.3f (n = %d) | lag %s | residual %s | overshoot %s | settle %s s"
      " (not settled %d) | imu overshoot %s",
      index, channel.c_str(), delta, rate, count, pair(lag).c_str(), pair(residual).c_str(),
      pair(overshoot).c_str(), pair(settle).c_str(), unsettled, pair(imu_overshoot).c_str());
  }
}

// 目標と関節角は、同じ周期のものを組にする。ファームウェアは 1 周期に 関節角 → 目標 の順で送り、ブリッジは
// 受けた順に時刻を付ける。2 つのトピックのどちらが先にここへ届くかは決まらないので、時刻で組を決める:
// 関節角のすぐあとの時刻の目標が、その周期の目標
void SequencePlayer::MotorCommandCB(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  const double t = StampSeconds(msg->header.stamp);
  for (size_t j = 0; j < joints_.size(); ++j) {
    const int i = rabbits_interface::IndexOf(msg->name, joints_[j]);
    if (i < 0 || static_cast<size_t>(i) >= msg->position.size() ||
      !std::isfinite(msg->position[i]))
    {
      continue;
    }
    if (pending_.valid && pending_.joint == static_cast<int>(j) && SamePeriod(pending_.t, t)) {
      AddJointSample(pending_, msg->position[i]);
      pending_.valid = false;
      target_fresh_[j] = false;
    } else {
      targets_[j] = msg->position[i];
      target_stamps_[j] = t;
      target_fresh_[j] = true;
    }
  }
}

void SequencePlayer::JointStateCB(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  const int active = ActiveJoint();
  for (size_t j = 0; j < joints_.size(); ++j) {
    const int i = rabbits_interface::IndexOf(msg->name, joints_[j]);
    if (i < 0 || static_cast<size_t>(i) >= msg->position.size() ||
      !std::isfinite(msg->position[i]))
    {
      continue;
    }
    // 角度は、測っていない間もつないでおく（step をまたいで、±π で跳ばない）
    const double raw = msg->position[i];
    const double actual = actual_unwrap_[j].Update(raw);
    if (static_cast<int>(j) != active) {
      continue;
    }
    // 前の標本に目標が届かなかったら、目標なしで足す
    FlushPending();
    JointSample sample;
    sample.valid = true;
    sample.joint = active;
    sample.t = StampSeconds(msg->header.stamp);
    sample.raw = raw;
    sample.actual = actual;
    sample.moving = sequence_->moving();
    if (target_fresh_[j] && SamePeriod(sample.t, target_stamps_[j])) {
      // 同じ周期の目標が、先に届いていた
      AddJointSample(sample, targets_[j]);
      target_fresh_[j] = false;
    } else {
      pending_ = sample;
    }
    if (static_cast<size_t>(i) < msg->effort.size() && std::isfinite(msg->effort[i])) {
      effort_max_ = std::max(effort_max_, static_cast<float>(std::fabs(msg->effort[i])));
    }
  }
}

void SequencePlayer::ImuCB(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  const rabbits_interface::Euler euler = rabbits_interface::EulerFromQuaternion(
    msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w);
  const double raw[3] = {euler.yaw, euler.pitch, euler.roll};
  double angle[3];
  for (int a = 0; a < 3; ++a) {
    if (!std::isfinite(raw[a])) {
      return;
    }
    angle[a] = imu_unwrap_[a].Update(raw[a]);
  }
  const int active = ActiveJoint();
  if (active < 0 || joint_configs_[active].imu_axis < 0) {
    return;
  }
  imu_meter_.Add(
    StampSeconds(msg->header.stamp), std::numeric_limits<float>::quiet_NaN(),
    static_cast<float>(angle[joint_configs_[active].imu_axis]), sequence_->moving());
}

#ifndef RABBITS_INTERFACE_EXCLUDE_MAIN
namespace
{
std::atomic<bool> g_stop_requested{false};

void OnSignal(int)
{
  g_stop_requested = true;
}
}  // namespace

int main(int argc, char ** argv)
{
  // Ctrl-C でも、終わりの指令（車体の速度 0、kp / kd 0、modes_on_exit）を送ってから終わるために、
  // シグナルは自分で受ける（rclcpp に任せると、受けた時点で配信できなくなる）
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, OnSignal);
  std::signal(SIGTERM, OnSignal);
  int code = 0;
  try {
    auto node = std::make_shared<SequencePlayer>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !node->done()) {
      if (g_stop_requested.exchange(false)) {
        node->RequestStop();
      }
      executor.spin_once(std::chrono::milliseconds(10));
    }
    code = node->ok() ? 0 : 1;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("sequence_node"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
#endif
