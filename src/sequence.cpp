#include "rabbits_interface/sequence.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

namespace rabbits_interface
{

namespace
{

// 文字列の全体が 1 つの有限な数なら、value に入れて true
bool ParseNumber(const std::string & text, double & value)
{
  try {
    size_t used = 0;
    value = std::stod(text, &used);
    return used == text.size() && std::isfinite(value);
  } catch (const std::exception &) {
    return false;
  }
}

std::string Describe(const std::string & line, const std::string & reason)
{
  return "step '" + line + "': " + reason;
}

std::vector<std::string> Split(const std::string & line)
{
  std::istringstream stream(line);
  std::vector<std::string> tokens;
  std::string token;
  while (stream >> token) {
    tokens.push_back(token);
  }
  return tokens;
}

constexpr const char * MODE_PREFIX = "mode:";
constexpr const char * SILENCE = "silence";

// モードを変える step と、送信を止める step の時間を読んで、待つだけの step にする
bool ParseActionTime(
  const std::string & line, const std::string & text, rabcl::MotionStep & step,
  std::string & error)
{
  double time = 0.0;
  if (!ParseNumber(text, time) || time < MIN_ACTION_TIME_S) {
    error = Describe(line, "time must be a number, at least 0.05 s");
    return false;
  }
  step = rabcl::MotionStep{0, 0.0f, 0.0f, static_cast<float>(time)};
  return true;
}

}  // namespace

std::vector<std::string> ChannelNames(const std::vector<std::string> & joints)
{
  std::vector<std::string> names = joints;
  names.insert(
    names.end(), {CHANNEL_CHASSIS_X, CHANNEL_CHASSIS_Y, CHANNEL_CHASSIS_WZ,
      CHANNEL_BODY_HEIGHT, CHANNEL_BODY_ROLL, CHANNEL_BODY_PITCH});
  return names;
}

bool ParseStep(
  const std::string & line, const std::vector<std::string> & channels,
  rabcl::MotionStep & step, std::string & error)
{
  const std::vector<std::string> tokens = Split(line);
  if (tokens.size() != 4) {
    error = Describe(line, "expected '<channel> <delta> <rate> <hold>'");
    return false;
  }
  const auto it = std::find(channels.begin(), channels.end(), tokens[0]);
  if (it == channels.end()) {
    error = Describe(line, "unknown channel '" + tokens[0] + "'");
    return false;
  }
  double delta = 0.0;
  double rate = 0.0;
  double hold = 0.0;
  if (!ParseNumber(tokens[1], delta) || !ParseNumber(tokens[2], rate) ||
    !ParseNumber(tokens[3], hold))
  {
    error = Describe(line, "delta, rate and hold must be finite numbers");
    return false;
  }
  rabcl::MotionStep parsed = {};
  parsed.channel = static_cast<int>(it - channels.begin());
  parsed.delta = static_cast<float>(delta);
  parsed.rate = static_cast<float>(rate);
  parsed.hold = static_cast<float>(hold);
  if (!rabcl::MotionSequence::Valid(parsed, static_cast<int>(channels.size()))) {
    error = Describe(line, "needs rate > 0 to move, hold >= 0, and at least 1 ms in total");
    return false;
  }
  step = parsed;
  return true;
}

bool ParseSequenceStep(
  const std::string & line, const std::vector<std::string> & channels,
  const std::vector<std::string> & mode_names, rabcl::MotionStep & step, StepAction & action,
  std::string & error)
{
  const std::vector<std::string> tokens = Split(line);
  const std::string head = tokens.empty() ? std::string() : tokens[0];
  if (head == SILENCE) {
    if (tokens.size() != 2) {
      error = Describe(line, "expected 'silence <time>'");
      return false;
    }
    if (!ParseActionTime(line, tokens[1], step, error)) {
      return false;
    }
    action = StepAction{StepAction::Kind::SILENCE, -1, 0};
    return true;
  }
  const std::string prefix = MODE_PREFIX;
  if (head.compare(0, prefix.size(), prefix) == 0) {
    if (tokens.size() != 3) {
      error = Describe(line, "expected 'mode:<name> <value> <time>'");
      return false;
    }
    const std::string name = head.substr(prefix.size());
    const auto it = std::find(mode_names.begin(), mode_names.end(), name);
    if (it == mode_names.end()) {
      error = Describe(line, "unknown mode '" + name + "'");
      return false;
    }
    double value = 0.0;
    if (!ParseNumber(tokens[1], value) || value != std::clamp(std::floor(value), 0.0, 255.0)) {
      error = Describe(line, "mode value must be an integer, 0 to 255");
      return false;
    }
    if (!ParseActionTime(line, tokens[2], step, error)) {
      return false;
    }
    action = StepAction{
      StepAction::Kind::MODE, static_cast<int>(it - mode_names.begin()),
      static_cast<uint8_t>(value)};
    return true;
  }
  if (!ParseStep(line, channels, step, error)) {
    return false;
  }
  action = StepAction{};
  return true;
}

bool CheckLimits(
  const std::vector<rabcl::MotionStep> & steps, int repeat, const std::vector<double> & initial,
  const std::vector<ChannelLimit> & limits, const std::vector<std::string> & channels,
  std::string & error)
{
  const size_t n = channels.size();
  if (initial.size() != n || limits.size() != n) {
    error = "initial and limit must have one entry per channel";
    return false;
  }
  // 1 周でのずれ
  std::vector<double> net(n, 0.0);
  for (const rabcl::MotionStep & step : steps) {
    if (step.channel >= 0 && static_cast<size_t>(step.channel) < n) {
      net[step.channel] += static_cast<double>(step.delta);
    }
  }
  // 丸めで範囲の端をわずかに越える分は、越えたとみなさない
  static constexpr double TOLERANCE = 1e-6;
  for (size_t c = 0; c < n; ++c) {
    const ChannelLimit & limit = limits[c];
    if (!limit.enabled) {
      continue;
    }
    if (limit.lower > limit.upper) {
      error = "limit." + channels[c] + ": lower is above upper";
      return false;
    }
    if (repeat <= 0 && std::fabs(net[c]) > TOLERANCE) {
      error = "channel '" + channels[c] +
        "' has a limit but does not return to its start in one cycle (repeat 0 would leave it)";
      return false;
    }
    // ずれは周ごとに同じだけ進むので、最初の周と最後の周を見れば足りる
    const int last_cycle = repeat > 0 ? repeat - 1 : 0;
    for (int cycle : {0, last_cycle}) {
      double value = initial[c] + net[c] * cycle;
      double low = value;
      double high = value;
      for (const rabcl::MotionStep & step : steps) {
        if (step.channel >= 0 && static_cast<size_t>(step.channel) == c) {
          value += static_cast<double>(step.delta);
          low = std::min(low, value);
          high = std::max(high, value);
        }
      }
      if (low < limit.lower - TOLERANCE || high > limit.upper + TOLERANCE) {
        std::ostringstream message;
        message << "channel '" << channels[c] << "' would go from " << low << " to " << high <<
          " (limit " << limit.lower << " to " << limit.upper << ")";
        error = message.str();
        return false;
      }
    }
  }
  return true;
}

void WriteChannels(
  const std::vector<double> & values, size_t joint_count,
  rabbits_msgs::msg::ReferenceCommand & cmd)
{
  const bool fits =
    values.size() >= joint_count + FIXED_CHANNEL_COUNT && cmd.joint_position.size() >= joint_count;
  if (!fits) {
    return;
  }
  for (size_t i = 0; i < joint_count; ++i) {
    cmd.joint_position[i] = static_cast<float>(values[i]);
  }
  cmd.chassis_vel.x = values[joint_count];
  cmd.chassis_vel.y = values[joint_count + 1];
  cmd.chassis_vel.z = values[joint_count + 2];
  cmd.body_height = static_cast<float>(values[joint_count + 3]);
  cmd.body_roll = static_cast<float>(values[joint_count + 4]);
  cmd.body_pitch = static_cast<float>(values[joint_count + 5]);
}

double AngleUnwrap::Update(double angle)
{
  if (!has_value_) {
    value_ = angle;
    has_value_ = true;
  } else {
    value_ += std::remainder(angle - prev_, 2.0 * M_PI);
  }
  prev_ = angle;
  return value_;
}

void AngleUnwrap::Reset()
{
  has_value_ = false;
  value_ = 0.0;
  prev_ = 0.0;
}

Euler EulerFromQuaternion(double x, double y, double z, double w)
{
  Euler euler;
  euler.yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  euler.pitch = std::asin(std::clamp(2.0 * (w * y - z * x), -1.0, 1.0));
  euler.roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
  return euler;
}

double Median(std::vector<double> values)
{
  if (values.empty()) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  std::sort(values.begin(), values.end());
  const size_t mid = values.size() / 2;
  return values.size() % 2 == 1 ? values[mid] : (values[mid - 1] + values[mid]) / 2.0;
}

}  // namespace rabbits_interface
