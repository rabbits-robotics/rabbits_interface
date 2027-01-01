// 決まった指令の並びを流すための小道具（sequence_node が使う。ROS のノードに依らない部分）。
// 並びの 1 step = 1 つのチャンネルを、ある量だけ、ある速さで動かして、ある時間止める。
// チャンネル = 指令の中の 1 つの数（関節の位置、車体の速度、車高と傾き）
#ifndef RABBITS_INTERFACE__SEQUENCE_HPP_
#define RABBITS_INTERFACE__SEQUENCE_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include <rabbits_msgs/msg/reference_command.hpp>

#include <rabcl/controller/motion_sequence.hpp>

namespace rabbits_interface
{

// 関節のあとに並ぶ、固定のチャンネル（この順）
constexpr const char * CHANNEL_CHASSIS_X = "chassis_x";      // 車体の速度 x [m/s]
constexpr const char * CHANNEL_CHASSIS_Y = "chassis_y";      // 車体の速度 y [m/s]
constexpr const char * CHANNEL_CHASSIS_WZ = "chassis_wz";    // 車体の旋回 [rad/s]
constexpr const char * CHANNEL_BODY_HEIGHT = "body_height";  // 車高（0〜1）
constexpr const char * CHANNEL_BODY_ROLL = "body_roll";      // [rad]
constexpr const char * CHANNEL_BODY_PITCH = "body_pitch";    // [rad]
constexpr size_t FIXED_CHANNEL_COUNT = 6;

// チャンネルの名前の一覧: 関節（joints の順。値は関節の位置）、そのあとに固定の 6 つ
std::vector<std::string> ChannelNames(const std::vector<std::string> & joints);

// 1 step を読む。書式は "<チャンネル> <動かす量> <速さ> <止める時間>"（空白区切り）。
// 動かす量が 0 の step は、動かさずに止める時間だけ待つ（速さは使わない）。
// 読めない、チャンネルを知らない、値が使えない（速さが 0 以下、止める時間が負、長さが 0）なら false を返し、error に理由を入れる
bool ParseStep(
  const std::string & line, const std::vector<std::string> & channels,
  rabcl::MotionStep & step, std::string & error);

// step が始まったときに行う動作
struct StepAction
{
  enum class Kind
  {
    MOVE,     // チャンネルを動かす（待つだけの step も含む）
    MODE,     // モードの値を変える
    SILENCE,  // step の間、指令を出さない
  };
  Kind kind = Kind::MOVE;
  int mode = -1;       // MODE: モードの番号（mode_names の順）
  uint8_t value = 0;   // MODE: モードの値
};

// モードを変える step と、送信を止める step の長さの下限 [s]。1 回の周期で進む時間の上限（sequence_node の MAX_DT_S）と同じ。
// これより短いと、1 度も送らない / 止めないまま、次の step へ進むことがある
constexpr double MIN_ACTION_TIME_S = 0.05;

// 1 step を読む。ParseStep の書式に加えて、次の 2 つを読む。
//   "mode:<モード名> <値 0〜255> <時間>"   モードの値を変えて、時間の間待つ
//   "silence <時間>"                        時間の間、指令を出さない
// この 2 つの step は「動かす量 0 で、時間だけ待つ step」になる。読めなければ false を返し、error に理由を入れる
bool ParseSequenceStep(
  const std::string & line, const std::vector<std::string> & channels,
  const std::vector<std::string> & mode_names, rabcl::MotionStep & step, StepAction & action,
  std::string & error);

// チャンネルの値の範囲。enabled が false なら、検査しない
struct ChannelLimit
{
  bool enabled = false;
  double lower = 0.0;
  double upper = 0.0;
};

// 始めの値 initial から、steps を repeat 回（0 以下は、止めるまで繰り返す）流したとき、範囲のあるチャンネルの値が
// 範囲を出ないかを確かめる。出るなら false を返し、error に理由を入れる。
// 止めるまで繰り返すときは、範囲のあるチャンネルが 1 周で元の値に戻らなければ、出るものとして扱う
bool CheckLimits(
  const std::vector<rabcl::MotionStep> & steps, int repeat, const std::vector<double> & initial,
  const std::vector<ChannelLimit> & limits, const std::vector<std::string> & channels,
  std::string & error);

// チャンネルの値（ChannelNames の順。先頭の joint_count 個が関節）を、指令に書く。
// 関節は joint_position、そのあとは chassis_vel と body_*。cmd.joint_position の長さは joint_count 以上にしておく
void WriteChannels(
  const std::vector<double> & values, size_t joint_count,
  rabbits_msgs::msg::ReferenceCommand & cmd);

// ±π で折り返す角度の列を、つないだ値にする（最初の値から、差分を ±π に畳んで足していく）
class AngleUnwrap
{
public:
  double Update(double angle);
  double value() const {return value_;}
  bool has_value() const {return has_value_;}
  void Reset();

private:
  double prev_ = 0.0;
  double value_ = 0.0;
  bool has_value_ = false;
};

// 姿勢のクォータニオン → yaw / pitch / roll [rad]（ZYX。REP-103）
struct Euler
{
  double yaw;
  double pitch;
  double roll;
};
Euler EulerFromQuaternion(double x, double y, double z, double w);

// 中央値。空なら NaN
double Median(std::vector<double> values);

}  // namespace rabbits_interface

#endif  // RABBITS_INTERFACE__SEQUENCE_HPP_
