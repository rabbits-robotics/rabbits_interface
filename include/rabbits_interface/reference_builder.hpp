// ReferenceCommand（PC → ファームの汎用指令）を組み立てる小道具。
// gamepad / game_client が共通で使う。関節名は URDF、モード名は bridge の YAML と同じにする。
#ifndef RABBITS_INTERFACE__REFERENCE_BUILDER_HPP_
#define RABBITS_INTERFACE__REFERENCE_BUILDER_HPP_

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

#include <rabbits_msgs/msg/reference_command.hpp>

namespace rabbits_interface
{

constexpr const char * YAW_JOINT = "yaw_joint";
constexpr const char * PITCH_JOINT = "pitch_joint";
constexpr const char * MODE_LOAD = "load";
constexpr const char * MODE_FIRE = "fire";
constexpr const char * MODE_SPEED = "speed";
constexpr const char * MODE_CHASSIS = "chassis";
constexpr const char * MODE_STABILIZE = "stabilize";

// 首 2 関節（位置指令のみ。値は視点の目標で、ファームが安定化時は世界座標として扱う）、
// 車体姿勢（車高 body_height、ロール・ピッチ 0）、5 モード（stabilize は 1 = 常に安定化、他は 0）を用意する
inline void InitReference(rabbits_msgs::msg::ReferenceCommand & cmd, double body_height)
{
  cmd.body_height = static_cast<float>(body_height);
  cmd.body_roll = 0.0f;
  cmd.body_pitch = 0.0f;
  cmd.joint_name = {YAW_JOINT, PITCH_JOINT};
  const size_t n = cmd.joint_name.size();
  cmd.joint_position.assign(n, 0.0f);
  cmd.joint_velocity.assign(n, 0.0f);
  cmd.joint_effort.assign(n, 0.0f);
  cmd.joint_kp.assign(n, 0.0f);
  cmd.joint_kd.assign(n, 0.0f);
  cmd.mode_name = {MODE_LOAD, MODE_FIRE, MODE_SPEED, MODE_CHASSIS, MODE_STABILIZE};
  cmd.mode_value.assign(cmd.mode_name.size(), 0);
  cmd.mode_value.back() = 1;
}

inline int IndexOf(const std::vector<std::string> & names, const std::string & name)
{
  const auto it = std::find(names.begin(), names.end(), name);
  return it == names.end() ? -1 : static_cast<int>(it - names.begin());
}

inline void SetJointPosition(
  rabbits_msgs::msg::ReferenceCommand & cmd, const std::string & name, double position)
{
  const int i = IndexOf(cmd.joint_name, name);
  if (i >= 0) {
    cmd.joint_position[i] = static_cast<float>(position);
  }
}

inline double GetJointPosition(
  const rabbits_msgs::msg::ReferenceCommand & cmd, const std::string & name)
{
  const int i = IndexOf(cmd.joint_name, name);
  return i >= 0 ? static_cast<double>(cmd.joint_position[i]) : 0.0;
}

inline void SetMode(
  rabbits_msgs::msg::ReferenceCommand & cmd, const std::string & name, uint8_t value)
{
  const int i = IndexOf(cmd.mode_name, name);
  if (i >= 0) {
    cmd.mode_value[i] = value;
  }
}

inline uint8_t GetMode(const rabbits_msgs::msg::ReferenceCommand & cmd, const std::string & name)
{
  const int i = IndexOf(cmd.mode_name, name);
  return i >= 0 ? cmd.mode_value[i] : 0;
}

// リーンのトグル（設計 gamma_turret_fw/docs/superpowers/specs/2026-11-30-lean-toggle-design.md）。
// 左 / 右を押した瞬間（前回 離 → 今回 押）で入 / 切、反対側を押すと切り替え、両方同時の瞬間は無視。
// しゃがみ中は解除（離しても元には戻らない）。gamepad / game_client が共通で使う
class LeanToggle
{
public:
  // left / right / squat は今回の押下状態。戻り値は -1 左 / 0 無し / +1 右
  int Update(bool left, bool right, bool squat)
  {
    const bool left_edge = left && !prev_left_;
    const bool right_edge = right && !prev_right_;
    prev_left_ = left;
    prev_right_ = right;
    if (squat) {
      side_ = 0;
    } else if (left_edge && !right_edge) {
      side_ = (side_ == -1) ? 0 : -1;
    } else if (right_edge && !left_edge) {
      side_ = (side_ == 1) ? 0 : 1;
    }
    return side_;
  }
  void Reset() {side_ = 0;}
  int side() const {return side_;}

private:
  int side_ = 0;
  bool prev_left_ = false;
  bool prev_right_ = false;
};

}  // namespace rabbits_interface

#endif  // RABBITS_INTERFACE__REFERENCE_BUILDER_HPP_
