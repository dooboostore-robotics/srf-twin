#pragma once
// 맞추기 · 따라가기가 같이 쓰는 것: 시각이 붙은 값의 줄, 녹화와 되튼 결과, 견주는 셈
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/msgs.hpp"

namespace srf_twin {

inline constexpr double kDeg = 3.14159265358979323846 / 180.0;

template <class T>
using Track = std::vector<std::pair<double, T>>;  // (시각, 값), 시각 차례

struct Commands {
  Track<srf_engine::msgs::JointState> arm;  // arm_joint_command
  Track<srf_engine::msgs::Twist> base;      // cmd_vel
  Track<bool> torque;                       // arm/set_torque
  [[nodiscard]] double end() const;
};

struct Recording {
  Commands commands;
  Track<srf_engine::msgs::JointState> joints;
  Track<srf_engine::msgs::Odometry> odom;
  Track<srf_engine::msgs::LaserScan> scans;
  std::optional<srf_engine::msgs::Pose2D> start;  // map → odom (있으면 그 자리에서 되튼다)
};

// 녹화의 명령을 받은 시뮬 로봇이 한 일. 시각은 녹화의 시각
struct Response {
  Track<srf_engine::msgs::JointState> joints;  // 잰 관절
  Track<srf_engine::msgs::Odometry> odom;
  Track<srf_engine::msgs::Pose2D> body;        // 몸의 자리 (시뮬의 참 자세 — 진짜 쪽은 스캔으로 잰다)
};

double value_of(const srf_engine::msgs::JointState& state, const std::string& name, const std::vector<double>& values);  // 없으면 NaN
double sample(const Track<srf_engine::msgs::JointState>& track, double t, const std::string& name, bool velocity);  // 앞뒤 메시지 사이를 잇는다, 밖이면 NaN
// 새로 읽힌 관절만: joint_states 는 모터 상태를 읽는 것보다 자주 나온다 (사이는 옛 값) — names 의 값이 바뀐 메시지, 안 바뀌면 period (s) 마다 하나
Track<srf_engine::msgs::JointState> fresh(const Track<srf_engine::msgs::JointState>& joints, const std::vector<std::string>& names, double period);

// 값들의 중앙값 · 95 % · 최대 (크기)
struct Spread {
  double median = 0.0, p95 = 0.0, max = 0.0;
};
[[nodiscard]] Spread spread(std::vector<double> values);
[[nodiscard]] srf_engine::msgs::Pose2D relative(const srf_engine::msgs::Pose2D& from, const srf_engine::msgs::Pose2D& to);  // from 에서 본 to

}  // namespace srf_twin
