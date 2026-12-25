#include "srf_twin/calibration/score.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace srf_twin {

using srf_engine::msgs::JointState;
using srf_engine::msgs::Pose2D;

Score score(const Track<JointState>& readings, const Track<Pose2D>& truth, const Response& twin, const std::vector<std::string>& joints, const Fingertip& fingertip) {
  Score out;
  double sum = 0.0;
  int count = 0;
  std::vector<double> tip;
  for (const auto& [time, state] : readings) {
    std::vector<double> a(joints.size()), b(joints.size());
    bool ok = true;
    for (std::size_t i = 0; i < joints.size(); ++i) {
      a[i] = value_of(state, joints[i], state.position), b[i] = sample(twin.joints, time, joints[i], false);
      ok = ok && std::isfinite(a[i] + b[i]);
    }
    if (!ok) continue;
    for (std::size_t i = 0; i < joints.size(); ++i) sum += (a[i] - b[i]) * (a[i] - b[i]), out.joint_worst = std::max(out.joint_worst, std::abs(a[i] - b[i])), ++count;
    const auto p = fingertip.at(a), q = fingertip.at(b);
    tip.push_back(std::hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]));
  }
  if (count == 0 || truth.empty() || twin.body.empty()) throw std::runtime_error("채점: 녹화 · 참 자세 · 되튼 로봇이 겹치는 표본이 없다");
  out.joint_rms = std::sqrt(sum / count);
  out.tip = spread(std::move(tip));
  const auto real = relative(truth.front().second, truth.back().second), copy = relative(twin.body.front().second, twin.body.back().second);
  out.body = std::hypot(real.x - copy.x, real.y - copy.y), out.yaw = std::abs(std::remainder(real.theta - copy.theta, 360.0 * kDeg));
  return out;
}

ScanScore scan_score(const Track<Pose2D>& measured, const Track<Pose2D>& truth) {
  std::vector<double> error, turn;
  for (const auto& [time, pose] : measured) {
    const auto at = std::lower_bound(truth.begin(), truth.end(), time - 1e-6, [](const auto& item, double t) { return item.first < t; });
    if (at == truth.end()) break;
    const auto real = relative(truth.front().second, at->second);
    error.push_back(std::hypot(real.x - pose.x, real.y - pose.y)), turn.push_back(std::remainder(real.theta - pose.theta, 360.0 * kDeg));
  }
  return {spread(std::move(error)), spread(std::move(turn))};
}

}  // namespace srf_twin
