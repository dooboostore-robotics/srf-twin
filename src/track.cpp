#include "srf_twin/track.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>

namespace srf_twin {

using srf_engine::msgs::JointState;
using srf_engine::msgs::Pose2D;

double Commands::end() const {
  double end = 0.0;
  if (!arm.empty()) end = std::max(end, arm.back().first);
  if (!base.empty()) end = std::max(end, base.back().first);
  if (!torque.empty()) end = std::max(end, torque.back().first);
  return end;
}

double value_of(const JointState& state, const std::string& name, const std::vector<double>& values) {
  const auto at = std::find(state.name.begin(), state.name.end(), name);
  const auto i = static_cast<std::size_t>(at - state.name.begin());
  return at != state.name.end() && i < values.size() ? values[i] : NAN;
}

double sample(const Track<JointState>& track, double t, const std::string& name, bool velocity) {
  const auto after = std::lower_bound(track.begin(), track.end(), t, [](const auto& item, double time) { return item.first < time; });
  if (after == track.end() || (after == track.begin() && after->first > t)) return NAN;
  const auto read = [&](const JointState& s) { return value_of(s, name, velocity ? s.velocity : s.position); };
  if (after == track.begin()) return read(after->second);
  const auto before = std::prev(after);
  const double k = (t - before->first) / std::max(1e-9, after->first - before->first);
  return read(before->second) * (1.0 - k) + read(after->second) * k;
}

Track<JointState> fresh(const Track<JointState>& joints, const std::vector<std::string>& names, double period) {
  Track<JointState> out;
  const JointState* last = nullptr;
  for (const auto& [time, state] : joints) {
    bool changed = false;
    if (last != nullptr)
      for (const std::string& name : names)
        changed = changed || value_of(state, name, state.position) != value_of(*last, name, last->position) || value_of(state, name, state.velocity) != value_of(*last, name, last->velocity) ||
                  value_of(state, name, state.effort) != value_of(*last, name, last->effort);
    if (changed || out.empty() || time - out.back().first >= period - 1e-3) out.emplace_back(time, state);
    last = &state;
  }
  return out;
}

Spread spread(std::vector<double> values) {
  if (values.empty()) return {};
  for (double& v : values) v = std::abs(v);
  std::sort(values.begin(), values.end());
  return {values[values.size() / 2], values[std::min(values.size() - 1, values.size() * 95 / 100)], values.back()};
}

Pose2D relative(const Pose2D& from, const Pose2D& to) {
  const double c = std::cos(from.theta), s = std::sin(from.theta), dx = to.x - from.x, dy = to.y - from.y;
  return {c * dx + s * dy, -s * dx + c * dy, std::remainder(to.theta - from.theta, 360.0 * kDeg)};
}

}  // namespace srf_twin
