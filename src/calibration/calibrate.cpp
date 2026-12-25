#include "srf_twin/calibration/calibrate.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <exception>
#include <stdexcept>
#include <thread>
#include <utility>

namespace srf_twin {

using srf_engine::msgs::JointState;
using srf_engine::msgs::Pose2D;

namespace {
constexpr double kFailed = 5.0;  // 잔차 제곱 평균이 이보다 크면 실패

// 팔: 새로 읽힌 관절 각 · 모터 전류. drops = 토크를 끄고 떨어뜨린 구간도 볼까
std::vector<double> arm_residuals(const CalibrationSetup& setup, const Recording& recording, const Track<JointState>& readings, const std::vector<double>& physics, double phase, bool drops) {
  const auto twin = setup.respond(recording, physics, phase);
  std::vector<double> out;
  const auto effort = [](const Track<JointState>& track, double t, const std::string& name) {
    const auto at = std::lower_bound(track.begin(), track.end(), t, [](const auto& item, double time) { return item.first < time; });
    return at == track.end() ? NAN : value_of(at->second, name, at->second.effort);
  };
  const auto dropping = [&](double t) {  // 끈 때부터 다시 켜고 자리를 되찾을 때 (1.5 초) 까지
    bool on = true;
    double since = -1e9;
    for (const auto& [time, state] : recording.commands.torque)
      if (time <= t) on = state, since = time;
    return !on || t < since + 1.5;
  };
  for (const auto& [time, state] : readings) {
    if (time < recording.commands.arm.front().first) continue;  // 켜진 자세에서 첫 명령까지는 안 본다
    const bool skip = !drops && dropping(time);  // 길이는 늘 같게: 0 으로 둔다
    for (const std::string& name : setup.arm_joints) {
      const double angle = sample(twin.joints, time, name, false) - value_of(state, name, state.position);
      const double current = effort(twin.joints, time, name) - value_of(state, name, state.effort);
      out.push_back(std::isfinite(angle) && !skip ? std::clamp(angle / setup.joint_sigma, -50.0, 50.0) : 0.0);
      out.push_back(std::isfinite(current) && !skip ? std::clamp(current / setup.effort_sigma, -5.0, 5.0) : 0.0);  // 정지 마찰로 힘이 갈리는 순간은 덜 믿는다
    }
  }
  return out;
}

// 바퀴: 바퀴 각 · 스캔으로 잰 몸 자리
std::vector<double> base_residuals(const CalibrationSetup& setup, const Recording& recording, const Track<JointState>& readings, const Track<Pose2D>& body,
                                   const std::vector<double>& physics, double phase) {
  const auto twin = setup.respond(recording, physics, phase);
  std::vector<double> out;
  const auto& from = readings.front().second;
  for (const auto& [time, state] : readings)
    for (const std::string& name : setup.wheel_joints) {
      const double turned = sample(twin.joints, time, name, false) - sample(twin.joints, readings.front().first + setup.reading_period, name, false);
      const double error = turned - (value_of(state, name, state.position) - value_of(from, name, from.position));
      out.push_back(std::isfinite(error) ? error / setup.wheel_sigma : 0.0);
    }
  for (const auto& [time, pose] : body) {
    const auto at = std::lower_bound(twin.body.begin(), twin.body.end(), time - 1e-6, [](const auto& item, double t) { return item.first < t; });
    const auto copy = relative(twin.body.front().second, at == twin.body.end() ? twin.body.back().second : at->second);
    for (const double error : {(copy.x - pose.x) / setup.position_sigma, (copy.y - pose.y) / setup.position_sigma, std::remainder(copy.theta - pose.theta, 360.0 * kDeg) / setup.yaw_sigma}) out.push_back(error);
  }
  return out;
}

// 명령이 팔로 나가는 박자의 어긋남은 녹화에 없다. 박자와 늦음은 서로 바꿔치기되므로 (늦음을 보통 값에 두고 박자만 고르면 틀린 박자에 갇힌다) 둘을 같이 훑는다
//   가장 잘 맞는 박자 (s). physics 의 명령 늦음을 그 짝으로 바꾼다
template <class Residuals>
double best_phase(const CalibrationSetup& setup, const Residuals& residuals, std::vector<double>& physics, int threads) {
  struct Try {
    double phase, delay, sum = 0.0;
  };
  std::vector<Try> tries;
  for (const double phase : setup.arm_phases)
    for (const double off : {-setup.delay_step, 0.0, setup.delay_step}) tries.push_back({phase, std::max(0.0, physics[setup.command_delay] + off)});
  std::atomic<std::size_t> next{0};
  std::vector<std::thread> pool;
  std::vector<std::exception_ptr> errors(tries.size());
  for (int t = 0; t < threads; ++t)
    pool.emplace_back([&] {
      for (std::size_t i; (i = next++) < tries.size();) {
        try {
          auto at = physics;
          at[setup.command_delay] = tries[i].delay;
          for (const double r : residuals(at, tries[i].phase)) tries[i].sum += r * r;
        } catch (...) {
          errors[i] = std::current_exception();
        }
      }
    });
  for (auto& thread : pool) thread.join();
  for (const auto& error : errors) if (error) std::rethrow_exception(error);
  const auto& best = *std::min_element(tries.begin(), tries.end(), [](const Try& a, const Try& b) { return a.sum < b.sum; });
  physics[setup.command_delay] = best.delay;
  return best.phase;
}

}  // namespace

Fit fit_arm(const CalibrationSetup& setup, const Recording& recording, int threads, int iterations) {
  if (recording.joints.empty() || recording.commands.arm.empty()) throw std::runtime_error("팔 녹화에 관절이나 팔 명령이 없다");
  const auto readings = fresh(recording.joints, setup.arm_joints, setup.reading_period);
  std::vector<double> physics;
  for (const auto& p : setup.parameters) physics.push_back(p.typical);
  Fit out;
  int replays = 0;
  double before = 0.0;
  // 먼저 떨어뜨린 구간을 빼고 맞춘다: 어디로 떨어지는지는 마찰에 따라 갑자기 갈려서, 값이 멀 때는 기울기가 없다. 가까워진 뒤에 넣는다
  for (const bool drops : {false, true}) {
    const auto cost = [&](const std::vector<double>& p, double phase) { return arm_residuals(setup, recording, readings, p, phase, drops); };
    const double phase = best_phase(setup, cost, physics, threads);
    out = fit(setup.parameters, physics, setup.arm_values, [&](const std::vector<double>& p) { return cost(p, phase); }, threads, 0.1, iterations);
    if (!drops) before = out.before;
    physics = out.found, replays += static_cast<int>(3 * setup.arm_phases.size()) + out.replays;
  }
  out.before = before, out.replays = replays;
  return out;
}

Fit fit_base(const CalibrationSetup& setup, const Recording& recording, const std::vector<double>& start, int threads, int iterations) {
  if (recording.joints.empty()) throw std::runtime_error("바퀴 녹화에 관절이 없다");
  const auto readings = fresh(recording.joints, setup.arm_joints, setup.reading_period);
  const auto body = scan_poses(recording.scans, setup.lidar);
  if (body.empty() || body.size() < recording.scans.size() / 2) throw std::runtime_error("스캔으로 몸 자리를 재지 못했다 (벽이 보여야 한다)");
  Fit out;
  int replays = 0;
  // 박자를 다 맞춰 보고 잘 맞는 쪽 (보통 값에서 고르면 틀린 박자를 고른다)
  for (const double phase : setup.base_phases) {
    auto tried = fit(setup.parameters, start, setup.base_values, [&](const std::vector<double>& p) { return base_residuals(setup, recording, readings, body, p, phase); }, threads, 0.8, iterations);  // 바닥 미끄러짐이 잘게 떨려 좁은 걸음은 떨림만 잰다
    replays += tried.replays;
    if (out.free.empty() || tried.after < out.after) out = std::move(tried);
  }
  out.replays = replays;
  return out;
}

Calibration conclude(const CalibrationSetup& setup, const Fit& arm, const Fit& base, double seconds, double played, double driven, int threads) {
  Calibration out;
  out.found = base.found;
  out.good = !(arm.after > kFailed || base.after > kFailed);
  for (const auto& p : setup.parameters) out.sigma.push_back(p.typical);  // 안 맞춘 값은 아래에서 폭으로
  std::string& report = out.report;
  char line[400];
  const auto add = [&](const char* format, auto... values) { std::snprintf(line, sizeof(line), format, values...), report += line; };
  add("잔차 제곱 평균 (σ 단위)  팔 %.1f → %.2f · 바퀴 %.1f → %.2f\n", arm.before, arm.after, base.before, base.after);
  add("걸린 시간 %.0f s · 되틀기 %d 번 (동작 %.0f s · %.0f s) · 스레드 %d\n\n", seconds, arm.replays + base.replays, played, driven, threads);
  add("%-18s %10s %10s %10s  %s\n", "값", "보통", "찾은 값", "±1σ", "");
  for (const auto* fit : {&base, &arm})
    for (std::size_t i = 0; i < fit->free.size(); ++i) {
      const auto k = fit->free[i];
      const auto& p = setup.parameters[k];
      out.sigma[k] = fit->sigma[i];
      const bool seen = fit->sigma[i] < 0.5 * p.spread;
      add("%-18s %10.4f %10.4f %10.4f  %s %s\n", p.name, p.typical, out.found[k], fit->sigma[i], p.unit, seen ? "" : "가릴 수 없음");
    }
  report += "\n서로 바꿔치기되는 짝 (상관 0.8 넘음: 하나씩은 못 믿고 합 · 비만 안다)\n";
  for (const auto* fit : {&base, &arm})
    for (std::size_t i = 0; i < fit->free.size(); ++i)
      for (std::size_t j = i + 1; j < fit->free.size(); ++j)
        if (std::abs(fit->correlation[i][j]) > 0.8) add("  %s ↔ %s  %.2f\n", setup.parameters[fit->free[i]].name, setup.parameters[fit->free[j]].name, fit->correlation[i][j]);
  // 늦음은 합만 안다: 나눈 값은 둘 다 상태 늦음의 폭만큼 모른다
  out.round_trip_sigma = out.sigma[setup.command_delay];
  add("\n왕복 늦음 (명령 + 상태) %.1f ms ± %.1f — 어떻게 나뉘는지는 가릴 수 없음\n", (out.found[setup.command_delay] + out.found[setup.status_delay]) * 1e3, out.round_trip_sigma * 1e3);
  out.sigma[setup.status_delay] = setup.parameters[setup.status_delay].spread;
  out.sigma[setup.command_delay] = std::hypot(out.sigma[setup.command_delay], out.sigma[setup.status_delay]);
  return out;
}

}  // namespace srf_twin
