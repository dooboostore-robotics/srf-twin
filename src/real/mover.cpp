#include "srf_twin/real/mover.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/util/i18n.hpp"

namespace srf_twin {

namespace i18n = srf_engine::i18n;
namespace math = srf_engine::math;
using Kind = GuideStep::Kind;

namespace {
constexpr double kHalfWidth = 0.22;  // m, 가는 길의 절반 폭
constexpr double kSelf = 0.13;       // m, 이 안의 스캔은 제 몸이다
constexpr double kSilence = 0.5;     // s, 스캔이 이만큼 끊기면 선다
constexpr double kStep = 0.04;       // m, 이보다 높으면 걸린다
}  // namespace

Mover::State Mover::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

void Mover::start() {
  std::lock_guard<std::mutex> lock(mutex_);
  state_ = {.moving = true, .stopped = {}};
}

void Mover::stop() { halt({}); }

void Mover::halt(std::string why) {
  std::lock_guard<std::mutex> lock(mutex_);
  state_ = {.moving = false, .stopped = std::move(why)};
}

void Mover::scanned(const srf_engine::msgs::LaserScan& scan, double wall) {
  double ahead = 1e9, behind = 1e9, around = 1e9;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double range = scan.ranges[i], a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    if (!std::isfinite(range) || range < std::max<double>(kSelf, scan.range_min) || range > scan.range_max) continue;
    const double x = range * std::cos(a), y = range * std::sin(a);
    around = std::min(around, range);
    if (std::abs(y) < kHalfWidth) (x > 0.0 ? ahead : behind) = std::min(x > 0.0 ? ahead : behind, std::abs(x));
  }
  std::lock_guard<std::mutex> lock(mutex_);
  ahead_ = ahead, behind_ = behind, around_ = around, scanned_at_ = wall;
}

void Mover::looked(const srf_engine::msgs::Image& depth, const CameraModel& camera, double wall) {
  if (depth.encoding != "16UC1" || static_cast<int>(depth.width) != camera.width || static_cast<int>(depth.height) != camera.height || depth.data.size() < static_cast<std::size_t>(depth.step) * depth.height) return;
  const auto turn = math::from_rpy(camera.roll, camera.pitch, camera.yaw);
  std::vector<double> found;
  for (int v = 0; v < camera.height; v += 4)
    for (int u = 0; u < camera.width; u += 4) {
      const std::size_t at = static_cast<std::size_t>(v) * depth.step + static_cast<std::size_t>(u) * 2;
      const double z = 0.001 * (depth.data[at] | depth.data[at + 1] << 8);
      if (z <= 0.0 || z > 1.5) continue;
      const auto p = math::rotate(turn, srf_engine::msgs::Vector3{z, -(u - camera.cx) / camera.fx * z, -(v - camera.cy) / camera.fy * z});
      if (const double height = p.z + camera.z; height > kStep && height < 0.5 && std::abs(p.y + camera.y) < kHalfWidth) found.push_back(p.x + camera.x);
    }
  double nearest = 1e9;
  if (found.size() >= 20) std::nth_element(found.begin(), found.begin() + 10, found.end()), nearest = found[10];  // 튀는 점 몇 개는 안 본다
  std::lock_guard<std::mutex> lock(mutex_);
  seen_ahead_ = nearest, looked_at_ = wall;
}

srf_engine::msgs::Twist Mover::steer(const srf_engine::msgs::Twist& wanted, double wall) {
  std::lock_guard<std::mutex> lock(mutex_);
  srf_engine::msgs::Twist out;
  state_ = {};
  if (wanted.linear.x == 0.0 && wanted.angular.z == 0.0) return out;
  if (wall - scanned_at_ > kSilence) {
    state_.stopped = i18n::tr("srf-twin.move.no_scan");
    return out;
  }
  const double ahead = std::min(ahead_, wall - looked_at_ < kSilence ? seen_ahead_ : 1e9);
  out.linear.x = std::clamp(wanted.linear.x, -kSteerSpeed, kSteerSpeed), out.angular.z = std::clamp(wanted.angular.z, -kSteerTurn, kSteerTurn);
  if (out.linear.x > 0.0 && ahead < kKeepOut) out.linear.x = 0.0, state_.stopped = i18n::tr("srf-twin.move.blocked_ahead");
  if (out.linear.x < 0.0 && behind_ < kKeepOut) out.linear.x = 0.0, state_.stopped = i18n::tr("srf-twin.move.blocked_behind");
  if (out.angular.z != 0.0 && around_ < kHalfWidth) out.angular.z = 0.0, state_.stopped = i18n::tr("srf-twin.move.blocked_around");
  return out;
}

srf_engine::msgs::Twist Mover::command(const GuideStep* step, bool settling, double wall) {
  std::unique_lock<std::mutex> lock(mutex_);
  srf_engine::msgs::Twist out;
  if (!state_.moving) return out;
  const auto refuse = [&](std::string why) {
    state_ = {.moving = false, .stopped = std::move(why)};
    return srf_engine::msgs::Twist{};
  };
  if (step == nullptr || step->by_hand()) return refuse({});  // 사람의 차례다
  if (wall - scanned_at_ > kSilence) return refuse(i18n::tr("srf-twin.move.no_scan"));
  if (settling) return out;
  const double ahead = std::min(ahead_, wall - looked_at_ < kSilence ? seen_ahead_ : 1e9);
  switch (step->kind) {
    case Kind::Forward:
      if (ahead < kKeepOut) return refuse(i18n::tr("srf-twin.move.blocked_ahead"));
      out.linear.x = kDriveSpeed;
      break;
    case Kind::Back:
      if (behind_ < kKeepOut) return refuse(i18n::tr("srf-twin.move.blocked_behind"));
      out.linear.x = -kDriveSpeed;
      break;
    case Kind::TurnLeft: case Kind::TurnRight:
      if (around_ < kHalfWidth) return refuse(i18n::tr("srf-twin.move.blocked_around"));
      out.angular.z = step->kind == Kind::TurnLeft ? kTurnSpeed : -kTurnSpeed;
      break;
    case Kind::Fast:
      if (around_ < kHalfWidth) return refuse(i18n::tr("srf-twin.move.blocked_around"));
      out.angular.z = kFastTurn;
      break;
    default: break;  // Still
  }
  return out;
}

}  // namespace srf_twin
