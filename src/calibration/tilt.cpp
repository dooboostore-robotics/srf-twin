#include "srf_twin/calibration/tilt.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "srf_engine/math.hpp"
#include "srf_twin/calibration/least_squares.hpp"

namespace srf_twin {

namespace math = srf_engine::math;
using srf_engine::msgs::Vector3;

namespace {
constexpr double kPi = std::numbers::pi, kDegree = kPi / 180.0;
constexpr double kLeast = 6.0 * kDegree;  // 이보다 덜 기울면 바닥이 멀다
constexpr double kAlike = 3.0;            // 한 스캔의 점들은 서로 비슷하게 틀린다
constexpr double kShift = 0.006;          // m, 기우는 동안 딛는 곳이 바퀴에서 몸통의 모서리로 바뀐다. 모서리는 1 cm 쯤 떠 있다: 식은 한 곳으로 보니 그만큼 틀린다
constexpr std::size_t kRays = 9;          // 스캔마다 쓰는 광선

double length(const Vector3& v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
Vector3 cross(const Vector3& a, const Vector3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }

struct Tilted {
  std::size_t way;
  double angle, toward;                          // 기운 각 · 내려간 쪽 (IMU 의 yaw 로)
  std::vector<std::array<double, 2>> rays;       // 라이다에서의 각 · 거리
};
}  // namespace

double tilt_between(const Vector3& still, const Vector3& up) {
  const double a = length(still), b = length(up);
  return a > 0.0 && b > 0.0 ? std::acos(std::clamp((still.x * up.x + still.y * up.y + still.z * up.z) / (a * b), -1.0, 1.0)) : 0.0;
}

TiltFit fit_tilt(const std::vector<TiltScan>& all) {
  TiltFit fit;
  std::vector<Tilted> used;
  double turn_x = 0.0, turn_y = 0.0;  // IMU 가 본 쪽에서 라이다의 쪽으로 (평균)
  for (const auto& one : all) {
    const double angle = tilt_between(one.still, one.up);
    if (angle < kLeast || one.before.size() != one.scan.ranges.size()) continue;
    // 서 있을 때의 위쪽을 z 로 세운 좌표에서 지금의 위쪽. 기울면 위쪽은 내려간 쪽의 반대로 눕는다
    const double size = length(one.still);
    const Vector3 up_then{one.still.x / size, one.still.y / size, one.still.z / size}, axis = cross(up_then, {0.0, 0.0, 1.0});
    const double off = std::atan2(length(axis), up_then.z);
    const auto level = length(axis) > 1e-9 ? math::from_axis_angle(axis, off) : up_then.z > 0.0 ? srf_engine::msgs::Quaternion{0, 0, 0, 1} : math::from_axis_angle({1.0, 0.0, 0.0}, kPi);
    const auto up = math::rotate(level, one.up);
    Tilted out{one.way, angle, std::atan2(-up.y, -up.x), {}};
    // 바닥 = 내려간 쪽 ±35° 에서 서 있을 때보다 가까워진 것
    const double ahead = static_cast<double>(one.way) * 0.5 * kPi;
    std::vector<std::array<double, 2>> floor;
    for (std::size_t i = 0; i < one.scan.ranges.size(); ++i) {
      const double a = std::remainder(one.scan.angle_min + static_cast<double>(i) * one.scan.angle_increment, 2.0 * kPi), range = one.scan.ranges[i], before = one.before[i];
      if (std::abs(std::remainder(a - ahead, 2.0 * kPi)) > 35.0 * kDegree || !std::isfinite(range) || range < one.scan.range_min || range > one.scan.range_max) continue;
      if (!std::isfinite(before) || before < one.scan.range_min || before > one.scan.range_max || range < before - 0.1) floor.push_back({a, range});  // 앞에는 아무것도 없던 쪽도 바닥이다
    }
    if (floor.size() < kRays) continue;
    for (std::size_t k = 0; k < kRays; ++k) out.rays.push_back(floor[k * (floor.size() - 1) / (kRays - 1)]);
    turn_x += std::cos(ahead - out.toward), turn_y += std::sin(ahead - out.toward);
    ++fit.seen[one.way];
    used.push_back(std::move(out));
  }
  fit.scans = used.size();
  if (used.empty()) return fit;
  // 높이 · 라이다가 기운 각 둘 · IMU 의 yaw · 쪽마다 딛은 곳
  const auto solved = least_squares({0.2, 0.0, 0.0, std::atan2(turn_y, turn_x), 0.1, 0.1, 0.1, 0.1}, {0.3, 5.0 * kDegree, 5.0 * kDegree, 20.0 * kDegree, 0.2, 0.2, 0.2, 0.2}, [&](const std::vector<double>& p, std::vector<double>& r) {
    const auto mount = math::from_rpy(p[1], p[2], 0.0);
    for (const auto& one : used) {
      const double s = std::sin(one.angle), c = std::cos(one.angle), toward = one.toward + p[3];
      const double height = p[0] * c + p[4 + one.way] * s;
      for (const auto& ray : one.rays) {
        const auto along = math::rotate(mount, Vector3{std::cos(ray[0]), std::sin(ray[0]), 0.0});
        const double down = (std::cos(toward) * along.x + std::sin(toward) * along.y) * s - along.z * c;  // 이 광선이 1 m 에 내려가는 만큼
        const double expected = down > 0.01 ? height / down : 100.0;
        r.push_back(std::clamp((ray[1] - expected) / (kAlike * std::hypot(0.01, 0.005 * ray[1] / one.angle)), -8.0, 8.0));
      }
    }
  }, 25);
  const auto sigma = [&](std::size_t i) { return std::sqrt(solved.covariance[i][i]); };
  fit.height = solved.found[0], fit.roll = solved.found[1], fit.pitch = solved.found[2], fit.residual = solved.residual;
  for (std::size_t i = 0; i < 4; ++i) fit.feet[i] = solved.found[4 + i];
  for (std::size_t i = 4; i < 8; ++i) fit.sigma_feet = std::max(fit.sigma_feet, std::hypot(sigma(i), kShift / std::sin(15.0 * kDegree)));
  fit.sigma_height = std::hypot(sigma(0), kShift), fit.sigma_tilt = std::max(sigma(1), sigma(2));
  return fit;
}

}  // namespace srf_twin
