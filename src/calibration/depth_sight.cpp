#include "srf_twin/calibration/depth_sight.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "srf_engine/math.hpp"
#include "srf_twin/calibration/least_squares.hpp"

namespace srf_twin {

namespace math = srf_engine::math;
using srf_engine::msgs::Vector3;

namespace {
constexpr double kDegree = std::numbers::pi / 180.0;
constexpr int kColumns = 32;
constexpr double kFarthest = 4.0;  // m
constexpr double kAlike = 3.0;     // 한 장의 점들은 서로 비슷하게 틀린다: σ 를 이만큼 키운다

double sigma_of(double z) { return kAlike * (0.01 + 0.005 * z * z); }

// 스캔이 그린 벽까지의 거리 (m). 그쪽에 이어진 벽이 없으면 nullopt
std::optional<double> off_the_wall(const srf_engine::msgs::LaserScan& scan, double x, double y) {
  const auto n = static_cast<std::ptrdiff_t>(scan.ranges.size());
  const auto here = static_cast<std::ptrdiff_t>(std::lround(std::remainder(std::atan2(y, x) - scan.angle_min, 2.0 * std::numbers::pi) / scan.angle_increment));
  std::array<std::array<double, 2>, 2> ends{};
  for (int side = 0; side < 2; ++side) {
    const auto i = ((here + (side == 0 ? -2 : 2)) % n + n) % n;
    const double range = scan.ranges[static_cast<std::size_t>(i)], a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) return std::nullopt;
    ends[static_cast<std::size_t>(side)] = {range * std::cos(a), range * std::sin(a)};
  }
  const double dx = ends[1][0] - ends[0][0], dy = ends[1][1] - ends[0][1], length = std::hypot(dx, dy);
  if (length < 1e-6 || length > 0.4) return std::nullopt;  // 두 물건에 걸쳤다
  return (dx * (y - ends[0][1]) - dy * (x - ends[0][0])) / length;
}
}  // namespace

std::optional<DepthView> depth_view(const srf_engine::msgs::Image& depth, const srf_engine::msgs::LaserScan& scan, double rate) {
  const int width = static_cast<int>(depth.width), height = static_cast<int>(depth.height);
  if (depth.encoding != "16UC1" || width < kColumns || height < 32 || scan.ranges.size() < 90 || depth.data.size() < static_cast<std::size_t>(depth.step) * depth.height) return std::nullopt;
  const auto at = [&](int u, int v) {
    const std::size_t i = static_cast<std::size_t>(v) * depth.step + static_cast<std::size_t>(u) * 2;
    return 0.001 * (depth.data[i] | depth.data[i + 1] << 8);
  };
  DepthView out{{}, {}, scan, rate, depth.header.stamp - scan.header.stamp};
  const int gap = std::max(2, height / 60);
  for (int column = 0; column < kColumns; ++column) {
    const int u = (2 * column + 1) * width / (2 * kColumns);
    std::vector<double> heights;  // 영상의 가운데보다 위: 눈이 낮아서 가운데 바로 아래는 벌써 바닥이다
    for (int v = height * 30 / 100; v <= height * 45 / 100; v += 2)
      if (const double z = at(u, v); z > 0.0) heights.push_back(z);
    if (heights.size() * 40 > static_cast<std::size_t>(height)) {  // 위아래로 거리가 같다 = 서 있다
      std::sort(heights.begin(), heights.end());
      const double z = heights[heights.size() / 2];
      if (z < kFarthest && heights[heights.size() * 9 / 10] - heights[heights.size() / 10] < 0.05 * z) out.walls.push_back({static_cast<double>(u), 0.375 * height, z});
    }
    for (int v = height * 65 / 100; v < height - gap; v += std::max(1, height / 9)) {  // 내려올수록 가까워진다 = 바닥
      const double above = at(u, v - gap), z = at(u, v), below = at(u, v + gap);
      if (above > 0.0 && z > 0.0 && below > 0.0 && z < kFarthest && above - z > 0.008 * z && z - below > 0.008 * z) out.floor.push_back({static_cast<double>(u), static_cast<double>(v), z});
    }
  }
  return out;
}

DepthFit fit_depth(const std::vector<DepthView>& views, int width, int height, const std::optional<CameraModel>& near) {
  // f cx cy roll pitch yaw x y z · 뎁스가 스캔보다 늦은 시각 (s)
  const auto camera_at = [&](const std::vector<double>& p) { return CameraModel{.width = width, .height = height, .fx = p[0], .fy = p[0], .cx = p[1], .cy = p[2], .x = p[6], .y = p[7], .z = p[8], .roll = p[3], .pitch = p[4], .yaw = p[5]}; };
  const auto residuals = [&](const std::vector<double>& p, std::vector<double>& r) {
    const auto turn = math::from_rpy(p[3], p[4], p[5]);
    const auto place = [&](const std::array<double, 3>& one) {
      const auto seen = math::rotate(turn, Vector3{one[2], -(one[0] - p[1]) / p[0] * one[2], -(one[1] - p[2]) / p[0] * one[2]});
      return Vector3{seen.x + p[6], seen.y + p[7], seen.z + p[8]};
    };
    for (const auto& view : views) {
      const double a = view.rate * (view.late - p[9]), c = std::cos(a), s = std::sin(a);
      for (const auto& one : view.walls) {
        const auto at = place(one);
        const auto off = off_the_wall(view.scan, c * at.x - s * at.y, s * at.x + c * at.y);
        r.push_back(off ? std::clamp(*off / sigma_of(one[2]), -6.0, 6.0) : 2.0);  // 맞는 벽이 없는 것도 조금은 틀린 것이다
      }
      for (const auto& one : view.floor) r.push_back(std::clamp(place(one).z / sigma_of(one[2]), -6.0, 6.0));
    }
  };
  const auto solve = [&](const CameraModel& from, int iterations) {
    return least_squares({from.fx, from.cx, from.cy, from.roll, from.pitch, from.yaw, from.x, from.y, from.z, 0.0},
                         {0.4 * from.fx, 0.02 * width, 0.02 * width, 10.0 * kDegree, 15.0 * kDegree, 10.0 * kDegree, 0.2, 0.1, 0.3, 0.05}, residuals, iterations);
  };
  std::optional<Solution> best;
  if (near) best = solve(*near, 10);
  else
    for (const double fov : {50.0, 65.0, 80.0, 95.0}) {
      const double focal = 0.5 * width / std::tan(0.5 * fov * kDegree);
      auto one = solve({.width = width, .height = height, .fx = focal, .fy = focal, .cx = 0.5 * (width - 1), .cy = 0.5 * (height - 1), .z = 0.2}, 25);
      if (!best || one.residual < best->residual) best = std::move(one);
    }
  DepthFit out{camera_at(best->found), 0.0, best->residual};
  out.sigma_fov = width / (out.camera.fx * out.camera.fx + 0.25 * width * width) * std::sqrt(best->covariance[0][0]);
  return out;
}

}  // namespace srf_twin
