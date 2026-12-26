#pragma once
// 라이다의 높이와 기운 각: 평평하게 도는 라이다는 제 높이를 알 길이 없다. 사람이 몸을 기울여 주면 라이다가 바닥을 보고, 얼마나 기울었는지는 IMU 의 중력으로 안다
//   네 쪽으로 기울이면 라이다가 비뚤게 달린 것과 몸의 기울기가 갈리고, 어디를 딛고 기울었는지도 나온다. 각을 맞출 필요는 없다: 드는 동안의 스캔마다 식이 하나씩 생긴다
#include <array>
#include <cstddef>
#include <optional>
#include <vector>

#include "srf_engine/msgs.hpp"

namespace srf_twin {

inline constexpr double kTiltEnough = 0.21;  // rad (12°), 이만큼은 기울여야 한다. 사람에게는 15° 라고 한다

struct TiltScan {
  std::size_t way = 0;                    // 앞 0 · 왼 1 · 뒤 2 · 오른 3 이 내려가게
  srf_engine::msgs::Vector3 still, up;    // IMU 가 잰 위쪽 (크기는 상관없다): 바로 서 있을 때 · 이 스캔 때
  srf_engine::msgs::LaserScan scan;
  std::vector<float> before;              // 바로 서 있을 때의 거리 (같은 광선). 이보다 가까워진 것이 바닥이다
};
struct TiltFit {
  double height = 0.0, roll = 0.0, pitch = 0.0;  // 바로 서 있을 때 라이다의 높이 (m) 와 기운 각 (rad)
  std::array<double, 4> feet{};                  // 쪽마다 라이다에서 딛은 곳까지 (m, 그쪽으로 +)
  double sigma_height = 0.0, sigma_tilt = 0.0, sigma_feet = 0.0, residual = 0.0;
  std::array<std::size_t, 4> seen{};             // 쪽마다 바닥이 보인 스캔
  std::size_t scans = 0;                         // 바닥이 보인 스캔. 적으면 (< 10) 믿지 않는다
};
[[nodiscard]] double tilt_between(const srf_engine::msgs::Vector3& still, const srf_engine::msgs::Vector3& up);  // rad
// 쪽 (TiltScan::way) 마다 바닥이 보인 스캔 수. 시킨 쪽 말고 다른 쪽에서 바닥이 보였으면 그쪽으로 기울인 것이다
[[nodiscard]] std::array<std::size_t, 4> floor_sides(const std::vector<TiltScan>& all);
// wheels = 라이다에서 왼 · 오른 바퀴까지 (m, 옆으로). 알면 옆으로 기울일 때 딛는 곳이 거기쯤이라 높이가 갈린다: 모르면 바닥 5 mm 의 물결에도 높이와 딛는 곳이 서로 몇 cm 씩 섞인다
[[nodiscard]] TiltFit fit_tilt(const std::vector<TiltScan>& all, const std::optional<std::array<double, 2>>& wheels = std::nullopt);

}  // namespace srf_twin
