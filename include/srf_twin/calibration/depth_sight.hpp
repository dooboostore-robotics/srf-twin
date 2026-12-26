#pragma once
// 뎁스 눈을 알아낸다: 색 영상의 눈과 화각도 자리도 다르다 (RealSense 는 눈이 따로다). 라이다와 같은 벽을 보니 둘이 맞아떨어지는 화각과 자리를 찾고, 바닥으로 높이와 숙인 각을 안다
//   벽은 곧게 서 있다고 본다. 한 방향만 봐도 옆 벽이나 상자가 있으면 되고, 돌면서 보면 확실해진다
#include <array>
#include <optional>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_twin/calibration/sheet_sight.hpp"

namespace srf_twin {

// 뎁스 한 장과 그때의 스캔
struct DepthView {
  std::vector<std::array<double, 3>> walls, floor;  // u v (px) · 앞으로의 거리 (m)
  srf_engine::msgs::LaserScan scan;
  double rate = 0.0;  // rad/s, 그때 도는 속도
  double late = 0.0;  // s, 뎁스의 시각 − 스캔의 시각
};
// 뎁스에서 곧게 선 것과 바닥을 추린다. 읽을 수 없는 영상이면 nullopt
[[nodiscard]] std::optional<DepthView> depth_view(const srf_engine::msgs::Image& depth, const srf_engine::msgs::LaserScan& scan, double rate);

struct DepthFit {
  CameraModel camera;  // 자리는 라이다에서, z 는 바닥에서
  double sigma_fov = 0.0, residual = 0.0;
};
// near = 앞서 맞춘 것. 없으면 화각을 두루 해 본다
[[nodiscard]] DepthFit fit_depth(const std::vector<DepthView>& views, int width, int height, const std::optional<CameraModel>& near = std::nullopt);

}  // namespace srf_twin
