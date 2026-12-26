#pragma once
// 영상에서 상자에 붙인 A4 (세로, 십자) 를 찾는다. 어디쯤 있을지 알고 그 둘레만 본다: 검은 줄 둘의 가운데와 종이의 왼 · 오른 · 위 변을 1 픽셀보다 잘게
//   아래 변은 안 쓴다: 바닥에 깐 흰 종이와 이어져 안 보인다
#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace srf_twin {

struct GrayImage {
  int width = 0, height = 0;
  std::vector<std::uint8_t> pixels;  // width × height
  [[nodiscard]] double at(double u, double v) const;  // 쌍선형. 화소의 가운데가 정수. 밖은 가장자리 값
};

// 카메라: 영상의 값 (px) 과 로봇에 달린 자리 (m, rad. 로봇의 앞이 x, 왼쪽이 y. 각이 모두 0 이면 앞을 똑바로 본다)
struct CameraModel {
  int width = 0, height = 0;
  double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
  std::array<double, 5> distortion{};  // plumb_bob k1 k2 p1 p2 k3
  double x = 0.0, y = 0.0, z = 0.0, roll = 0.0, pitch = 0.0, yaw = 0.0;  // pitch > 0 = 아래를 본다
  bool operator==(const CameraModel&) const = default;
};

// 종이 아래 변의 가운데와 선 방향. 각이 모두 0 이면 로봇의 앞에서 로봇을 똑바로 마주 본다
struct SheetPose {
  double x = 0.0, y = 0.0, z = 0.0, roll = 0.0, pitch = 0.0, yaw = 0.0;
};

// 종이 위의 점 (across: 왼쪽 +, up: 아래 변에서) → 픽셀. 카메라 뒤면 nullopt
[[nodiscard]] std::optional<std::array<double, 2>> project(const CameraModel& camera, const SheetPose& sheet, double across, double up);

struct SheetSight {
  struct Sample {
    double across = 0.0, up = 0.0;          // m, 종이 위의 점
    double u = 0.0, v = 0.0;                // px, 그 점이 놓인 줄이 여기를 지난다 (줄을 따라가는 방향은 모른다)
    double normal_u = 0.0, normal_v = 0.0;  // 줄에 수직인 단위 벡터: 이쪽으로만 잰 것이다
    double weight = 1.0;                    // 1/px: 한 줄의 표본은 서로 비슷하다. 한 줄을 점 둘만큼으로 친다
  };
  std::vector<Sample> samples;
  SheetPose pose;                            // 준 카메라로 본 자리
  std::vector<std::array<double, 4>> lines;  // 찾은 줄 (u0 v0 u1 v1): 화면에 겹쳐 그린다
};

// camera · sheet = 어림. search = 어림에서 이만큼 (px) 까지 찾는다. 십자의 두 줄과 양옆의 변이 다 안 보이면 nullopt
[[nodiscard]] std::optional<SheetSight> find_sheet(const GrayImage& image, const CameraModel& camera, const SheetPose& sheet, double search);

// 화각도 높이도 모르는 카메라로 처음 찾기: 영상을 두루 훑는다. distance = 어림한 거리 (m). pose 는 nominal_camera 로 본 것이다
[[nodiscard]] CameraModel nominal_camera(int width, int height);  // 화각 70°, 바닥 높이 0, 똑바로
[[nodiscard]] std::optional<SheetSight> search_sheet(const GrayImage& image, double distance);

// 찾은 줄에 가장 맞는 종이의 자리 (카메라는 그대로). 종이는 바닥에 똑바로 서 있다고 본다
[[nodiscard]] SheetPose locate_sheet(const CameraModel& camera, const SheetPose& guess, const SheetSight& sight);

}  // namespace srf_twin
