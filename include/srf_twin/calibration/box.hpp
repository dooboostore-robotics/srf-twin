#pragma once
// 잣대 = 상자 하나: 앞면에 A4 한 장 (가로 · 세로로 반 접은 자리를 검게 그은 것) 을 세로로, 아래 변이 바닥에 닿게 붙인다. 크기를 아니 AprilTag 처럼 거리와 방향을 준다
//   화각은 거리를 알아야 갈린다 (정면만 보면 "가까운 것" 과 "크게 보이는 것" 이 같다): 카메라 렌즈에서 종이까지 줄자로 재어 세 자리에 놓는다. 마지막 자리에 둔 채 로봇을 움직인다
#include <array>

namespace srf_twin {

inline constexpr double kPaperLong = 0.297, kPaperShort = 0.210;  // m, A4 (ISO 216)
inline constexpr std::array<double, 3> kBoxSpots{0.5, 1.5, 1.0};  // m, 카메라 렌즈에서 종이까지
inline constexpr double kTape = 0.005;                            // m, 줄자로 놓는 오차 (1σ)
inline constexpr double kBoxDrive = 0.4;                          // m, 마지막 자리의 상자 앞에서 앞뒤로 이만큼 다닌다

}  // namespace srf_twin
