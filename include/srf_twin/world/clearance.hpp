#pragma once
// 세상의 채점 재료: 로봇을 놓았을 때 무엇에 얼마나 가까운가 (진짜 세상과 지도로 만든 세상에서 같은 자리에 놓고 견준다)
#include <array>
#include <string>
#include <vector>

#include "srf_simulator/world.hpp"

namespace srf_twin {

// 자리 (x y yaw) 마다 로봇을 놓고 바닥 아닌 것과의 가장 가까운 거리 (m). 음수 = 겹친 깊이, 0.06 = 그보다 멀다
//   로봇은 먼저 world 에 넣고 한 걸음 걸어 둔다. root = 로봇의 뿌리 몸 이름. 이 뒤로 world 는 쓰지 않는다 (닿기 전의 거리도 접촉으로 받게 바꿔 놓는다)
std::vector<double> clearances(srf_simulator::World& world, const std::string& root, const std::vector<std::array<double, 3>>& poses);

}  // namespace srf_twin
