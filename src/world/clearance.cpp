#include "srf_twin/world/clearance.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "srf_simulator/physics.hpp"

namespace srf_twin {

std::vector<double> clearances(srf_simulator::World& world, const std::string& root, const std::vector<std::array<double, 3>>& poses) {
  constexpr double kReach = 0.06;
  auto& physics = *world.physics();
  auto* m = const_cast<mjModel*>(physics.model());  // 여기서만 쓰고 버리는 모델: 닿기 전의 거리도 접촉으로 받는다
  auto* d = physics.data();
  const auto robot = [&](int g) { return m->geom_group[g] == srf_simulator::kRobotGroup; };
  for (int g = 0; g < m->ngeom; ++g)
    if (!robot(g) && m->geom_type[g] != mjGEOM_PLANE) m->geom_margin[g] = kReach;
  std::vector<double> out;
  for (const auto& [x, y, yaw] : poses) {
    physics.place(root, {x, y, 0.0, {std::cos(yaw / 2), 0.0, 0.0, std::sin(yaw / 2)}});
    mj_fwdPosition(m, d);
    double nearest = kReach;
    for (int i = 0; i < d->ncon; ++i) {
      const auto& c = d->contact[i];
      if (m->geom_type[c.geom1] != mjGEOM_PLANE && m->geom_type[c.geom2] != mjGEOM_PLANE && robot(c.geom1) != robot(c.geom2)) nearest = std::min(nearest, static_cast<double>(c.dist));
    }
    out.push_back(nearest);
  }
  for (int i = 0; i < mjNWARNING; ++i)
    if (d->warning[i].number > 0) throw std::runtime_error(std::string("MuJoCo: ") + mju_warningText(i, d->warning[i].lastinfo));
  return out;
}

}  // namespace srf_twin
