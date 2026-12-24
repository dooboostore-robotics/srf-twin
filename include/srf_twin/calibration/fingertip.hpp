#pragma once
// 잰 관절로 그린 손끝 (몸에서 본 자리)
#include <array>
#include <cstddef>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "srf_simulator/render/scene_renderer.hpp"

namespace srf_twin {

class Fingertip {
 public:
  // urdf_dir = package:// 메시를 찾는 기준 (그 패키지의 urdf/ 폴더), link = 손끝 링크, joints = at() 에 주는 각의 차례
  Fingertip(const std::string& urdf_text, const std::string& urdf_dir, std::string link, std::vector<std::string> joints) : mesh_(urdf_text, urdf_dir), link_(std::move(link)), joints_(std::move(joints)) {}
  [[nodiscard]] std::array<double, 3> at(const std::vector<double>& q) const {
    std::map<std::string, double> joints;
    for (std::size_t i = 0; i < joints_.size(); ++i) joints[joints_[i]] = q[i];
    const auto pose = mesh_.link_pose(link_, {}, joints);
    return {pose.t.x, pose.t.y, pose.t.z};
  }
  [[nodiscard]] const srf_simulator::render::RobotMesh& mesh() const { return mesh_; }

 private:
  srf_simulator::render::RobotMesh mesh_;
  std::string link_;
  std::vector<std::string> joints_;
};

}  // namespace srf_twin
