#pragma once
// 복제가 될 시뮬 로봇. 앱이 자기 로봇 · 세상 · 컨트롤러로 구현한다 (Simulator 하나에 로봇 하나)
//   명령은 진짜와 같은 토픽 (arm_joint_command · cmd_vel) 과 서비스 (arm/set_torque) 로 context() 에 들어간다
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/simulator.hpp"

namespace srf_twin {

class SimRobot {
 public:
  virtual ~SimRobot() = default;
  virtual srf_simulator::Simulator& simulator() = 0;                 // 걸음 (0.01 s) · 시각 · 세상 · 스냅샷. 몸의 자리 = simulator().robot().pose
  virtual srf_engine::Context& context() = 0;                        // 그 로봇의 App
  virtual std::vector<double> arm_position() = 0;                    // 지금 팔 관절 (모터 보드가 보는 값), LiveOptions::arm_joints 차례로 시작한다
  virtual void reset_objects() = 0;                                  // 물체를 처음 자리에 놓는다 (켜고 0.5 초 뒤에 부른다)
  virtual void add_render_instances(std::vector<srf_simulator::render::Instance>& out) = 0;  // 진실 화면
};

}  // namespace srf_twin
