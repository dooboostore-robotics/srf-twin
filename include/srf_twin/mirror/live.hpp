#pragma once
// 살아 있는 복제: 진짜 로봇 (또는 진짜 역할) 의 App 에 붙어 받기만 하면서, 같은 명령을 복제 둘 (맞추기 전 · 후) 에 넣고 차이를 잰다.
//   복제는 진짜의 joint_states 에 적힌 시각까지만 걷는다 — 네트워크가 늦거나 배속이 달라도 차이가 되지 않는다
#include <array>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_simulator/snapshot.hpp"
#include "srf_twin/calibration/fingertip.hpp"
#include "srf_twin/calibration/scan_match.hpp"
#include "srf_twin/mirror/sim_robot.hpp"
#include "srf_twin/track.hpp"

namespace srf_twin {

struct LiveOptions {
  std::function<std::unique_ptr<srf_engine::Context>()> connect;  // 진짜의 App 에 붙는, 받기만 하는 Context
  // 복제 하나를 start (몸의 자리, 월드) 에 세운다. calibrated = 맞춘 물리값 · 거짓이면 보통 값
  std::function<std::unique_ptr<SimRobot>(bool calibrated, const srf_engine::msgs::Pose2D& start)> spawn;
  srf_engine::msgs::Pose2D start;                                 // 붙을 때 진짜가 선 자리 (복제의 월드에서)
  std::vector<std::string> arm_joints, wheel_joints;
  std::vector<std::string> gripper_joints;                        // 첫째에 명령하고, 나머지는 같은 값으로 움직인다
  Fingertip fingertip;                                            // 관절 차례 = arm_joints
  Lidar lidar;
  double reading_period;                                          // s, 모터 상태가 새로 읽히는 주기
};

// 한 복제와 진짜의 차이. 최근 window 초
struct Difference {
  double joint = 0.0;           // rad, 팔 관절 RMS
  double tip = 0.0;             // m, 손끝 중앙값
  double wheel = 0.0;           // rad, 붙은 뒤로 돈 각의 차이 (지금, 큰 쪽)
  double body = 0.0, yaw = 0.0;  // m · rad, 스캔으로 잰 몸 자리와의 차이 (지금)
};

struct LiveState {
  std::string status;                   // 사람이 읽는 한 줄
  bool running = false;                 // 차이가 뜻이 있다
  double time = 0.0;                    // 진짜의 시각
  double behind = 0.0;                  // s, 복제가 뒤처진 몫
  Difference before, after;
};

enum class Shown { After, Before, Mirror };  // 화면에: 맞춘 복제 · 안 맞춘 복제 · 잰 값 그대로 (거울)

class LiveTwin {
 public:
  static constexpr double kWindow = 10.0;
  explicit LiveTwin(LiveOptions options);
  ~LiveTwin();
  LiveTwin(const LiveTwin&) = delete;
  LiveTwin& operator=(const LiveTwin&) = delete;

  [[nodiscard]] LiveState state() const;
  void restart();  // 복제 둘을 진짜의 지금 자리 · 자세에서 다시 시작한다 (오류로 멈춘 뒤에도)
  void show(Shown shown);
  // 그릴 것이 새로 생길 때마다 (복제 스레드, 60 Hz 까지)
  std::function<void(std::vector<srf_simulator::render::Instance>, std::shared_ptr<const srf_simulator::SimulatorSnapshot>)> draw;
  void start();  // draw 를 넣은 뒤에

 private:
  struct Copy;
  struct Event {
    std::optional<srf_engine::msgs::JointState> joints, arm;
    std::optional<srf_engine::msgs::Twist> base;
    std::optional<bool> torque;
    std::optional<srf_engine::msgs::LaserScan> scan;
  };
  void push(Event event);
  void loop();
  void handle(const Event& event);
  void rebuild();
  void compare(const srf_engine::msgs::JointState& joints);
  void redraw();

  LiveOptions options_;
  std::unique_ptr<srf_engine::Context> link_;
  mutable std::mutex mutex_;  // queue_ · state_ · 아래 셋
  std::condition_variable wake_;
  std::deque<Event> queue_;
  LiveState state_;
  Shown shown_ = Shown::After;
  bool restart_ = false, stop_ = false;

  // 복제 스레드만
  std::unique_ptr<Copy> before_, after_;
  std::optional<ScanMatcher> matcher_;
  Track<srf_engine::msgs::LaserScan> first_scans_;
  srf_engine::msgs::Pose2D measured_;  // 붙은 자리에서 본 몸 (스캔)
  std::optional<srf_engine::msgs::JointState> joints_, arm_, compared_;
  bool torque_ = true;
  std::string failed_;  // 복제를 세우거나 걷다 난 오류
  double now_ = 0.0, next_draw_ = 0.0;
  std::thread thread_;
};

}  // namespace srf_twin
