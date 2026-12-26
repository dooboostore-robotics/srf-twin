#pragma once
// 진짜 로봇과 닿는 자리. 들어오는 것은 감각뿐이다: 스캔 · 영상 · 뎁스 · 관절의 각도 · IMU. 로봇의 설명과 계산 (URDF · TF · camera_info · odom · map) 은 듣지 않는다 — 그것을 재서 알아내려는 것이다
//   context 가 둘이다. link 만 로봇과 이어지고, 거기로 나가는 것은 속도 (drive) 하나다. 받은 것은 이 PC 안의 context 로 옮기고, 계산하는 노드는 모두 거기 산다
//   → 이쪽 노드가 내는 토픽 (tf · map …) 이 로봇에게 갈 길이 없다
#include <QImage>

#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/executor.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/node.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"
#include "srf_twin/real/link_delay.hpp"
#include "srf_twin/real/robot_clock.hpp"

namespace srf_twin {

// 이쪽에서 붙인 좌표계: 로봇이 메시지에 적은 이름은 안 쓴다
inline constexpr const char *kLidarFrame = "lidar", *kCameraFrame = "eye";

[[nodiscard]] QImage picture_of(const srf_engine::msgs::Image& image);  // 색 영상 (jpeg · png · rgb8 · bgr8). 읽을 수 없으면 빈 그림

struct RealRobotOptions {
  srf_engine::net::PeerNetworkOptions network;             // servers = 붙을 로봇 하나. host 는 비운다 (이쪽은 문을 열지 않는다)
  srf_engine::net::PeerNetworkOptions viewers;             // 이 PC 안의 context 를 볼 viz 에게 여는 문 (host · port). host 를 비우면 안 연다 (보통)
  std::string scan_topic = "scan";
  std::string image_topic = "camera/color/image_raw";
  std::string depth_topic = "camera/depth/image_rect_raw";  // 16UC1 (mm). 색 영상과 화각이 달라도 된다
  std::string drive_topic = "cmd_vel_teleop";               // 여기로 속도를 보낸다. 사람의 조종기와 같은 자리라 로봇의 안전 장치 (twist_mux · 비상 정지) 를 다 거친다
};

struct RealState {
  bool connected = false;
  std::string name;                                        // 로봇 App 의 이름
  std::optional<srf_engine::net::ClockOffset> clock;       // 로봇의 시계 − 이 PC 의 시계
  std::optional<double> time;                              // 로봇의 시각 (마지막으로 받은 tf · 관절의)
  std::optional<srf_engine::msgs::Transform> body;         // map 에서 본 라이다: 이쪽 SLAM (LiveWorld) 이 스캔만으로 잡은 것
  std::map<std::string, double> joints;
  std::map<std::string, DelaySummary> delays;              // 토픽마다
};

class RealRobot {
 public:
  explicit RealRobot(RealRobotOptions options);
  ~RealRobot();
  RealRobot(const RealRobot&) = delete;
  RealRobot& operator=(const RealRobot&) = delete;

  [[nodiscard]] RealState state() const;
  [[nodiscard]] const RealRobotOptions& options() const { return options_; }
  // 받은 것이 도는 이 PC 안의 Context: 세상을 만드는 노드를 여기에 둔다
  [[nodiscard]] srf_engine::Context& context() { return *context_; }
  // 로봇과 이어진 Context: 받은 그대로 녹화할 때 (srf::bag::Recorder::start). 여기에 내면 로봇에게 간다 — drive 말고는 내지 않는다
  [[nodiscard]] srf_engine::Context& link() { return *link_; }
  void drive(const srf_engine::msgs::Twist& speed);  // 로봇이 움직인다! 끊기면 로봇이 스스로 선다 (command_timeout)
  // 지금 자리 (화살표) 와 마지막 라이다 점 (빨강) 을 그린다. 자리를 모르면 아무것도 안 그린다
  void add_render_instances(std::vector<srf_simulator::render::Instance>& out) const;

 private:
  struct Topic {
    LinkDelay delay;
    std::function<srf_engine::SubscriptionStats()> stats;
  };
  template <class T>
  void follow(const std::string& topic, srf_engine::QoS qos);
  void arrived(const std::string& topic, double stamp);
  void read_clock();

  RealRobotOptions options_;
  std::shared_ptr<RobotClock> robot_clock_ = std::make_shared<RobotClock>();
  std::unique_ptr<srf_engine::Context> context_;
  std::shared_ptr<srf_engine::Strand> strand_;
  std::unique_ptr<srf_engine::Node> node_;
  srf_tf::Buffer tf_;
  std::unique_ptr<srf_tf::TransformListener> listener_;
  mutable std::mutex mutex_;
  std::map<std::string, Topic> topics_;
  std::optional<srf_engine::net::ClockOffset> clock_;
  std::optional<double> time_;
  std::map<std::string, double> joints_;
  std::shared_ptr<const srf_engine::msgs::LaserScan> scan_;
  std::unique_ptr<srf_engine::Context> link_;  // 맨 먼저 닫는다: 위의 것을 만지는 콜백이 여기서 돈다
};

}  // namespace srf_twin
