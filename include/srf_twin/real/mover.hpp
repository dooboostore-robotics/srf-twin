#pragma once
// twin 이 진짜 로봇을 움직인다: 지침의 동작마다 어떤 속도를 줄지. 사람이 시작을 눌러야 움직이고, 멈출 까닭이 생기면 서서 다시 누를 때까지 안 움직인다
//   로봇의 크기는 모른다: 라이다에서 kKeepOut 안에 무엇이 있으면 그쪽으로 안 간다. 라이다보다 낮거나 높은 것은 카메라를 잰 뒤에 뎁스로만 본다 (앞쪽)
#include <mutex>
#include <optional>
#include <string>

#include "srf_engine/msgs.hpp"
#include "srf_twin/calibration/sheet_sight.hpp"
#include "srf_twin/real/guide.hpp"

namespace srf_twin {

inline constexpr double kKeepOut = 0.35;     // m, 가는 쪽으로 라이다에서
inline constexpr double kDriveSpeed = 0.12;  // m/s
inline constexpr double kTurnSpeed = 0.4;    // rad/s
inline constexpr double kSteerSpeed = 0.26, kSteerTurn = 0.8;  // m/s · rad/s, 사람이 몰 때의 위쪽: 더 빨리 돌면 지도가 어긋난다
inline constexpr double kFastTurn = 4.0;     // rad/s, 한계를 잴 때 시키는 것: 로봇이 못 낼 만큼. 로봇의 안전 장치가 깎은 것이 답이다

class Mover {
 public:
  struct State {
    bool moving = false;   // 시작을 눌렀고 아직 안 멈췄다
    std::string stopped;   // 왜 섰나 (화면의 글). "" = 사람이 세웠거나 아직 시작 안 했다
  };
  [[nodiscard]] State state() const;
  void start();
  void stop();
  void scanned(const srf_engine::msgs::LaserScan& scan, double wall);
  void looked(const srf_engine::msgs::Image& depth, const CameraModel& camera, double wall);  // camera = 잰 뎁스 눈, 라이다에서
  // 지금 줄 속도. step = 지금의 동작 (없으면 선다), settling = 다 했으니 선다
  // 사람이 몰 때 (LookAround): 시키는 속도에서 막힌 쪽을 뺀다. 까닭은 state().stopped
  [[nodiscard]] srf_engine::msgs::Twist steer(const srf_engine::msgs::Twist& wanted, double wall);
  [[nodiscard]] srf_engine::msgs::Twist command(const GuideStep* step, bool settling, double wall);

 private:
  void halt(std::string why);
  mutable std::mutex mutex_;
  State state_;
  double scanned_at_ = -1e9, looked_at_ = -1e9;
  double ahead_ = 0.0, behind_ = 0.0, around_ = 0.0;  // m, 빈 거리 (스캔)
  double seen_ahead_ = 1e9;                                                       // m, 뎁스로 본 앞 (라이다에서)
};

}  // namespace srf_twin
