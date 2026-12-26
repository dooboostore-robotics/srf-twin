#pragma once
// 재는 곳: 감각 (영상 · 스캔 · 바퀴의 각도) 만으로 이 로봇이 어떻게 생겼는지 알아낸다. 잣대는 A4 의 크기 (box.hpp) 와 줄자뿐이고, 로봇의 설명 (URDF · TF · camera_info) 은 안 본다
//   카메라 = 로봇은 서 있고 사람이 상자를 옮긴다: 화각 · 숙인 각 · 높이, 라이다와의 자리 (같은 상자를 둘이 본다)
//   주행 = 상자는 그대로 두고 로봇이 움직인다: 바퀴의 크기 · 사이, 바퀴 축의 자리 (제자리에서 돌 때 라이다가 그리는 원의 가운데)
//   기울이기 = 사람이 몸을 기울여 준다: 라이다의 높이와 기운 각 (tilt.hpp)
//   한계 = 힘껏 돌아 본다: 바퀴 · 몸이 낼 수 있는 속도. 움직이라고 한 때부터 바퀴가 돌기까지의 늦음은 움직일 때마다 잰다
//   뎁스 눈 = 라이다와 같은 벽을 보는 것으로 (depth_sight.hpp). 서 있을 때마다, 돌면서도
//   자유롭게 몰기 = 지도를 만드는 동안 사람이 모는 대로: SLAM 이 본 움직임과 바퀴가 돈 각을 맞춰 바퀴 · 축을 계속 고친다. 뎁스 눈도 더 본다
//   렌즈의 왜곡은 재지 않는다 (편 영상으로 본다). 라이다의 0° 는 대충 앞이어야 한다 (±20°)
#include <array>
#include <deque>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_twin/calibration/box.hpp"
#include "srf_twin/calibration/depth_sight.hpp"
#include "srf_twin/calibration/sheet_sight.hpp"
#include "srf_twin/calibration/tilt.hpp"
#include "srf_twin/real/real_robot.hpp"

namespace srf_twin {

using srf_engine::msgs::Pose2D;

struct Measured {
  double value = 0.0, sigma = 0.0;
};

// 상자를 줄자로 놓은 자리 하나
struct BoxSpot {
  double distance = 0.0;        // m, 카메라에서
  SheetSight sight;
  CameraModel camera;           // sight.pose 를 낼 때 쓴 카메라
  std::vector<Pose2D> lidar;    // 스캔마다: 라이다에서 본 상자 앞면의 가운데
};
struct CameraFit {
  CameraModel camera;  // 자리 (x y) 와 yaw 는 0: 바닥에서의 높이와 숙인 각만
  double sigma_fov_h = 0.0, sigma_fov_v = 0.0, sigma_pitch = 0.0, sigma_roll = 0.0, sigma_height = 0.0;
  double residual = 0.0;  // 1 쯤이어야 맞다
  std::vector<Pose2D> boxes;  // 자리마다 카메라에서 본 종이
};
// 상자가 정말 그 거리에 있나. 줄자를 안 믿고: 영상에서 작아진 만큼과 라이다에서 멀어진 만큼을 견준다. 자리마다 카메라에서의 거리 (m, 1σ).
//   크기만으로는 화각을, 라이다만으로는 카메라까지의 거리를 모르지만 서로 다른 두 자리면 둘 다 갈린다. 라이다가 본 자리가 둘이 안 되거나 너무 가까우면 (0.2 m) 빈 것
[[nodiscard]] std::vector<Measured> box_distances(const std::vector<BoxSpot>& spots);
[[nodiscard]] bool misplaced(double said, const Measured& found);  // 줄자의 오차로 볼 수 없다
// 어긋난 자리가 하나라도 있으면 줄자 대신 box_distances 로 맞춘다
[[nodiscard]] CameraFit fit_camera(const std::vector<BoxSpot>& spots);
// 스캔에서 상자의 앞면: near (m) 가까이에 있는 폭 18 – 35 cm 의 판판한 토막
[[nodiscard]] std::optional<Pose2D> box_in_scan(const srf_engine::msgs::LaserScan& scan, const Pose2D& near);
// 라이다에서 본 카메라의 자리. 같은 상자를 둘이 본 짝들
struct MountFit {
  Pose2D at;
  double sigma_x = 0.0, sigma_y = 0.0, sigma_yaw = 0.0;
};
[[nodiscard]] MountFit fit_mount(const std::vector<Pose2D>& by_camera, const std::vector<Pose2D>& by_lidar);
// 제자리에서 도는 동안의 라이다의 자리 → 라이다에서 본 바퀴 축의 가운데 (m). 덜 돌았으면 nullopt
[[nodiscard]] std::optional<std::array<double, 2>> fit_axle(const std::vector<Pose2D>& turning);

struct WheelTurn {
  double left = 0.0, right = 0.0;  // rad, 앞으로 구르면 +
};
struct WheelLeg {  // 멈춘 자리에서 다음 멈춘 자리까지
  Pose2D from, to;               // 바퀴 축에서 본 상자 (m, rad). 카메라의 yaw 는 라이다의 앞을 0 으로 본 것
  std::vector<WheelTurn> turns;  // 처음과 끝을 넣어 시각 차례
};
struct WheelFit {
  double left = 0.0, right = 0.0, separation = 0.0, heading = 0.0;  // heading = 로봇이 곧게 가는 쪽에서 본 센서의 앞 (rad)
  double sigma_left = 0.0, sigma_right = 0.0, sigma_separation = 0.0, sigma_heading = 0.0;
  double residual = 0.0;
};
[[nodiscard]] Pose2D roll(const std::vector<WheelTurn>& turns, double left, double right, double separation);  // 처음 자리에서 본 끝 자리
[[nodiscard]] WheelFit fit_wheels(double radius, double separation, const std::vector<WheelLeg>& legs);         // 어림에서 시작한다 (30 % · 15 %)

// 자유롭게 모는 동안의 한 토막: 라이다의 자리 (SLAM, map) 와 그동안 바퀴가 돈 각
struct Walk {
  Pose2D from, to;
  std::vector<WheelTurn> turns;
};
struct WalkFit {
  WheelFit wheels;
  std::array<Measured, 2> axle;  // 라이다에서 본 바퀴 축의 가운데 (m)
};
// known = 앞서 잰 것과 그 σ: 거기서 시작하고, 새로 본 만큼만 옮긴다. 미끄러졌거나 자리를 놓친 토막은 덜 믿는다
[[nodiscard]] Pose2D walked(const Walk& walk, const WalkFit& at);  // 바퀴로 센 라이다의 끝 자리 (map)
[[nodiscard]] WalkFit fit_walks(const WalkFit& known, const std::vector<Walk>& walks);

class Meter {
 public:
  enum class Task { None, Camera, Drive, Tilt, Limit, Free };
  enum class Again { No, More, Slower, OtherWay, NoFloor };  // 기울였는데 못 쓴 까닭: 덜 기울였다 · 너무 빨랐다 · 다른 쪽으로 기울였다 · 바닥이 안 보였다
  struct State {
    int width = 0, height = 0;                 // 영상의 크기
    bool seen = false;                         // 지금 상자가 보인다
    bool placed = false;                       // Camera: 상자가 보이고, 스캔으로 보아 시킨 거리쯤이다
    std::vector<std::array<double, 4>> lines;  // 영상에서 찾은 줄 (px)
    std::optional<Pose2D> box;                 // 카메라에서 본 종이: x 앞, y 왼쪽 (m), theta 비스듬함. 화각을 재기 전에는 어림이다
    std::optional<Pose2D> scan_box;            // 라이다에서 본 상자
    std::map<double, double> moved;            // Camera: 시킨 거리 → 정말 있는 것 같은 거리 (m). 어긋난 자리만 (두 자리째부터 안다)
    std::optional<double> tilt;                // Tilt: 지금 기운 각 (rad). IMU 가 없으면 nullopt
    bool tilted = false;                       // Tilt: 넉넉히 기울였다가 도로 섰다
    bool tight = false;                        // 기울일 쪽에 벽이 가깝다: 바닥이 안 보인다
    Again again = Again::No;                   // Tilt: 방금 기울인 것은 못 썼다. 다시 기울이기 시작하면 No
    bool looking = false;                      // Drive: 이 자리에서 상자를 아직 덜 봤다. 다 볼 때까지 서 있어야 한다
    std::optional<double> forward;             // Drive: 상자로 잰 앞으로 간 거리 (m, 시작한 자리에서)
    std::size_t spots = 0, legs = 0;           // 잰 상자의 자리 · 움직임
    std::size_t walks = 0;                     // Free: 바퀴를 고치는 데 쓴 토막
    // fov_h · fov_v · pitch · roll (rad), height · camera_x · camera_y (m, 라이다에서) · camera_yaw (rad) · axle_x · axle_y (m, 라이다에서) · wheel_left · wheel_right (반지름) · separation (m) · heading (rad)
    // lidar_z (m, 바닥에서) · lidar_roll · lidar_pitch (rad)
    // depth_fov (rad, 뎁스 눈의 가로)
    // speed_max (m/s, 바퀴가 구른) · turn_max (rad/s) · delay (s, 시키고 바퀴가 돌기까지. 오가는 네트워크가 든다)
    std::map<std::string, Measured> values;
    std::optional<CameraModel> camera;         // 잰 카메라: 자리는 라이다에서 (z 는 바닥에서). 정한 자리가 하나라도 있어야 있다
    std::optional<CameraModel> depth;          // 잰 뎁스 눈: 자리는 라이다에서 (z 는 바닥에서). 화각을 2° 안으로 알 때부터
    std::string left_wheel, right_wheel;       // 알아낸 바퀴 관절
  };

  explicit Meter(RealRobot& robot);
  ~Meter();
  Meter(const Meter&) = delete;
  Meter& operator=(const Meter&) = delete;

  [[nodiscard]] State state() const;
  void set(Task task, double distance = 0.0);  // distance = Camera: 사람이 상자를 놓을 거리 (m, 카메라에서), Tilt: 기울이는 쪽 (TiltScan::way), Drive: 움직임의 번호 (forget_leg)
  void placed(double stamp, const Pose2D& lidar);  // Free: 이 스캔 때 라이다의 자리 (LiveWorld::place). 같은 것을 여러 번 줘도 된다
  void commanded(bool moving);  // 로봇에 보내는 속도가 0 이 아닌가 (보낼 때마다)
  bool keep();           // 지금 보이는 상자가 그 거리에 있다. 안 보이거나 거리가 틀리면 false
  void forget_camera();  // 잰 것을 버린다 (주행도: 카메라로 잰 것이다)
  void forget_drive();
  void forget_leg(double way);  // 이 번호의 움직임만 (set). 값은 다시 잴 때까지 남는다
  void forget_limit();
  void forget_tilt();
  // 알아낸 로봇의 몸 (URDF): 바퀴 축 아래 바닥이 뿌리. 주행까지 다 재기 전에는 ""
  [[nodiscard]] std::string urdf() const;

 private:
  using Joints = std::map<std::string, double>;
  struct Rest {  // 바퀴가 멈춰 있던 동안
    std::vector<Pose2D> boxes;
    Joints joints;
    std::optional<Pose2D> body;  // 스캔으로 잡은 라이다의 자리
  };
  struct Leg {
    Pose2D from, to;            // 카메라에서 본 상자
    std::vector<Joints> turns;
    double turned = 0.0;        // rad, 스캔으로 본 돈 각 (감은 것까지)
    double way = 0.0;           // set 의 distance
  };
  void look(const srf_engine::msgs::Image& image);
  void feel(const srf_engine::msgs::Image& depth);
  void measure_depth();
  void scanned(const srf_engine::msgs::LaserScan& scan);
  void leaned(const srf_engine::msgs::Imu& imu);
  void turned(const srf_engine::msgs::JointState& joints);
  void measure_camera(const std::vector<BoxSpot>& spots);
  void measure_drive();
  [[nodiscard]] std::optional<WalkFit> body() const;  // 지금 아는 바퀴와 축. 다 모르면 nullopt
  void clear_drive();

  RealRobot& robot_;
  mutable std::mutex mutex_;
  std::optional<CameraModel> camera_;  // 지금까지 잰 것
  double kept_focal_ = 0.0;            // px, 정한 자리들로만 잰 것. 새 자리의 거리를 이것으로 본다
  MountFit mount_;
  Task task_ = Task::None;
  double distance_ = 0.0;
  std::vector<BoxSpot> spots_;
  std::optional<BoxSpot> last_;         // 지금 보이는 것
  std::vector<Pose2D> lidar_;           // 이 자리의 상자를 스캔마다
  std::optional<Pose2D> last_body_;     // 앞의 스캔 때 라이다의 자리
  srf_engine::msgs::LaserScan scan_;    // 마지막 스캔과 그때 도는 속도 (rad/s)
  double rate_ = 0.0;
  std::optional<DepthView> far_;        // 마지막 뎁스
  std::vector<DepthView> views_;
  std::array<int, 2> depth_size_{};
  std::size_t looked_ = 0;              // 담은 뎁스의 수
  double viewed_ = 0.0;                 // rad, 마지막으로 뎁스를 담은 때의 leg_turned_
  std::vector<Pose2D> spinning_;        // 도는 동안의 라이다의 자리
  double leg_turned_ = 0.0;
  Joints joints_;                       // 마지막 각도들. 관절을 나눠 보내는 로봇도 있다
  std::vector<Joints> turns_;           // 마지막으로 멈춘 뒤
  std::vector<Leg> legs_;
  std::optional<Rest> rest_, resting_;  // 지난번 멈춘 자리 · 지금 멈춰 있는 자리
  std::deque<std::pair<double, WheelTurn>> rolled_;            // Free: 시각 · 바퀴의 각도
  std::optional<std::pair<double, Pose2D>> walk_from_;         // Free: 이 토막을 시작한 때와 자리
  std::vector<Walk> walks_;
  std::optional<WalkFit> before_walks_;                        // Free 를 시작할 때 알던 것
  std::optional<double> first_distance_;
  std::map<std::string, double> rolls_;                        // 바퀴 → 앞으로 구르는 쪽의 부호
  std::deque<std::pair<double, std::array<double, 2>>> speeds_;  // 시각 · 두 바퀴의 각도 (앞 +), 요즘 kWindow 만
  std::optional<std::pair<double, Joints>> ordered_;            // 움직이라고 한 때와 그때의 관절
  std::vector<double> delays_;
  bool commanded_ = false;
  srf_engine::msgs::Vector3 up_, still_;  // 위쪽 (IMU): 지금 (조금 고른 것) · 바로 서 있을 때
  std::size_t leans_ = 0;                 // 이 쪽에서 IMU 를 들은 수
  std::vector<float> before_;             // 바로 서 있을 때의 스캔
  double most_ = 0.0;                     // rad, 이 쪽에서 가장 많이 기운 각
  std::deque<std::pair<double, srf_engine::msgs::Vector3>> leaned_;  // 시각 · 위쪽, 요즘 것
  std::optional<TiltScan> leaning_;       // 그 뒤의 IMU 를 기다리는 스캔
  std::vector<TiltScan> tilts_;
  double settled_x_ = 0.0, settled_at_ = 0.0;                     // 상자가 이 거리에 가만히 있기 시작한 때
  double looked_at_ = 0.0, solved_at_ = 0.0, searched_at_ = 0.0;  // 이 PC 의 시계
  State state_;
  srf_engine::Node node_;  // 맨 먼저 멈춘다
};

}  // namespace srf_twin
