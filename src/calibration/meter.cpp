#include "srf_twin/calibration/meter.hpp"

#include <QImage>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <numbers>
#include <utility>

#include "srf_engine/qos.hpp"
#include "srf_twin/calibration/least_squares.hpp"

namespace srf_twin {

namespace {
constexpr double kPi = std::numbers::pi, kDegree = kPi / 180.0;
constexpr double kEvery = 0.1;         // s, 영상을 이보다 자주 보지 않는다
constexpr std::size_t kRestLooks = 8;  // 멈춘 자리마다 이만큼 본다
constexpr std::size_t kScans = 20;     // 상자의 자리마다 스캔 이만큼의 평균
constexpr double kSettled = 1.0;       // s, 상자는 이만큼 가만히 있어야 놓은 것이다
constexpr double kStill = 0.01;        // rad, 관절이 이보다 덜 돌았으면 서 있다
constexpr std::size_t kLeans = 25;     // IMU 를 이만큼 듣고 바로 선 때를 정한다
constexpr double kRoom = 0.8;          // m, 기울일 쪽은 이만큼은 비어 있어야 한다
constexpr double kAround = 0.05;       // s, 스캔의 앞뒤로 이만큼의 IMU
constexpr double kWindow = 0.3;        // s, 속도는 이만큼의 평균
constexpr double kWalk = 0.4, kWalkTurn = 0.8;  // m · rad, 자유롭게 모는 동안 이만큼씩 토막 낸다
constexpr std::size_t kWalks = 150, kViews = 60;  // 요즘 토막 · 뎁스 이만큼만 (한 번 맞추는 데 걸리는 시간)
constexpr double kMoved = 0.3;         // rad, 멈춘 자리 사이에 이만큼은 돌아야 움직인 것이다

double wall() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
double view(int pixels, double focal) { return 2.0 * std::atan(0.5 * pixels / focal); }
double wrap(double angle) { return std::remainder(angle, 2.0 * kPi); }

GrayImage gray_of(const srf_engine::msgs::Image& m) {
  QImage picture = picture_of(m);
  if (picture.isNull()) return {};
  picture = picture.convertToFormat(QImage::Format_Grayscale8);
  GrayImage out{picture.width(), picture.height(), {}};
  out.pixels.reserve(static_cast<std::size_t>(out.width) * static_cast<std::size_t>(out.height));
  for (int y = 0; y < out.height; ++y) out.pixels.insert(out.pixels.end(), picture.constScanLine(y), picture.constScanLine(y) + out.width);
  return out;
}

Pose2D compose(const Pose2D& a, const Pose2D& b) { return {a.x + b.x * std::cos(a.theta) - b.y * std::sin(a.theta), a.y + b.x * std::sin(a.theta) + b.y * std::cos(a.theta), a.theta + b.theta}; }
Pose2D inverse_of(const Pose2D& a) { return {-a.x * std::cos(a.theta) - a.y * std::sin(a.theta), a.x * std::sin(a.theta) - a.y * std::cos(a.theta), -a.theta}; }
Pose2D middle(const std::vector<Pose2D>& all) {
  Pose2D sum;
  for (const auto& one : all) sum.x += one.x, sum.y += one.y, sum.theta += one.theta;
  const double n = static_cast<double>(all.size());
  return {sum.x / n, sum.y / n, sum.theta / n};
}
double largest_change(const std::map<std::string, double>& a, const std::map<std::string, double>& b) {
  double out = 0.0;
  for (const auto& [name, value] : a)
    if (const auto other = b.find(name); other != b.end()) out = std::max(out, std::abs(value - other->second));
  return out;
}
}  // namespace

std::vector<Measured> box_distances(const std::vector<BoxSpot>& spots) {
  // 라이다의 거리 = 카메라까지 + 초점거리 × (종이의 거리 / 그 거리를 낸 초점거리). 직선 하나
  constexpr double kLidar = 0.008;  // m, 라이다가 한 자리에서 치우치는 만큼 (1σ)
  std::vector<double> small, far;
  double low = 1e9, high = -1e9;
  for (const auto& spot : spots) {
    if (spot.lidar.empty()) return {};
    small.push_back(spot.sight.pose.x / spot.camera.fx), far.push_back(middle(spot.lidar).x);
    low = std::min(low, far.back()), high = std::max(high, far.back());
  }
  if (spots.size() < 2 || high - low < 0.2) return {};
  const double n = static_cast<double>(spots.size());
  double mean_small = 0.0, mean_far = 0.0, across = 0.0, both = 0.0;
  for (std::size_t i = 0; i < spots.size(); ++i) mean_small += small[i] / n, mean_far += far[i] / n;
  for (std::size_t i = 0; i < spots.size(); ++i) across += std::pow(small[i] - mean_small, 2), both += (small[i] - mean_small) * (far[i] - mean_far);
  if (across <= 0.0 || both <= 0.0) return {};
  std::vector<Measured> out;
  for (const double one : small) out.push_back({both / across * one, kLidar * one / std::sqrt(across)});
  return out;
}

bool misplaced(double said, const Measured& found) { return std::abs(found.value - said) > std::max(0.02, 2.5 * found.sigma); }

CameraFit fit_camera(const std::vector<BoxSpot>& spots) {
  // 카메라 7 개 (fx fy cx cy roll pitch z) 다음에 자리마다 6 개 (앞 · 옆 · 비스듬함 · 바닥 높이 · 기울기 둘)
  constexpr std::size_t kCamera = 7, kSpot = 6;
  const auto& first = spots.front();
  const CameraModel& seen_by = first.camera;
  // 시작: 첫 자리의 거리로 화각을, 종이 아래 변의 높이로 카메라의 높이를 어림한다
  const auto found = box_distances(spots);
  bool tape = true;
  for (std::size_t i = 0; i < found.size(); ++i) tape = tape && !misplaced(spots[i].distance, found[i]);
  const double focal = seen_by.fx * (tape ? first.distance : found.front().value) / first.sight.pose.x, height = seen_by.z - first.sight.pose.z;
  std::vector<double> start{focal, focal, 0.5 * (seen_by.width - 1), 0.5 * (seen_by.height - 1), 0.0, 0.0, height};
  std::vector<double> spread{0.3 * focal, 0.3 * focal, 0.03 * seen_by.width, 0.03 * seen_by.width, 10.0 * kDegree, 15.0 * kDegree, 0.3};
  for (std::size_t i = 0; i < spots.size(); ++i) {
    const auto& spot = spots[i];
    start.insert(start.end(), {tape ? spot.distance : found[i].value, spot.sight.pose.y, spot.sight.pose.yaw, 0.0, 0.0, 0.0});
    spread.insert(spread.end(), {tape ? kTape : found[i].sigma, 0.1, 10.0 * kDegree, 0.002, 0.5 * kDegree, 0.5 * kDegree});
  }
  const auto camera_at = [&](const std::vector<double>& p) { return CameraModel{.width = seen_by.width, .height = seen_by.height, .fx = p[0], .fy = p[1], .cx = p[2], .cy = p[3], .z = p[6], .roll = p[4], .pitch = p[5]}; };
  const auto solved = least_squares(start, spread, [&](const std::vector<double>& p, std::vector<double>& r) {
    const auto camera = camera_at(p);
    r.push_back((p[0] / p[1] - 1.0) / 0.005);  // 화소는 네모반듯하다
    for (std::size_t i = 0; i < spots.size(); ++i) {
      const double* q = &p[kCamera + i * kSpot];
      const SheetPose sheet{q[0], q[1], q[3], q[4], q[5], q[2]};
      for (const auto& one : spots[i].sight.samples) {
        const auto pixel = project(camera, sheet, one.across, one.up);
        r.push_back(pixel ? one.weight * (((*pixel)[0] - one.u) * one.normal_u + ((*pixel)[1] - one.v) * one.normal_v) : 100.0);
      }
    }
  }, 30);
  CameraFit out;
  out.camera = camera_at(solved.found);
  const auto sigma = [&](std::size_t i) { return std::sqrt(solved.covariance[i][i]); };
  const auto fov_sigma = [](int pixels, double f, double s) { return pixels / (f * f + 0.25 * pixels * pixels) * s; };
  out.sigma_fov_h = fov_sigma(out.camera.width, out.camera.fx, sigma(0)), out.sigma_fov_v = fov_sigma(out.camera.height, out.camera.fy, sigma(1));
  out.sigma_roll = sigma(4), out.sigma_pitch = sigma(5), out.sigma_height = sigma(6), out.residual = solved.residual;
  for (std::size_t i = 0; i < spots.size(); ++i) out.boxes.push_back({solved.found[kCamera + i * kSpot], solved.found[kCamera + i * kSpot + 1], solved.found[kCamera + i * kSpot + 2]});
  return out;
}

std::optional<Pose2D> box_in_scan(const srf_engine::msgs::LaserScan& scan, const Pose2D& near) {
  std::vector<std::vector<std::array<double, 2>>> pieces(1);  // 이어진 점들
  const std::size_t n = scan.ranges.size();
  std::optional<double> before;
  for (std::size_t k = 0; k < n; ++k) {
    const std::size_t i = (k + n / 2) % n;  // 뒤 (180°) 에서 끊는다: 앞의 상자가 둘로 갈리지 않게
    const double range = scan.ranges[i], a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const bool good = std::isfinite(range) && range >= scan.range_min && range <= scan.range_max;
    if (!good || (before && std::abs(range - *before) > 0.06)) pieces.emplace_back();
    before = good ? std::optional<double>(range) : std::nullopt;
    if (good) pieces.back().push_back({range * std::cos(a), range * std::sin(a)});
  }
  std::optional<Pose2D> best;
  double best_away = 0.4;
  for (const auto& piece : pieces) {
    if (piece.size() < 4) continue;
    double mx = 0.0, my = 0.0, xx = 0.0, xy = 0.0, yy = 0.0;
    for (const auto& p : piece) mx += p[0], my += p[1];
    mx /= static_cast<double>(piece.size()), my /= static_cast<double>(piece.size());
    for (const auto& p : piece) xx += (p[0] - mx) * (p[0] - mx), xy += (p[0] - mx) * (p[1] - my), yy += (p[1] - my) * (p[1] - my);
    const double along = 0.5 * std::atan2(2.0 * xy, xx - yy), c = std::cos(along), s = std::sin(along);
    double low = 1e9, high = -1e9, off = 0.0;
    for (const auto& p : piece) {
      const double t = c * (p[0] - mx) + s * (p[1] - my);
      low = std::min(low, t), high = std::max(high, t), off += std::pow(-s * (p[0] - mx) + c * (p[1] - my), 2);
    }
    const double width = high - low, away = std::hypot(mx - near.x, my - near.y);
    if (width < 0.14 || width > 0.35 || std::sqrt(off / static_cast<double>(piece.size())) > 0.02 || away > best_away) continue;  // 점은 가장자리까지 안 닿는다
    const double t = 0.5 * (low + high);
    best = Pose2D{mx + t * c, my + t * s, std::remainder(along - 0.5 * kPi, kPi)}, best_away = away;
  }
  return best;
}

MountFit fit_mount(const std::vector<Pose2D>& by_camera, const std::vector<Pose2D>& by_lidar) {
  const auto solved = least_squares({0.0, 0.0, 0.0}, {0.3, 0.2, 20.0 * kDegree}, [&](const std::vector<double>& p, std::vector<double>& r) {
    for (std::size_t i = 0; i < by_camera.size(); ++i) {
      const Pose2D at = compose({p[0], p[1], p[2]}, by_camera[i]);
      r.push_back((at.x - by_lidar[i].x) / 0.008), r.push_back((at.y - by_lidar[i].y) / 0.01);
    }
  });
  const auto sigma = [&](std::size_t i) { return std::sqrt(solved.covariance[i][i]); };
  return {{solved.found[0], solved.found[1], solved.found[2]}, sigma(0), sigma(1), sigma(2)};
}

std::optional<std::array<double, 2>> fit_axle(const std::vector<Pose2D>& turning) {
  if (turning.size() < 20) return std::nullopt;
  double low = turning.front().theta, high = low;
  for (const auto& one : turning) low = std::min(low, one.theta), high = std::max(high, one.theta);
  if (high - low < kPi) return std::nullopt;
  // 축의 자리 (세상) = 라이다의 자리 + R(θ)·o 가 늘 같다
  const auto solved = least_squares({turning.front().x, turning.front().y, 0.0, 0.0}, {1.0, 1.0, 0.3, 0.2}, [&](const std::vector<double>& p, std::vector<double>& r) {
    for (const auto& one : turning) {
      const double c = std::cos(one.theta), s = std::sin(one.theta);
      r.push_back((one.x + c * p[2] - s * p[3] - p[0]) / 0.02), r.push_back((one.y + s * p[2] + c * p[3] - p[1]) / 0.02);
    }
  });
  return std::array{solved.found[2], solved.found[3]};
}

Pose2D roll(const std::vector<WheelTurn>& turns, double left, double right, double separation) {
  Pose2D at;
  for (std::size_t i = 1; i < turns.size(); ++i) {
    const double l = left * (turns[i].left - turns[i - 1].left), r = right * (turns[i].right - turns[i - 1].right), turn = (r - l) / separation;
    at.x += 0.5 * (l + r) * std::cos(at.theta + 0.5 * turn), at.y += 0.5 * (l + r) * std::sin(at.theta + 0.5 * turn), at.theta += turn;
  }
  return at;
}

WheelFit fit_wheels(double radius, double separation, const std::vector<WheelLeg>& legs) {
  const auto solved = least_squares({radius, radius, separation, 0.0}, {0.3 * radius, 0.3 * radius, 0.15 * separation, 10.0 * kDegree}, [&](const std::vector<double>& p, std::vector<double>& r) {
    r.push_back((p[0] / p[1] - 1.0) / 0.05);  // 두 바퀴는 같은 물건이다
    for (const auto& leg : legs) {
      const Pose2D turn{0.0, 0.0, p[3]}, from = compose(turn, leg.from), to = compose(turn, leg.to);
      const Pose2D moved = roll(leg.turns, p[0], p[1], p[2]), expected = compose(inverse_of(moved), from);
      const double range = std::hypot(to.x, to.y), gone = std::hypot(moved.x, moved.y), spun = std::abs(moved.theta);
      // 상자의 방향 (bearing) 은 잘 알고, 거리는 1 % 쯤, 정면으로 본 종이의 비스듬함은 거의 모른다. 바퀴는 간 거리의 0.5 % · 돈 각의 0.3 % 쯤 미끄러진다
      r.push_back((std::hypot(expected.x, expected.y) - range) / std::hypot(0.004, 0.01 * range, 0.005 * gone));
      r.push_back(wrap(std::atan2(expected.y, expected.x) - std::atan2(to.y, to.x)) / std::hypot(0.15 * kDegree, 0.003 * spun, 0.005 * gone));
      r.push_back(wrap(expected.theta - to.theta) / (5.0 * kDegree));
    }
  }, 20);
  const auto sigma = [&](std::size_t i) { return std::sqrt(solved.covariance[i][i]); };
  return {solved.found[0], solved.found[1], solved.found[2], solved.found[3], sigma(0), sigma(1), sigma(2), sigma(3), solved.residual};
}

Pose2D walked(const Walk& walk, const WalkFit& at) {
  const Pose2D axle{at.axle[0].value, at.axle[1].value, -at.wheels.heading};  // 라이다에서 본 로봇: 가운데와 곧게 가는 쪽
  return compose(compose(compose(walk.from, axle), roll(walk.turns, at.wheels.left, at.wheels.right, at.wheels.separation)), inverse_of(axle));
}

WalkFit fit_walks(const WalkFit& known, const std::vector<Walk>& walks) {
  const auto& w = known.wheels;
  const auto fit_at = [&](const std::vector<double>& p) {
    WalkFit out = known;
    out.wheels.left = p[0], out.wheels.right = p[1], out.wheels.separation = p[2], out.wheels.heading = p[3], out.axle[0].value = p[4], out.axle[1].value = p[5];
    return out;
  };
  const auto solved = least_squares({w.left, w.right, w.separation, w.heading, known.axle[0].value, known.axle[1].value}, {w.sigma_left, w.sigma_right, w.sigma_separation, w.sigma_heading, known.axle[0].sigma, known.axle[1].sigma}, [&](const std::vector<double>& p, std::vector<double>& r) {
    const auto at = fit_at(p);
    for (const auto& walk : walks) {
      const Pose2D there = walked(walk, at);
      const double gone = std::hypot(walk.to.x - walk.from.x, walk.to.y - walk.from.y), spun = std::abs(roll(walk.turns, w.left, w.right, w.separation).theta);
      const double off = std::hypot(0.012, 0.01 * gone);  // SLAM 이 한 자리에서 흔들리는 만큼과 미끄러짐
      r.push_back((there.x - walk.to.x) / off), r.push_back((there.y - walk.to.y) / off);
      r.push_back(wrap(there.theta - walk.to.theta) / std::hypot(0.5 * kDegree, 0.005 * spun));
    }
  }, 8);
  const auto sigma = [&](std::size_t i) { return std::sqrt(solved.covariance[i][i]) * std::max(1.0, solved.residual); };
  WalkFit out = fit_at(solved.found);
  out.wheels.sigma_left = sigma(0), out.wheels.sigma_right = sigma(1), out.wheels.sigma_separation = sigma(2), out.wheels.sigma_heading = sigma(3), out.wheels.residual = solved.residual;
  out.axle[0].sigma = sigma(4), out.axle[1].sigma = sigma(5);
  return out;
}

Meter::Meter(RealRobot& robot) : robot_(robot), node_(robot.context(), "twin_calibration") {
  node_.subscribe<srf_engine::msgs::JointState>(srf_engine::JOINT_STATES_TOPIC_NAME, [this](const auto& m) { turned(m); });
  for (const char* topic : {"imu", "imu/data"}) node_.subscribe<srf_engine::msgs::Imu>(topic, [this](const auto& m) { leaned(m); }, srf_engine::QOS_SENSOR_DATA);
  node_.subscribe<srf_engine::msgs::LaserScan>(robot.options().scan_topic, [this](const auto& m) { scanned(m); }, srf_engine::QOS_SENSOR_DATA);
  node_.subscribe<srf_engine::msgs::Image>(robot.options().depth_topic, [this](const auto& m) { feel(m); }, srf_engine::QOS_SENSOR_DATA);
  node_.subscribe<srf_engine::msgs::Image>(robot.options().image_topic, [this](const auto& m) { look(m); }, srf_engine::QOS_SENSOR_DATA);
}

Meter::~Meter() { node_.shutdown(); }

Meter::State Meter::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  State out = state_;
  out.looking = task_ == Task::Drive && (!resting_ || resting_->boxes.size() < kRestLooks);
  if (wall() - looked_at_ > 1.0) out.seen = out.placed = false, out.lines.clear(), out.box.reset(), out.scan_box.reset();  // 영상이 끊겼거나 재는 때가 아니다
  if (!spots_.empty() && camera_) out.camera = camera_, out.camera->x = mount_.at.x, out.camera->y = mount_.at.y, out.camera->yaw = mount_.at.theta;
  return out;
}

void Meter::set(Task task, double distance) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (task == task_ && distance == distance_) return;
  if (task == Task::Drive && task_ == Task::Drive) {  // 이어지는 움직임
    distance_ = distance;
    return;
  }
  if (task == Task::Drive) rest_.reset(), resting_.reset(), turns_.clear(), spinning_.clear(), first_distance_.reset(), leg_turned_ = 0.0;  // 그동안 상자나 로봇을 옮겼을 수 있다
  last_.reset(), state_.seen = false, state_.lines.clear(), state_.box.reset(), state_.scan_box.reset();  // 앞 일의 어림 카메라를 끌고 가지 않는다
  if (task == Task::Tilt) up_ = {}, leans_ = 0, leaned_.clear(), leaning_.reset(), before_.clear(), most_ = 0.0, std::erase_if(tilts_, [distance](const TiltScan& one) { return one.way == static_cast<std::size_t>(distance); });
  if (task == Task::Free) rolled_.clear(), walk_from_.reset(), walks_.clear(), state_.walks = 0, before_walks_ = body(), last_body_.reset(), leg_turned_ = 0.0;
  speeds_.clear(), state_.tilt.reset(), state_.tilted = state_.tight = false, state_.again = Again::No;
  state_.placed = false, task_ = task, distance_ = distance, viewed_ = 0.0, lidar_.clear();
}

bool Meter::keep() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (task_ != Task::Camera || !last_ || !state_.placed || wall() - looked_at_ > 1.0) return false;
  std::erase_if(spots_, [this](const BoxSpot& spot) { return spot.distance == distance_; });
  last_->lidar = lidar_;
  spots_.push_back(*last_), state_.spots = spots_.size();
  const double before = kept_focal_;
  measure_camera(spots_), kept_focal_ = camera_->fx;
  if (!legs_.empty() && before > 0.0) {  // 한 자리만 다시 쟀다: 그 전의 눈으로 본 거리들을 새 눈으로 (앞으로의 거리는 초점거리에 비례한다)
    for (auto& leg : legs_) leg.from.x *= kept_focal_ / before, leg.to.x *= kept_focal_ / before;
    measure_drive();
  }
  if (far_) views_.push_back(*far_), measure_depth();
  return true;
}

void Meter::clear_drive() {
  rest_.reset(), resting_.reset(), turns_.clear(), legs_.clear(), spinning_.clear(), delays_.clear(), leg_turned_ = 0.0, first_distance_.reset(), last_body_.reset();
  state_.legs = 0, state_.forward.reset(), state_.left_wheel.clear(), state_.right_wheel.clear();
  for (const char* name : {"wheel_left", "wheel_right", "separation", "heading", "axle_x", "axle_y", "speed_max", "turn_max", "delay"}) state_.values.erase(name);
}

void Meter::forget_limit() {
  std::lock_guard<std::mutex> lock(mutex_);
  speeds_.clear();
  for (const char* name : {"speed_max", "turn_max"}) state_.values.erase(name);
}

std::optional<WalkFit> Meter::body() const {
  const auto& v = state_.values;
  for (const char* name : {"wheel_left", "wheel_right", "separation", "heading", "axle_x", "axle_y"}) if (!v.contains(name)) return std::nullopt;
  if (state_.left_wheel.empty() || state_.right_wheel.empty()) return std::nullopt;
  const auto &l = v.at("wheel_left"), &r = v.at("wheel_right"), &s = v.at("separation"), &h = v.at("heading");
  return WalkFit{{l.value, r.value, s.value, h.value, l.sigma, r.sigma, s.sigma, h.sigma, 0.0}, {v.at("axle_x"), v.at("axle_y")}};
}

void Meter::placed(double stamp, const Pose2D& lidar) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (task_ != Task::Free || !before_walks_ || rolled_.empty() || rolled_.back().first < stamp || rolled_.front().first > stamp) return;  // 그때까지의 바퀴가 아직 안 왔다: 다음에 또 준다
  if (walk_from_ && stamp <= walk_from_->first) return;
  const auto at = [&](double when) {
    const auto after = std::lower_bound(rolled_.begin(), rolled_.end(), when, [](const auto& one, double t) { return one.first < t; });
    if (after == rolled_.begin()) return after->second;
    const auto& [t0, a] = *(after - 1);
    const double k = (when - t0) / (after->first - t0);
    return WheelTurn{a.left + k * (after->second.left - a.left), a.right + k * (after->second.right - a.right)};
  };
  const auto start = [&] {
    walk_from_.emplace(stamp, lidar);
    while (rolled_.size() > 2 && rolled_[1].first < stamp) rolled_.pop_front();
  };
  if (!walk_from_ || walk_from_->first < rolled_.front().first) return start();
  Walk walk{walk_from_->second, lidar, {at(walk_from_->first)}};
  const auto far = [](const WheelTurn& a, const WheelTurn& b) { return std::max(std::abs(a.left - b.left), std::abs(a.right - b.right)); };
  for (const auto& [t, turn] : rolled_)
    if (t > walk_from_->first && t < stamp && far(turn, walk.turns.back()) > 0.05) walk.turns.push_back(turn);
  walk.turns.push_back(at(stamp));
  const auto known = body().value_or(*before_walks_);
  const Pose2D moved = roll(walk.turns, known.wheels.left, known.wheels.right, known.wheels.separation), there = walked(walk, known);
  const double gone = std::hypot(moved.x, moved.y), off = std::hypot(there.x - lidar.x, there.y - lidar.y), twist = std::abs(wrap(there.theta - lidar.theta));
  if (off > 0.1 + 0.1 * gone || twist > 10.0 * kDegree + 0.1 * std::abs(moved.theta)) return start();  // 바퀴가 모르는 움직임: 들어 옮겼거나 (자리를 놓쳤다 찾았거나) 지도가 고쳐졌다
  if (walk.turns.size() == 2 && far(walk.turns[0], walk.turns[1]) < 0.02) return start();  // 서 있었다
  if (gone < kWalk && std::abs(moved.theta) < kWalkTurn) return;
  walks_.push_back(std::move(walk)), ++state_.walks;
  if (walks_.size() > kWalks) walks_.erase(walks_.begin());
  start();
  if (state_.walks % 5 != 0) return;
  const auto fit = fit_walks(*before_walks_, walks_);
  auto& values = state_.values;
  const auto& w = fit.wheels;
  values["wheel_left"] = {w.left, w.sigma_left}, values["wheel_right"] = {w.right, w.sigma_right}, values["separation"] = {w.separation, w.sigma_separation}, values["heading"] = {w.heading, w.sigma_heading};
  values["axle_x"] = fit.axle[0], values["axle_y"] = fit.axle[1];
}

void Meter::commanded(bool moving) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (moving && !commanded_ && (task_ == Task::Drive || task_ == Task::Limit) && !joints_.empty()) ordered_.emplace(wall(), joints_);
  if (!moving) ordered_.reset();
  commanded_ = moving;
}

void Meter::forget_drive() {
  std::lock_guard<std::mutex> lock(mutex_);
  clear_drive();
}

void Meter::forget_camera() {
  std::lock_guard<std::mutex> lock(mutex_);
  clear_drive();
  spots_.clear(), tilts_.clear(), views_.clear(), far_.reset(), last_.reset(), lidar_.clear(), camera_.reset(), mount_ = {}, kept_focal_ = 0.0;
  state_ = {};
}

void Meter::scanned(const srf_engine::msgs::LaserScan& scan) {
  const auto body = robot_.state().body;
  std::lock_guard<std::mutex> lock(mutex_);
  const double passed = scan.header.stamp - scan_.header.stamp;
  scan_ = scan, rate_ = 0.0;
  if (task_ == Task::Camera && last_ && state_.seen) {
    state_.scan_box = box_in_scan(scan, {distance_, state_.box ? state_.box->y : 0.0, 0.0});
    if (state_.scan_box && !lidar_.empty() && std::hypot(state_.scan_box->x - middle(lidar_).x, state_.scan_box->y - middle(lidar_).y) > 0.02) lidar_.clear();  // 옮기는 중이다
    if (state_.scan_box) lidar_.push_back(*state_.scan_box);
    if (lidar_.size() > kScans) lidar_.erase(lidar_.begin());
  }
  if (task_ == Task::Tilt && leans_ >= kLeans) {
    if (before_.empty() || (most_ < 0.1 && state_.tilt && *state_.tilt < 0.03)) {  // 아직 바로 서 있다
      before_ = scan.ranges;
      std::size_t near = 0;  // 기울일 쪽 ±20° 에 가까운 것: 바닥보다 먼저 보인다
      for (std::size_t i = 0; i < scan.ranges.size(); ++i)
        if (std::abs(std::remainder(scan.angle_min + static_cast<double>(i) * scan.angle_increment - distance_ * 0.5 * std::numbers::pi, 2.0 * std::numbers::pi)) < 20.0 * kDegree && scan.ranges[i] >= scan.range_min && scan.ranges[i] < kRoom) ++near;
      state_.tight = near > 5;
    }
    else if (!leaning_ && state_.tilt && *state_.tilt > 0.1 && tilts_.size() < 400) leaning_ = TiltScan{static_cast<std::size_t>(distance_), still_, {}, scan, before_};
  }
  if (!body || (task_ != Task::Drive && task_ != Task::Free)) return;
  Pose2D now{body->translation.x, body->translation.y, 2.0 * std::atan2(body->rotation.z, body->rotation.w)};
  if (last_body_) {
    const double turn = wrap(now.theta - last_body_->theta);
    now.theta = last_body_->theta + turn, leg_turned_ += turn;  // 감은 것까지
    if (passed > 0.0 && passed < 0.5) rate_ = turn / passed;
    if (task_ == Task::Drive && std::abs(turn) > 1.0 * kDegree && spinning_.size() < 400) spinning_.push_back(now);
  }
  last_body_ = now;
}

void Meter::leaned(const srf_engine::msgs::Imu& imu) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (task_ != Task::Tilt) return;
  const auto& now = imu.linear_acceleration;
  const double fresh = leans_ < kLeans ? 1.0 / static_cast<double>(leans_ + 1) : 0.2;  // 손의 떨림을 고른다 (50 Hz 에서 0.1 s 쯤)
  up_ = {up_.x + fresh * (now.x - up_.x), up_.y + fresh * (now.y - up_.y), up_.z + fresh * (now.z - up_.z)};
  if (++leans_ <= kLeans) {
    still_ = up_;
    return;
  }
  leaned_.push_back({imu.header.stamp, now});
  if (leaned_.size() > 60) leaned_.pop_front();
  if (leaning_ && imu.header.stamp > leaning_->scan.header.stamp + kAround) {  // 스캔의 앞뒤를 고르게 평균한다: 한쪽만 보면 기우는 동안 각이 늦는다
    int count = 0;
    for (const auto& [stamp, up] : leaned_)
      if (std::abs(stamp - leaning_->scan.header.stamp) <= kAround) leaning_->up.x += up.x, leaning_->up.y += up.y, leaning_->up.z += up.z, ++count;
    if (count >= 3) tilts_.push_back(std::move(*leaning_));
    leaning_.reset();
  }
  state_.tilt = tilt_between(still_, up_), most_ = std::max(most_, *state_.tilt);
  if (*state_.tilt > 0.1) state_.again = Again::No;
  if (state_.tilted || most_ < 0.1 || *state_.tilt > 0.05) return;
  if (most_ < kTiltEnough) {
    state_.again = Again::More, most_ = 0.0;
    return;
  }
  std::optional<std::array<double, 2>> wheels;
  if (const auto wide = state_.values.find("separation"), aside = state_.values.find("axle_y"); wide != state_.values.end() && aside != state_.values.end())
    wheels = {0.5 * wide->second.value + aside->second.value, 0.5 * wide->second.value - aside->second.value};
  const auto fit = fit_tilt(tilts_, wheels);
  if (const auto way = static_cast<std::size_t>(distance_); fit.seen[way] < 5) {  // 바닥을 못 봤다: 이쪽은 다시
    std::vector<TiltScan> mine;
    std::copy_if(tilts_.begin(), tilts_.end(), std::back_inserter(mine), [way](const TiltScan& one) { return one.way == way; });
    const auto sides = floor_sides(mine);
    const auto leaned = std::count_if(mine.begin(), mine.end(), [](const TiltScan& one) { return tilt_between(one.still, one.up) > 0.12; });
    state_.again = state_.tight ? Again::NoFloor : *std::max_element(sides.begin(), sides.end()) > std::max<std::size_t>(1, 2 * sides[way]) ? Again::OtherWay : leaned < 5 ? Again::Slower : Again::NoFloor;
    std::erase_if(tilts_, [way](const TiltScan& one) { return one.way == way; });
    leans_ = 0, before_.clear(), leaning_.reset(), most_ = 0.0;
    return;
  }
  state_.tilted = true;
  if (fit.scans < 10) return;
  state_.values["lidar_z"] = {fit.height, fit.sigma_height}, state_.values["lidar_roll"] = {fit.roll, fit.sigma_tilt}, state_.values["lidar_pitch"] = {fit.pitch, fit.sigma_tilt};
  const double wide = 2.0 * fit.sigma_feet;  // 딛는 곳에서 딛는 곳까지. 높이가 틀리면 양쪽이 같이 틀린다
  if (wide < 0.08) state_.values["base_length"] = {fit.feet[0] + fit.feet[2], wide}, state_.values["base_width"] = {fit.feet[1] + fit.feet[3], wide};
}

void Meter::forget_leg(double way) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::erase_if(legs_, [way](const Leg& leg) { return leg.way == way; });
  state_.legs = legs_.size();
}

void Meter::forget_tilt() {
  std::lock_guard<std::mutex> lock(mutex_);
  tilts_.clear();
  for (const char* name : {"lidar_z", "lidar_roll", "lidar_pitch", "base_length", "base_width"}) state_.values.erase(name);
}

void Meter::feel(const srf_engine::msgs::Image& depth) {
  std::lock_guard<std::mutex> lock(mutex_);
  if ((task_ != Task::Camera && task_ != Task::Drive && task_ != Task::Free) || std::abs(depth.header.stamp - scan_.header.stamp) > 0.2) return;
  far_ = depth_view(depth, scan_, rate_), depth_size_ = {static_cast<int>(depth.width), static_cast<int>(depth.height)};
  if (!far_ || task_ == Task::Camera || std::abs(leg_turned_ - viewed_) < 15.0 * kDegree || (task_ == Task::Drive && views_.size() >= 40)) return;
  viewed_ = leg_turned_, views_.push_back(*far_), ++looked_;
  if (views_.size() > kViews) views_.erase(views_.begin());
  if (looked_ % (task_ == Task::Free ? 8 : 4) == 0) measure_depth();
}

void Meter::measure_depth() {
  const auto fit = fit_depth(views_, depth_size_[0], depth_size_[1], state_.depth);
  state_.values["depth_fov"] = {view(depth_size_[0], fit.camera.fx), fit.sigma_fov};
  if (fit.sigma_fov < 2.0 * kDegree && fit.residual < 2.0) state_.depth = fit.camera;
}

void Meter::turned(const srf_engine::msgs::JointState& joints) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (task_ != Task::Drive && task_ != Task::Limit && task_ != Task::Free) return;
  Joints& now = joints_;
  for (std::size_t i = 0; i < std::min(joints.name.size(), joints.position.size()); ++i) now[joints.name[i]] = joints.position[i];
  if (now.empty()) return;
  if (ordered_ && largest_change(now, ordered_->second) > kStill) {
    delays_.push_back(wall() - ordered_->first), ordered_.reset();
    auto sorted = delays_;
    std::sort(sorted.begin(), sorted.end());
    state_.values["delay"] = {sorted[sorted.size() / 2], sorted.size() > 1 ? 0.5 * (sorted.back() - sorted.front()) : 0.5 * sorted[0]};
  }
  if (task_ == Task::Free) {
    const auto left = now.find(state_.left_wheel), right = now.find(state_.right_wheel);
    const double stamp = joints.header.stamp;
    if (left == now.end() || right == now.end()) return;
    if (!rolled_.empty() && stamp < rolled_.back().first) rolled_.clear(), walk_from_.reset();  // 로봇을 다시 켰다
    if (!rolled_.empty() && stamp == rolled_.back().first) return;
    rolled_.emplace_back(stamp, WheelTurn{rolls_[state_.left_wheel] * left->second, rolls_[state_.right_wheel] * right->second});
    if (rolled_.size() > 20000) rolled_.pop_front();
    return;
  }
  if (task_ == Task::Limit) {
    const auto left = now.find(state_.left_wheel), right = now.find(state_.right_wheel);
    const auto separation = state_.values.find("separation");
    if (left == now.end() || right == now.end() || separation == state_.values.end()) return;  // 몸을 아직 모른다
    const double stamp = joints.header.stamp;
    if (!speeds_.empty() && stamp <= speeds_.back().first) return;
    speeds_.push_back({stamp, {rolls_[state_.left_wheel] * left->second * state_.values["wheel_left"].value, rolls_[state_.right_wheel] * right->second * state_.values["wheel_right"].value}});
    while (speeds_.size() > 2 && stamp - speeds_[1].first >= kWindow) speeds_.pop_front();
    const double passed = stamp - speeds_.front().first;
    if (passed < kWindow) return;
    const double l = (speeds_.back().second[0] - speeds_.front().second[0]) / passed, r = (speeds_.back().second[1] - speeds_.front().second[1]) / passed;
    const auto keep = [&](const char* name, double value, const char* from) {
      auto& best = state_.values[name];
      const auto& size = state_.values[from];
      if (value > best.value) best = {value, value * size.sigma / size.value};
    };
    keep("speed_max", std::max(std::abs(l), std::abs(r)), "wheel_left"), keep("turn_max", std::abs(r - l) / separation->second.value, "separation");
    return;
  }
  if (resting_ && largest_change(now, resting_->joints) > kStill) resting_.reset();
  if (!resting_) resting_ = Rest{{}, now, {}};
  if (turns_.empty() || largest_change(now, turns_.back()) > kStill) turns_.push_back(now);
}

void Meter::look(const srf_engine::msgs::Image& image) {
  std::lock_guard<std::mutex> lock(mutex_);
  const double now = wall();
  if (task_ == Task::None || task_ == Task::Free || now - looked_at_ < kEvery) return;
  const GrayImage gray = gray_of(image);
  if (gray.width == 0 || (camera_ && gray.width != camera_->width)) return;
  looked_at_ = now;
  state_.width = gray.width, state_.height = gray.height;

  std::optional<SheetSight> sight;
  CameraModel camera = last_ ? last_->camera : camera_.value_or(nominal_camera(gray.width, gray.height));
  if (last_) sight = find_sheet(gray, camera, last_->sight.pose, 12.0);
  if (!sight && task_ == Task::Drive && camera_) {  // 돌고 나서: 아까 있던 거리에서 고개를 돌려 가며
    camera = *camera_;
    const double range = first_distance_.value_or(spots_.empty() ? kBoxSpots.back() : spots_.back().distance);
    for (const double bearing : {0.0, 7.0, -7.0, 14.0, -14.0, 21.0, -21.0, 28.0, -28.0})
      for (const double away : {range, range - kBoxDrive, range + kBoxDrive})
        if (!sight) sight = find_sheet(gray, camera, {away * std::cos(bearing * kDegree), away * std::sin(bearing * kDegree), 0.0, 0.0, 0.0, bearing * kDegree}, 30.0);
  }
  if (!sight && task_ == Task::Camera && now - searched_at_ > 0.4) {
    searched_at_ = now, camera = nominal_camera(gray.width, gray.height);
    sight = search_sheet(gray, distance_);
  }
  state_.seen = sight.has_value(), state_.lines.clear(), state_.box.reset();
  if (!sight) {
    last_.reset(), state_.placed = false, state_.scan_box.reset(), lidar_.clear();
    return;
  }
  state_.lines = sight->lines;
  SheetPose at = sight->pose;
  if (task_ == Task::Drive) at = locate_sheet(camera, at, *sight);  // 종이가 바닥에 서 있는 것을 안다
  if (task_ == Task::Camera && kept_focal_ > 0.0) at.x *= kept_focal_ / camera.fx, at.y *= kept_focal_ / camera.fx;
  state_.box = Pose2D{at.x, at.y, at.yaw};
  // 첫 자리는 화각을 모르니 사람을 믿는다 (라이다에 걸리면 그것으로 본다). 다음부터는 잰 화각으로 거리를 안다
  if (task_ == Task::Camera && std::abs(at.x - settled_x_) > 0.02 * at.x) settled_x_ = at.x, settled_at_ = now, lidar_.clear();  // 아직 옮기는 중이다
  if (task_ == Task::Camera) state_.placed = now - settled_at_ > kSettled && (kept_focal_ == 0.0 || std::abs(at.x - distance_) < 0.2 * distance_) && (!state_.scan_box || std::abs(state_.scan_box->x - distance_) < 0.3);
  last_ = BoxSpot{distance_, std::move(*sight), camera, {}};

  if (task_ == Task::Camera) {
    if (state_.placed && now - solved_at_ > 0.5) {  // 지금 보이는 것까지 넣어 화각을 바로 보여 준다
      auto spots = spots_;
      std::erase_if(spots, [this](const BoxSpot& spot) { return spot.distance == distance_; });
      spots.push_back(*last_), spots.back().lidar = lidar_;
      measure_camera(spots), solved_at_ = now;
    }
    return;
  }
  const double range = std::hypot(at.x, at.y);
  if (!first_distance_) first_distance_ = range;
  state_.forward = *first_distance_ - range;
  if (!resting_ || resting_->boxes.size() >= kRestLooks) return;
  resting_->boxes.push_back({at.x, at.y, at.yaw});
  if (resting_->boxes.size() < kRestLooks) return;
  if (rest_ && largest_change(resting_->joints, rest_->joints) < kMoved) return;
  if (rest_) {
    legs_.push_back({middle(rest_->boxes), middle(resting_->boxes), turns_, leg_turned_, distance_}), state_.legs = legs_.size();
    measure_drive();
  }
  rest_ = resting_, turns_ = {resting_->joints}, leg_turned_ = viewed_ = 0.0;
}

void Meter::measure_camera(const std::vector<BoxSpot>& spots) {
  state_.moved.clear();
  if (const auto found = box_distances(spots); !found.empty())
    for (std::size_t i = 0; i < spots.size(); ++i)
      if (misplaced(spots[i].distance, found[i])) state_.moved[spots[i].distance] = found[i].value;
  const auto fit = fit_camera(spots);
  camera_ = fit.camera;
  auto& values = state_.values;
  values["fov_h"] = {view(camera_->width, camera_->fx), fit.sigma_fov_h}, values["fov_v"] = {view(camera_->height, camera_->fy), fit.sigma_fov_v};
  values["pitch"] = {camera_->pitch, fit.sigma_pitch}, values["roll"] = {camera_->roll, fit.sigma_roll}, values["height"] = {camera_->z, fit.sigma_height};
  std::vector<Pose2D> by_camera, by_lidar;
  for (std::size_t i = 0; i < spots.size(); ++i)
    if (!spots[i].lidar.empty()) by_camera.push_back(fit.boxes[i]), by_lidar.push_back(middle(spots[i].lidar));
  if (by_camera.empty()) return;
  mount_ = fit_mount(by_camera, by_lidar);
  values["camera_x"] = {mount_.at.x, mount_.sigma_x}, values["camera_y"] = {mount_.at.y, mount_.sigma_y}, values["camera_yaw"] = {mount_.at.theta, mount_.sigma_yaw};
}

void Meter::measure_drive() {
  auto& values = state_.values;
  std::array<double, 2> axle{};
  if (const auto found = fit_axle(spinning_)) {
    axle = *found;
    values["axle_x"] = {axle[0], 0.005}, values["axle_y"] = {axle[1], 0.005};
  } else if (values.contains("axle_x")) {  // 앞뒤로 가기만 다시 쟀다
    axle = {values["axle_x"].value, values["axle_y"].value};
  }
  // 바퀴 찾기: 앞으로 갈 때 돈 관절. 앞으로 구르는 쪽을 + 로 하고, 왼쪽으로 돌 때 뒤로 구른 것이 왼 바퀴다
  const Leg *straight = nullptr, *spin = nullptr;
  for (const auto& leg : legs_) {
    if (straight == nullptr && std::abs(leg.turned) < 0.3 && std::abs(leg.from.x - leg.to.x) > 0.1) straight = &leg;
    if (spin == nullptr && std::abs(leg.turned) > 2.0) spin = &leg;
  }
  if (straight == nullptr) return;
  const auto change = [](const Leg& leg, const std::string& name) { return leg.turns.back().at(name) - leg.turns.front().at(name); };
  const double gone = straight->from.x - straight->to.x;
  std::map<std::string, double> forward;  // 관절 → 앞으로 구르는 쪽의 부호
  double radius = 0.0;
  for (const auto& [name, angle] : straight->turns.front())
    if (const double turn = change(*straight, name); std::abs(turn) > 1.0) forward[name] = turn * gone > 0.0 ? 1.0 : -1.0, radius = std::abs(gone / turn);
  if (forward.size() < 2) return;
  if (spin == nullptr) {  // 아직 안 돌았다: 어느 쪽 바퀴인지는 모르고 크기만
    values["wheel_left"] = values["wheel_right"] = {radius, 0.02 * radius};
    return;
  }
  for (const auto& [name, sign] : forward) (change(*spin, name) * sign * spin->turned < 0.0 ? state_.left_wheel : state_.right_wheel) = name;
  if (state_.left_wheel.empty() || state_.right_wheel.empty()) return;
  rolls_ = forward;
  const double s_left = forward[state_.left_wheel], s_right = forward[state_.right_wheel];
  const double separation = std::abs(radius * (s_right * change(*spin, state_.right_wheel) - s_left * change(*spin, state_.left_wheel)) / spin->turned);
  std::vector<WheelLeg> legs;
  const Pose2D camera{mount_.at.x - axle[0], mount_.at.y - axle[1], mount_.at.theta};
  for (const auto& leg : legs_) {
    WheelLeg one{compose(camera, leg.from), compose(camera, leg.to), {}};
    for (const auto& joints : leg.turns) one.turns.push_back({s_left * joints.at(state_.left_wheel), s_right * joints.at(state_.right_wheel)});
    legs.push_back(std::move(one));
  }
  const auto fit = fit_wheels(radius, separation, legs);
  values["wheel_left"] = {fit.left, fit.sigma_left}, values["wheel_right"] = {fit.right, fit.sigma_right}, values["separation"] = {fit.separation, fit.sigma_separation}, values["heading"] = {fit.heading, fit.sigma_heading};
}

std::string Meter::urdf() const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto& v = state_.values;
  for (const char* name : {"height", "camera_x", "axle_x", "separation"}) if (!v.contains(name)) return {};
  const auto at = [&](const char* name) { return v.at(name).value; };
  // 바퀴 축이 뿌리, 로봇이 곧게 가는 쪽이 앞. 라이다에서 잰 것을 옮긴다
  const Pose2D lidar = compose({0.0, 0.0, at("heading")}, {-at("axle_x"), -at("axle_y"), 0.0}), camera = compose(lidar, {at("camera_x"), at("camera_y"), at("camera_yaw")});
  char eye[300] = "";
  if (const auto& d = state_.depth) {
    const Pose2D depth = compose(lidar, {d->x, d->y, d->yaw});
    std::snprintf(eye, sizeof(eye), "  <link name=\"camera_depth_link\"/>\n  <joint name=\"camera_depth_joint\" type=\"fixed\"><parent link=\"base_footprint\"/><child link=\"camera_depth_link\"/><origin xyz=\"%.4f %.4f %.4f\" rpy=\"%.4f %.4f %.4f\"/></joint>\n", depth.x, depth.y, d->z, d->roll, d->pitch, depth.theta);
  }
  char text[3000];
  std::snprintf(text, sizeof(text), R"(<?xml version="1.0"?>
<!-- twin 이 감각만으로 알아낸 로봇. 모르는 것: 몸통의 모양, 팔. 라이다의 높이가 0 이면 그것도 모른다
     카메라의 화각 %.2f° × %.2f°, 뎁스 %.2f° -->
<robot name="measured">
  <link name="base_footprint"/>
  <link name="base_link"/>
  <joint name="base_joint" type="fixed"><parent link="base_footprint"/><child link="base_link"/><origin xyz="0 0 %.4f"/></joint>
  <link name="wheel_left_link"><collision><origin rpy="1.5708 0 0"/><geometry><cylinder radius="%.4f" length="0.02"/></geometry></collision></link>
  <joint name="%s" type="continuous"><parent link="base_link"/><child link="wheel_left_link"/><origin xyz="0 %.4f 0"/><axis xyz="0 1 0"/></joint>
  <link name="wheel_right_link"><collision><origin rpy="1.5708 0 0"/><geometry><cylinder radius="%.4f" length="0.02"/></geometry></collision></link>
  <joint name="%s" type="continuous"><parent link="base_link"/><child link="wheel_right_link"/><origin xyz="0 %.4f 0"/><axis xyz="0 1 0"/></joint>
  <link name="base_scan"/>
  <joint name="scan_joint" type="fixed"><parent link="base_footprint"/><child link="base_scan"/><origin xyz="%.4f %.4f %.4f" rpy="%.4f %.4f %.4f"/></joint>
  <link name="camera_link"/>
  <joint name="camera_joint" type="fixed"><parent link="base_footprint"/><child link="camera_link"/><origin xyz="%.4f %.4f %.4f" rpy="%.4f %.4f %.4f"/></joint>
%s</robot>
)", at("fov_h") / kDegree, at("fov_v") / kDegree, v.contains("depth_fov") ? at("depth_fov") / kDegree : 0.0, 0.5 * (at("wheel_left") + at("wheel_right")), at("wheel_left"), state_.left_wheel.c_str(), 0.5 * at("separation"), at("wheel_right"), state_.right_wheel.c_str(), -0.5 * at("separation"),
                lidar.x, lidar.y, v.contains("lidar_z") ? at("lidar_z") : 0.0, v.contains("lidar_z") ? at("lidar_roll") : 0.0, v.contains("lidar_z") ? at("lidar_pitch") : 0.0, lidar.theta, camera.x, camera.y, at("height"), at("roll"), at("pitch"), camera.theta, eye);
  return text;
}

}  // namespace srf_twin
