// 상자로 재기: 아는 카메라로 그린 영상 · 아는 바퀴로 만든 움직임에서 그 값을 되찾는다
#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>
#include <thread>

#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_twin/calibration/depth_sight.hpp"
#include "srf_twin/calibration/meter.hpp"
#include "srf_twin/calibration/tilt.hpp"
#include "test_framework.hpp"

namespace {
constexpr double kDegree = std::numbers::pi / 180.0;

double sheet(double across, double up) {  // 종이 위의 밝기. 밖은 상자
  if (std::abs(across) > srf_twin::kPaperShort / 2 || up < 0.0 || up > srf_twin::kPaperLong) return 120.0;
  return std::abs(across) < 0.005 || std::abs(up - srf_twin::kPaperLong / 2) < 0.005 ? 20.0 : 235.0;
}

srf_twin::GrayImage draw(const srf_twin::CameraModel& camera, const srf_twin::SheetPose& pose) {  // 화소마다 4 × 4
  srf_twin::GrayImage out{camera.width, camera.height, std::vector<std::uint8_t>(static_cast<std::size_t>(camera.width * camera.height))};
  for (int v = 0; v < camera.height; ++v)
    for (int u = 0; u < camera.width; ++u) {
      double sum = 0.0;
      for (int k = 0; k < 16; ++k) {
        const double pu = u + (k % 4 - 1.5) / 4.0, pv = v + (k / 4 - 1.5) / 4.0;
        // 종이의 평면과 만나는 점: 뉴턴 (project 의 거꾸로)
        double a = 0.0, b = 0.15;
        bool ok = true;
        for (int step = 0; step < 6 && ok; ++step) {
          const auto p = project(camera, pose, a, b), pa = project(camera, pose, a + 1e-5, b), pb = project(camera, pose, a, b + 1e-5);
          if (!p || !pa || !pb) { ok = false; break; }
          const double j00 = ((*pa)[0] - (*p)[0]) / 1e-5, j10 = ((*pa)[1] - (*p)[1]) / 1e-5, j01 = ((*pb)[0] - (*p)[0]) / 1e-5, j11 = ((*pb)[1] - (*p)[1]) / 1e-5, det = j00 * j11 - j01 * j10;
          const double du = pu - (*p)[0], dv = pv - (*p)[1];
          a += (j11 * du - j01 * dv) / det, b += (j00 * dv - j10 * du) / det;
        }
        sum += ok ? sheet(a, b) : 120.0;
      }
      out.pixels[static_cast<std::size_t>(v * camera.width + u)] = static_cast<std::uint8_t>(sum / 16.0);
    }
  return out;
}
}  // namespace

SRF_TEST(the_box_gives_the_eye_without_knowing_anything_before) {
  for (const double focal : {454.0, 330.0, 620.0}) {  // 화각 70° · 88° · 55°
    // 자리와 yaw 는 0: 카메라에서 본 것이다
    const srf_twin::CameraModel truth{.width = 640, .height = 360, .fx = focal, .fy = focal, .cx = 325, .cy = 181, .z = 0.103, .roll = 0.6 * kDegree, .pitch = 2.0 * kDegree};
    std::vector<srf_twin::BoxSpot> spots;
    const double placed[] = {0.003, -0.004, 0.002}, side[] = {0.02, -0.05, 0.01}, turned[] = {3.0, -4.0, 2.0};
    for (std::size_t i = 0; i < srf_twin::kBoxSpots.size(); ++i) {
      const double distance = srf_twin::kBoxSpots[i];
      auto sight = srf_twin::search_sheet(draw(truth, {distance + placed[i], side[i], 0.0, 0.0, 0.0, turned[i] * kDegree}), distance);
      CHECK(sight.has_value());
      if (!sight) return;
      spots.push_back({distance, std::move(*sight), srf_twin::nominal_camera(640, 360), {}});
    }
    CHECK(!srf_twin::search_sheet(srf_twin::GrayImage{640, 360, std::vector<std::uint8_t>(640 * 360, 200)}, 1.0));  // 빈 영상
    const auto fit = srf_twin::fit_camera(spots);
    std::printf("  fx %.2f fy %.2f pitch %.2f roll %.2f z %.4f  sigma fov %.2f° residual %.2f\n", fit.camera.fx, fit.camera.fy, fit.camera.pitch / kDegree, fit.camera.roll / kDegree, fit.camera.z, fit.sigma_fov_h / kDegree, fit.residual);
    const double off = std::abs(2.0 * (std::atan(320 / fit.camera.fx) - std::atan(320 / truth.fx)));
    CHECK(off < 1.0 * kDegree && off < 3.0 * fit.sigma_fov_h);
    CHECK(std::abs(fit.camera.pitch - truth.pitch) < 3.0 * fit.sigma_pitch);
    CHECK(std::abs(fit.camera.roll - truth.roll) < 3.0 * fit.sigma_roll);
    CHECK(std::abs(fit.camera.z - truth.z) < 0.01);
  }
}

SRF_TEST(a_box_put_at_the_wrong_distance_is_noticed) {
  const srf_twin::CameraModel truth{.width = 640, .height = 360, .fx = 454, .fy = 454, .cx = 322, .cy = 179, .z = 0.103, .pitch = 1.0 * kDegree};
  const double none[] = {0.003, -0.004, 0.002}, one[] = {0.0, 0.0, 0.05}, all[] = {-0.05, -0.05, -0.05}, lidar[] = {0.003, -0.003, 0.002};  // m, 줄자의 끝에서 · 라이다의 치우침
  for (const auto* off : {none, one, all}) {
    std::vector<srf_twin::BoxSpot> spots;
    for (std::size_t i = 0; i < 3; ++i) {
      const double said = srf_twin::kBoxSpots[i], real = said + off[i];
      auto sight = srf_twin::search_sheet(draw(truth, {real, 0.01, 0.0, 0.0, 0.0, 0.0}), said);
      CHECK(sight.has_value());
      if (!sight) return;
      spots.push_back({said, std::move(*sight), srf_twin::nominal_camera(640, 360), {{real + 0.14 + lidar[i], 0.0, 0.0}}});
      if (i == 0) CHECK(srf_twin::box_distances(spots).empty());  // 한 자리로는 모른다
    }
    const auto found = srf_twin::box_distances(spots);
    CHECK_EQ(std::size_t{3}, found.size());
    if (found.size() != 3) return;
    for (std::size_t i = 0; i < 3; ++i) {
      std::printf("  %.1f m: %.3f, found %.3f±%.3f%s\n", spots[i].distance, spots[i].distance + off[i], found[i].value, found[i].sigma, srf_twin::misplaced(spots[i].distance, found[i]) ? " (misplaced)" : "");
      CHECK_NEAR(spots[i].distance + off[i], found[i].value, 3.0 * found[i].sigma);
    }
    CHECK_EQ(off == none, !srf_twin::misplaced(spots[0].distance, found[0]) && !srf_twin::misplaced(spots[1].distance, found[1]) && !srf_twin::misplaced(spots[2].distance, found[2]));
    const auto fit = srf_twin::fit_camera(spots);
    std::printf("  fx %.1f\n", fit.camera.fx);
    CHECK_NEAR(truth.fx, fit.camera.fx, 0.02 * truth.fx);
  }
}

SRF_TEST(the_box_seen_by_both_gives_the_eye_from_the_lidar_and_a_spin_gives_the_axle) {
  srf_engine::msgs::LaserScan scan;
  scan.angle_increment = static_cast<float>(std::numbers::pi / 180.0), scan.range_min = 0.1F, scan.range_max = 5.0F;
  for (int i = 0; i < 360; ++i) {  // 뒤에 벽이 있는 상자: 앞면 1.07 m, 폭 22 cm, 왼쪽으로 3 cm
    const double a = std::remainder(i * std::numbers::pi / 180.0, 2.0 * std::numbers::pi), y = 1.07 * std::tan(a);
    scan.ranges.push_back(static_cast<float>(std::abs(a) < 1.0 && std::abs(y - 0.03) < 0.11 ? 1.07 / std::cos(a) : std::min(2.0 / std::max(1e-6, std::abs(std::cos(a))), 1.5 / std::max(1e-6, std::abs(std::sin(a))))));
  }
  const auto box = srf_twin::box_in_scan(scan, {1.0, 0.0, 0.0});
  CHECK(box.has_value());
  if (box) { CHECK_NEAR(1.07, box->x, 0.005); CHECK_NEAR(0.03, box->y, 0.015); }
  CHECK(!srf_twin::box_in_scan(scan, {-1.0, 0.0, 0.0}));
  const auto mount = srf_twin::fit_mount({{0.5, 0.0, 0.0}, {1.5, 0.02, 0.0}, {1.0, -0.01, 0.0}}, {{0.57, 0.01, 0.0}, {1.57, 0.03, 0.0}, {1.07, 0.0, 0.0}});
  CHECK_NEAR(0.07, mount.at.x, 0.002);
  CHECK_NEAR(0.01, mount.at.y, 0.004);
  std::vector<srf_engine::msgs::Pose2D> turning;
  for (double a = 0.0; a < 6.3; a += 0.05) turning.push_back({1.0 - 0.064 * std::cos(a), 2.0 - 0.064 * std::sin(a), a});  // 라이다가 축보다 6.4 cm 뒤에 있다
  const auto axle = srf_twin::fit_axle(turning);
  CHECK(axle.has_value());
  if (axle) { CHECK_NEAR(0.064, (*axle)[0], 0.001); CHECK_NEAR(0.0, (*axle)[1], 0.001); }
  turning.resize(30);
  CHECK(!srf_twin::fit_axle(turning));  // 덜 돌았다
}

SRF_TEST(the_depth_eye_is_found_by_the_walls_the_lidar_feels) {
  // 5 × 3.4 m 의 방에서 도는 로봇. 뎁스 눈은 색 눈과 다르다: 88°
  const srf_twin::CameraModel truth{.width = 640, .height = 360, .fx = 331, .fy = 331, .cx = 322, .cy = 179, .x = 0.14, .y = 0.01, .z = 0.11, .roll = 0.5 * kDegree, .pitch = 3.0 * kDegree, .yaw = 1.0 * kDegree};
  const auto range = [](double x, double y, double a) {  // 방 안의 (x, y) 에서 a 쪽 벽까지
    const double c = std::cos(a), s = std::sin(a);
    return std::min((c > 0.0 ? 3.0 - x : 2.0 + x) / std::max(1e-9, std::abs(c)), (s > 0.0 ? 1.5 - y : 1.9 + y) / std::max(1e-9, std::abs(s)));
  };
  std::vector<srf_twin::DepthView> views;
  for (double body = 0.0; body < 6.0; body += 0.5) {
    srf_engine::msgs::LaserScan scan;
    scan.angle_increment = static_cast<float>(kDegree), scan.range_min = 0.1F, scan.range_max = 6.0F;
    for (int i = 0; i < 360; ++i) scan.ranges.push_back(static_cast<float>(range(0.0, 0.0, body + i * kDegree)));
    srf_engine::msgs::Image depth;
    depth.encoding = "16UC1", depth.width = 640, depth.height = 360, depth.step = 1280, depth.data.resize(1280 * 360);
    const auto turn = srf_engine::math::from_rpy(truth.roll, truth.pitch, body + truth.yaw);
    const double x = truth.x * std::cos(body) - truth.y * std::sin(body), y = truth.x * std::sin(body) + truth.y * std::cos(body);
    for (int v = 0; v < 360; ++v)
      for (int u = 0; u < 640; ++u) {
        const auto ray = srf_engine::math::rotate(turn, srf_engine::msgs::Vector3{1.0, -(u - truth.cx) / truth.fx, -(v - truth.cy) / truth.fy});
        double z = range(x, y, std::atan2(ray.y, ray.x)) / std::hypot(ray.x, ray.y);
        if (ray.z < 0.0) z = std::min(z, truth.z / -ray.z);
        const auto mm = static_cast<unsigned>(std::lround(z * 1000.0));
        depth.data[static_cast<std::size_t>(v * 1280 + u * 2)] = static_cast<std::uint8_t>(mm & 255), depth.data[static_cast<std::size_t>(v * 1280 + u * 2 + 1)] = static_cast<std::uint8_t>(mm >> 8);
      }
    auto one = srf_twin::depth_view(depth, scan, 0.0);
    CHECK(one.has_value());
    if (one) views.push_back(std::move(*one));
  }
  for (const std::size_t count : {std::size_t{1}, views.size()}) {  // 서서 한 번 · 다 돌고
    const auto fit = srf_twin::fit_depth({views.begin(), views.begin() + static_cast<std::ptrdiff_t>(count)}, 640, 360);
    const auto& c = fit.camera;
    std::printf("  %zu: f %.1f cx %.1f x %.3f y %.3f z %.3f pitch %.2f yaw %.2f  sigma fov %.2f° residual %.2f\n", count, c.fx, c.cx, c.x, c.y, c.z, c.pitch / kDegree, c.yaw / kDegree, fit.sigma_fov / kDegree, fit.residual);
    const double off = std::abs(2.0 * (std::atan(320 / c.fx) - std::atan(320 / truth.fx)));
    CHECK(off < 3.0 * fit.sigma_fov && off < (count == 1 ? 3.0 : 0.7) * kDegree);
    CHECK_NEAR(truth.z, c.z, 0.01);
    if (count > 1) { CHECK_NEAR(truth.x, c.x, 0.01); CHECK_NEAR(truth.yaw, c.yaw, 0.01); }
  }
}

SRF_TEST(the_box_gives_the_size_of_the_wheels) {
  const double left = 0.0325, right = 0.0332, separation = 0.300, yaw = 1.0 * kDegree;
  std::vector<srf_twin::WheelLeg> legs;
  srf_engine::msgs::Pose2D box{1.069, 0.01, 0.02};
  const auto drive = [&](double l, double r) {  // 바퀴가 돈 각
    srf_twin::WheelLeg leg;
    for (int i = 0; i <= 200; ++i) leg.turns.push_back({l * i / 200.0, r * i / 200.0});
    const auto moved = srf_twin::roll(leg.turns, left, right, separation);
    const double c = std::cos(moved.theta), s = std::sin(moved.theta), x = box.x - moved.x, y = box.y - moved.y;
    const srf_engine::msgs::Pose2D next{c * x + s * y, -s * x + c * y, std::remainder(box.theta - moved.theta, 2.0 * std::numbers::pi)};
    const auto seen = [&](const srf_engine::msgs::Pose2D& p) { return srf_engine::msgs::Pose2D{p.x * std::cos(yaw) + p.y * std::sin(yaw), -p.x * std::sin(yaw) + p.y * std::cos(yaw), p.theta - yaw}; };
    leg.from = seen(box), leg.to = seen(next), box = next;
    legs.push_back(std::move(leg));
  };
  drive(15.0, 15.0), drive(-30.0, -30.0), drive(-28.7, 28.7), drive(28.5, -28.5);
  const auto fit = srf_twin::fit_wheels(0.036, 0.27, legs);
  std::printf("  left %.5f±%.5f right %.5f±%.5f separation %.4f±%.4f yaw %.2f±%.2f\n", fit.left, fit.sigma_left, fit.right, fit.sigma_right, fit.separation, fit.sigma_separation, fit.heading / kDegree, fit.sigma_heading / kDegree);
  CHECK_NEAR(left, fit.left, 1e-4);
  CHECK_NEAR(right, fit.right, 1e-4);
  CHECK_NEAR(separation, fit.separation, 0.001);
  CHECK_NEAR(yaw, fit.heading, 0.2 * kDegree);
}

SRF_TEST(driving_freely_makes_the_wheels_and_the_axle_better) {
  const srf_twin::WalkFit truth{{0.0325, 0.0332, 0.288, 1.0 * kDegree, 0, 0, 0, 0, 0}, {srf_twin::Measured{0.063, 0}, srf_twin::Measured{0.002, 0}}};
  const srf_twin::WalkFit known{{0.0332, 0.0331, 0.296, 0.0, 0.0006, 0.0006, 0.006, 2.5 * kDegree, 0}, {srf_twin::Measured{0.058, 0.005}, srf_twin::Measured{-0.002, 0.005}}};
  std::vector<srf_twin::Walk> walks;
  srf_engine::msgs::Pose2D at{0.3, -0.2, 0.5};
  for (int i = 0; i < 40; ++i) {  // 구불구불. SLAM 은 5 mm · 0.2° 쯤 흔들린다
    srf_twin::Walk walk{at, {}, {}};
    const double l = 12.0 + 8.0 * std::sin(1.7 * i), r = i % 4 == 0 ? -l : 12.0 + 8.0 * std::cos(2.3 * i);
    for (int k = 0; k <= 50; ++k) walk.turns.push_back({l * k / 50.0, r * k / 50.0});
    at = walk.to = srf_twin::walked(walk, truth);
    walk.to.x += 0.005 * std::sin(12.9 * i), walk.to.y += 0.005 * std::cos(7.7 * i), walk.to.theta += 0.2 * kDegree * std::sin(5.1 * i);
    walks.push_back(std::move(walk));
  }
  walks[7].to.x += 0.08;  // 한 번 미끄러졌다
  const auto fit = srf_twin::fit_walks(known, walks);
  std::printf("  left %.5f±%.5f right %.5f±%.5f separation %.4f±%.4f yaw %.2f±%.2f axle %.4f±%.4f %.4f±%.4f residual %.2f\n", fit.wheels.left, fit.wheels.sigma_left, fit.wheels.right, fit.wheels.sigma_right, fit.wheels.separation, fit.wheels.sigma_separation,
              fit.wheels.heading / kDegree, fit.wheels.sigma_heading / kDegree, fit.axle[0].value, fit.axle[0].sigma, fit.axle[1].value, fit.axle[1].sigma, fit.wheels.residual);
  CHECK_NEAR(truth.wheels.left, fit.wheels.left, 1.5e-4);
  CHECK_NEAR(truth.wheels.right, fit.wheels.right, 1.5e-4);
  CHECK_NEAR(truth.wheels.separation, fit.wheels.separation, 0.0015);
  CHECK_NEAR(truth.wheels.heading, fit.wheels.heading, 0.3 * kDegree);
  CHECK_NEAR(truth.axle[0].value, fit.axle[0].value, 0.002);
  CHECK_NEAR(truth.axle[1].value, fit.axle[1].value, 0.002);
}

namespace {
// 라이다: 높이 17 cm, 1.5° 앞으로 숙이고 1° 옆으로 기울어 달렸다. IMU 는 40° 돌려 달았고 제 z 도 5° 누웠다. 방은 벽까지 2.5 m. way 쪽으로 angle 만큼 기울인 때
constexpr double kLidarHeight = 0.17, kFeet[] = {0.064, 0.15, 0.12, 0.15};
srf_engine::msgs::LaserScan scan_at(std::size_t way, double angle) {
  const auto mount = srf_engine::math::from_rpy(1.0 * kDegree, 1.5 * kDegree, 0.0);
  const double toward = static_cast<double>(way) * 0.5 * std::numbers::pi, s = std::sin(angle), h = kLidarHeight * std::cos(angle) + kFeet[way] * s;
  srf_engine::msgs::LaserScan scan;
  scan.angle_increment = static_cast<float>(kDegree), scan.range_min = 0.1F, scan.range_max = 6.0F;
  for (int i = 0; i < 360; ++i) {
    const auto along = srf_engine::math::rotate(mount, srf_engine::msgs::Vector3{std::cos(i * kDegree), std::sin(i * kDegree), 0.0});
    const double down = (std::cos(toward) * along.x + std::sin(toward) * along.y) * s - along.z * std::cos(angle), wall = 2.5 / std::max(std::abs(std::cos(i * kDegree)), std::abs(std::sin(i * kDegree)));
    scan.ranges.push_back(static_cast<float>(std::min(wall, down > 1e-6 ? h / down : 100.0) + 0.004 * std::sin(12.9 * i + 7.0 * angle)));
  }
  return scan;
}
srf_engine::msgs::Vector3 up_at(std::size_t way, double angle) {  // 몸에서 본 위쪽을 IMU 의 좌표로
  const double toward = static_cast<double>(way) * 0.5 * std::numbers::pi, s = std::sin(angle);
  return srf_engine::math::rotate(srf_engine::math::conjugate(srf_engine::math::from_rpy(0.0, 5.0 * kDegree, 40.0 * kDegree)), srf_engine::msgs::Vector3{-9.8 * s * std::cos(toward), -9.8 * s * std::sin(toward), 9.8 * std::cos(angle)});
}
}  // namespace

SRF_TEST(tilting_the_body_tells_the_height_of_the_lidar) {
  std::vector<srf_twin::TiltScan> all;
  for (std::size_t way = 0; way < 4; ++way)
    for (double angle = 0.0; angle < 17.0; angle += 1.0) all.push_back({way, up_at(way, 0.0), up_at(way, angle * kDegree), scan_at(way, angle * kDegree), scan_at(way, 0.0).ranges});
  CHECK_NEAR(16.0 * kDegree, srf_twin::tilt_between(all.back().still, all.back().up), 1e-6);
  const auto fit = srf_twin::fit_tilt(all);
  std::printf("  height %.4f±%.4f roll %.2f pitch %.2f feet %.3f %.3f %.3f %.3f residual %.2f scans %zu\n", fit.height, fit.sigma_height, fit.roll / kDegree, fit.pitch / kDegree, fit.feet[0], fit.feet[1], fit.feet[2], fit.feet[3], fit.residual, fit.scans);
  CHECK(fit.scans > 30);
  CHECK_NEAR(kLidarHeight, fit.height, 0.006);
  CHECK_NEAR(1.0 * kDegree, fit.roll, 0.3 * kDegree);
  CHECK_NEAR(1.5 * kDegree, fit.pitch, 0.3 * kDegree);
  for (std::size_t i = 0; i < 4; ++i) CHECK_NEAR(kFeet[i], fit.feet[i], 0.03);
  CHECK_EQ(std::size_t{0}, srf_twin::fit_tilt({}).scans);
  // 왼쪽 0.8 m 에 라이다보다 낮은 물건: 기울여야 보이고, 바닥보다 가깝다
  auto low = all;
  for (auto& one : low)
    for (std::size_t i = 0; one.way == 1 && one.still.x != one.up.x && i < one.scan.ranges.size(); ++i)
      if (one.scan.ranges[i] < one.before[i] - 0.1F) one.scan.ranges[i] = std::min(one.scan.ranges[i], 0.8F);
  const auto beside = srf_twin::fit_tilt(low);
  std::printf("  a low thing beside: height %.4f±%.4f\n", beside.height, beside.sigma_height);
  CHECK_NEAR(kLidarHeight, beside.height, 0.006);
  // 물결치는 바닥: 쪽마다 바닥이 몇 mm 씩 높거나 낮다. 바퀴의 자리를 알면 높이가 안 흔들린다
  const double bump[] = {0.004, -0.005, 0.005, -0.004};
  for (auto& one : all)
    for (std::size_t i = 0; i < one.scan.ranges.size(); ++i)
      if (one.scan.ranges[i] < one.before[i] - 0.1F) {
        const double tilt = srf_twin::tilt_between(one.still, one.up), high = kLidarHeight * std::cos(tilt) + kFeet[one.way] * std::sin(tilt);
        one.scan.ranges[i] *= static_cast<float>((high - bump[one.way] * (tilt > 11.0 * kDegree ? 1.0 : -1.0)) / high);
      }
  const auto alone = srf_twin::fit_tilt(all), known = srf_twin::fit_tilt(all, std::array{0.14, 0.14});
  std::printf("  uneven floor: height %.4f±%.4f, with the wheels %.4f±%.4f feet %.3f %.3f\n", alone.height, alone.sigma_height, known.height, known.sigma_height, known.feet[1], known.feet[3]);
  CHECK(std::abs(known.height - kLidarHeight) < 3.0 * known.sigma_height && std::abs(known.height - kLidarHeight) < 0.012);
}

SRF_TEST(the_meter_knows_by_itself_when_it_was_tilted_enough) {
  srf_engine::Context::Options options;
  options.name = "pak", options.executor_threads = 1;
  options.network.host = "127.0.0.1", options.network.announce = false;
  srf_engine::Context pak(options);
  srf_twin::RealAppOptions twin;
  twin.network.add_server("127.0.0.1", pak.peer_network()->port());
  srf_twin::RealApp real(twin);
  srf_twin::Meter meter(real);
  std::size_t way = 0;
  double time = pak.now();  // 보낸 시각은 셈으로: 컴퓨터가 바빠 늦게 보내도 기울인 빠르기는 같다
  const auto lean = [&](double angle, int times) {  // 10 ms 마다 IMU, 세 번에 한 번 스캔
    for (int i = 0; i < times; ++i) {
      srf_engine::msgs::Imu imu;
      imu.header.stamp = time += 0.01, imu.linear_acceleration = up_at(way, angle * kDegree);
      pak.topics().publish("imu", imu, srf_engine::QOS_SENSOR_DATA);
      auto scan = scan_at(way, angle * kDegree);
      scan.header.stamp = time;
      if (i % 3 == 0) pak.topics().publish("scan", scan, srf_engine::QOS_SENSOR_DATA);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  };
  for (int i = 0; i < 300 && !real.state().connected; ++i) lean(0.0, 1);
  const auto up_and_down = [&](double most) {
    for (double angle = 0.0; angle < most; angle += 1.0) lean(angle, 9);
    for (double angle = most; angle > 0.0; angle -= 3.0) lean(angle, 6);
    lean(0.0, 40);
  };
  for (way = 0; way < 4; ++way) {
    meter.set(srf_twin::Meter::Task::Tilt, static_cast<double>(way));
    lean(0.0, 60);
    CHECK(!meter.state().tilted);
    using Again = srf_twin::Meter::Again;
    if (way == 0) up_and_down(7.0), CHECK(!meter.state().tilted && meter.state().again == Again::More);  // 덜 기울였다
    if (way == 2) {
      way = 0, up_and_down(16.0), way = 2, lean(0.0, 60);
      CHECK(!meter.state().tilted && meter.state().again == Again::OtherWay);  // 뒤로 기울이라는데 앞으로
      lean(16.0, 25), lean(0.0, 90);
      CHECK(!meter.state().tilted && meter.state().again == Again::Slower);  // 휙
    }
    up_and_down(16.0);
    CHECK(meter.state().tilted);
  }
  const auto values = meter.state().values;
  CHECK(values.contains("lidar_z"));
  if (!values.contains("lidar_z")) return;
  std::printf("  lidar_z %.4f±%.4f pitch %.2f roll %.2f\n", values.at("lidar_z").value, values.at("lidar_z").sigma, values.at("lidar_pitch").value / kDegree, values.at("lidar_roll").value / kDegree);
  CHECK_NEAR(kLidarHeight, values.at("lidar_z").value, 0.006);
}
