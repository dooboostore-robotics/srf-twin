// 진짜 로봇에 붙기: 지침 · 지연 · 로봇에게 아무것도 안 간다
#include <atomic>
#include <chrono>
#include <array>
#include <cmath>
#include <numbers>
#include <thread>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/qos.hpp"
#include "srf_twin/real/guide.hpp"
#include "srf_twin/real/link_delay.hpp"
#include "srf_twin/real/mover.hpp"
#include "srf_twin/real/real_robot.hpp"
#include "srf_twin/world/live_world.hpp"
#include "test_framework.hpp"

using srf_engine::msgs::Pose2D;
using Kind = srf_twin::GuideStep::Kind;

namespace {
struct Driver {  // 로봇을 모는 사람: 20 Hz
  srf_twin::Guide& guide;
  double time = 100.0;
  Pose2D at{};
  std::map<std::string, double> joints{{"wheel_joint", 0.0}};
  void run(double seconds, double v = 0.0, double w = 0.0) {
    for (int i = 0; i < static_cast<int>(std::lround(seconds * 20.0)); ++i) {
      time += 0.05, at.theta += w * 0.05, at.x += v * 0.05 * std::cos(at.theta), at.y += v * 0.05 * std::sin(at.theta), joints["wheel_joint"] += (std::abs(v) + 0.15 * std::abs(w)) * 0.05 / 0.033;
      guide.update(time, {at.x, at.y, std::remainder(at.theta, 2.0 * std::numbers::pi)}, joints);
    }
  }
};
}  // namespace

SRF_TEST(guide_knows_from_the_robot_alone_what_was_done) {
  srf_twin::Guide guide(srf_twin::guide_steps(true));
  CHECK_EQ(std::size_t{16}, guide.steps().size());
  Driver driver{guide};
  driver.run(10.0);
  CHECK_EQ(std::size_t{0}, guide.current());  // 상자는 사람이 했다고 할 때까지 기다린다
  for (int i = 0; i < 20; ++i) guide.confirm();
  CHECK(guide.steps()[1].ended.has_value());
  CHECK_EQ(std::size_t{4}, guide.current());  // 로봇이 하는 일은 confirm 으로 안 넘어간다
  driver.run(2.0), driver.run(0.5, 0.2);  // 덜 서 있고 움직였다: 안 끝난다
  CHECK_EQ(std::size_t{4}, guide.current());
  driver.run(1.5), driver.at.theta += 0.04, driver.at.x += 0.02, driver.run(2.0);  // 서 있는데 SLAM 이 자리를 고쳤다: 선 것이다
  CHECK_EQ(std::size_t{5}, guide.current());
  driver.run(2.0, -0.25), driver.run(1.5);  // 앞으로 갈 차례인데 뒤로
  CHECK_EQ(std::size_t{5}, guide.current());
  driver.run(4.0, 0.25);
  CHECK(guide.settling());  // 갔지만 아직 안 섰다
  driver.run(1.5), driver.run(4.0, -0.25), driver.run(1.5);
  driver.run(8.0, 0.0, 0.8), driver.run(1.5);
  CHECK_EQ(std::size_t{8}, guide.current());
  driver.run(8.0, 0.0, -0.8), driver.run(1.5);
  CHECK(guide.steps()[guide.current()].kind == Kind::TiltForward && guide.steps()[guide.current()].by_hand());
  for (int i = 0; i < 4; ++i) guide.confirm();
  CHECK(guide.steps()[guide.current()].kind == Kind::Fast);
  driver.run(5.0, 0.0, 2.0), driver.run(1.5);
  CHECK(guide.steps()[guide.current()].kind == Kind::BoxAway);
  guide.confirm(), driver.run(14.0, 0.5), driver.run(1.5);
  CHECK(guide.finished());
  using Part = srf_twin::GuideStep::Part;
  guide.restart(Part::Drive);
  CHECK(!guide.finished() && guide.steps()[guide.current()].kind == Kind::Still && guide.steps()[15].done && !guide.steps()[4].began);
  guide.skip();
  CHECK(guide.steps()[4].skipped && guide.current() == 5);
}

SRF_TEST(the_mover_waits_for_the_word_and_stops_before_things) {
  srf_twin::Mover mover;
  srf_engine::msgs::LaserScan scan;  // 둘레가 2 m 씩 비었다
  scan.angle_increment = static_cast<float>(std::numbers::pi / 180.0), scan.range_min = 0.1F, scan.range_max = 5.0F, scan.ranges.assign(360, 2.0F);
  const srf_twin::GuideStep forward{.kind = Kind::Forward, .target = 0.4}, back{.kind = Kind::Back, .target = 0.4}, left{.kind = Kind::TurnLeft, .target = 6.0}, look{.kind = Kind::LookAround, .target = 6.0}, box{.kind = Kind::BoxAway};
  mover.scanned(scan, 10.0);
  CHECK_EQ(0.0, mover.command(&forward, false, 10.0).linear.x);  // 시작을 안 눌렀다
  mover.start();
  CHECK(mover.command(&forward, false, 10.0).linear.x > 0.0 && mover.command(&back, false, 10.0).linear.x < 0.0 && mover.command(&left, false, 10.0).angular.z > 0.0 && mover.command(&look, false, 10.0).linear.x > 0.0);
  CHECK_EQ(0.0, mover.command(&forward, true, 10.0).linear.x);  // 다 갔다
  scan.ranges[0] = 0.3F, mover.scanned(scan, 10.1);
  CHECK(mover.command(&back, false, 10.1).linear.x < 0.0);  // 앞이 막혀도 뒤로는 간다
  CHECK_EQ(0.0, mover.command(&forward, false, 10.1).linear.x);
  CHECK(!mover.state().moving && !mover.state().stopped.empty());
  scan.ranges[0] = 2.0F, mover.scanned(scan, 10.2);
  CHECK_EQ(0.0, mover.command(&forward, false, 10.2).linear.x);  // 트여도 다시 누를 때까지 안 움직인다
  mover.start();
  CHECK_EQ(0.0, mover.command(&forward, false, 11.0).linear.x);  // 스캔이 끊겼다
  CHECK(!mover.state().moving);
  mover.scanned(scan, 12.0), mover.start(), (void)mover.command(&box, false, 12.0);
  CHECK(!mover.state().moving);  // 사람의 차례
  srf_engine::msgs::Image depth;  // 앞 0.3 m 에 라이다가 못 보는 것
  depth.encoding = "16UC1", depth.width = 64, depth.height = 36, depth.step = 128;
  for (int i = 0; i < 64 * 36; ++i) depth.data.push_back(300 & 255), depth.data.push_back(300 >> 8);
  mover.start(), mover.looked(depth, {.width = 64, .height = 36, .fx = 45, .fy = 45, .cx = 31.5, .cy = 17.5, .z = 0.1}, 12.0);
  CHECK_EQ(0.0, mover.command(&forward, false, 12.0).linear.x);
}

SRF_TEST(guide_without_joints_is_for_a_held_sensor) {
  const auto steps = srf_twin::guide_steps(false);
  CHECK_EQ(std::size_t{4}, steps.size());
  for (const auto& step : steps) CHECK(step.handheld && !srf_twin::title(step).empty() && !srf_twin::instruction(step).empty());
}

SRF_TEST(link_delay_is_the_middle_and_the_worst) {
  srf_twin::LinkDelay delay;
  for (int i = 0; i < 100; ++i) delay.add(0.1 * i + (i >= 50 ? 1.0 : 0.0), i < 90 ? 0.02 : 0.2, std::nullopt);
  const auto s = delay.summary();
  CHECK_NEAR(0.02, *s.network, 1e-9);
  CHECK_NEAR(0.2, *s.network_worst, 1e-9);
  CHECK_NEAR(1.1, s.longest_gap, 1e-9);
  CHECK(!s.total);
}

namespace {
srf_engine::msgs::LaserScan room(double stamp, double x) {  // 4 × 3 m 의 방 가운데에서 앞으로 x
  srf_engine::msgs::LaserScan scan;
  scan.header.stamp = stamp, scan.header.frame_id = "whatever", scan.angle_min = 0.0F, scan.angle_increment = static_cast<float>(std::numbers::pi / 180.0), scan.angle_max = 359.0F * scan.angle_increment, scan.range_min = 0.1F, scan.range_max = 5.0F;
  for (int i = 0; i < 360; ++i) {
    const double a = i * std::numbers::pi / 180.0, c = std::cos(a), s = std::sin(a);
    scan.ranges.push_back(static_cast<float>(std::min((c > 0.0 ? 2.0 - x : 2.0 + x) / std::max(1e-6, std::abs(c)), 1.5 / std::max(1e-6, std::abs(s)))));
  }
  return scan;
}
}  // namespace

SRF_TEST(the_robot_gets_the_speed_and_nothing_else) {
  srf_engine::Context::Options options;
  options.name = "pak", options.executor_threads = 1;
  options.network.host = "127.0.0.1", options.network.announce = false;
  srf_engine::Context pak(options);
  std::atomic<int> heard{0}, pushed{0};
  pak.topics().subscribe<srf_engine::msgs::PointCloud2>("points", [&](const auto&) { ++heard; });
  pak.topics().subscribe<srf_engine::msgs::Twist>("cmd_vel_teleop", [&](const auto& m) { pushed += m.linear.x == 0.1; }, srf_engine::QOS_CMD_VEL);
  srf_twin::RealRobotOptions twin;
  twin.network.add_server("127.0.0.1", pak.peer_network()->port());
  srf_twin::RealRobot real(twin);
  srf_engine::msgs::Twist speed;
  speed.linear.x = 0.1;
  srf_twin::RealState state;
  for (int i = 0; i < 200 && !(state.clock && pushed > 0 && state.delays.count("scan") != 0 && state.delays.at("scan").total); ++i) {
    pak.topics().publish("scan", room(pak.now() - 0.03, 0.0), srf_engine::QOS_SENSOR_DATA);
    real.context().topics().publish("points", srf_engine::msgs::PointCloud2{});  // 이 PC 의 노드가 낸 것
    real.drive(speed), std::this_thread::sleep_for(std::chrono::milliseconds(20)), state = real.state();
  }
  CHECK(state.connected);
  CHECK_EQ(std::string("pak"), state.name);
  CHECK(state.delays.at("scan").total.has_value());
  CHECK_NEAR(0.03, *state.delays.at("scan").total, 0.01);
  CHECK(pushed.load() > 0);
  CHECK_EQ(0, heard.load());
}

SRF_TEST(the_twin_finds_its_place_and_the_world_from_the_senses_alone) {
  srf_engine::Context::Options options;
  options.name = "pak", options.executor_threads = 1;
  options.network.host = "127.0.0.1", options.network.announce = false;
  srf_engine::Context pak(options);
  srf_twin::RealRobotOptions twin;
  twin.network.add_server("127.0.0.1", pak.peer_network()->port());
  srf_twin::RealRobot real(twin);
  srf_twin::LiveWorld live(real);
  double off = 0.0, x = 0.0;  // 로봇의 시계는 이 PC 와 다르다
  const auto send = [&] {
    pak.topics().publish("scan", room(pak.now() + off - 0.05, x), srf_engine::QOS_SENSOR_DATA);
    srf_engine::msgs::Image depth;  // 앞 1 m 의 벽
    depth.header.stamp = pak.now() + off - 0.05, depth.encoding = "16UC1", depth.width = 64, depth.height = 36, depth.step = 128;
    for (int i = 0; i < 64 * 36; ++i) depth.data.push_back(1000 & 255), depth.data.push_back(1000 >> 8);
    pak.topics().publish(twin.depth_topic, depth, srf_engine::QOS_SENSOR_DATA);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  };
  const auto placed = [&](double where) {
    for (int i = 0; i < 200; ++i) {
      send();
      if (const auto now = real.state(); now.body && std::abs(now.body->translation.x - where) < 0.03) return true;
    }
    return false;
  };
  const auto grows = [&] {
    const auto before = live.state().clouds;
    for (int i = 0; i < 200 && live.state().clouds <= before + 3; ++i) send();
    return live.state().clouds > before + 3;
  };
  off = -5000.0;
  CHECK(placed(0.0));
  while (x < 0.5) x += 0.02, send();  // 앞으로 간다: 스캔만 보고 안다
  CHECK(placed(0.5));
  CHECK_EQ(std::uint64_t{0}, live.state().clouds);  // 눈을 아직 모른다
  const srf_twin::CameraModel camera{.width = 64, .height = 36, .fx = 45, .fy = 45, .cx = 31.5, .cy = 17.5, .z = 0.5};
  live.see(camera, std::nullopt);
  CHECK(grows());
  live.clear();
  CHECK_NEAR(0.0, live.state().area, 1e-9);
  CHECK(placed(0.0) && grows());
  off = -9000.0;  // 로봇을 다시 켰다: 시각이 뒤로 갔다
  CHECK(placed(0.0) && grows());
}
