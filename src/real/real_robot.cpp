#include "srf_twin/real/real_robot.hpp"

#include <cmath>
#include <exception>
#include <type_traits>
#include <utility>

#include "srf_engine/log/log.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"

namespace srf_twin {

using namespace srf_engine::msgs;
namespace render = srf_simulator::render;

QImage picture_of(const Image& m) {
  if (m.encoding == "jpeg" || m.encoding == "png") return QImage::fromData(m.data.data(), static_cast<int>(m.data.size()));
  if ((m.encoding == "rgb8" || m.encoding == "bgr8") && m.step >= m.width * 3 && m.data.size() >= static_cast<std::size_t>(m.step) * m.height)
    return QImage(m.data.data(), static_cast<int>(m.width), static_cast<int>(m.height), static_cast<int>(m.step), m.encoding == "rgb8" ? QImage::Format_RGB888 : QImage::Format_BGR888).copy();
  return {};
}

RealRobot::RealRobot(RealRobotOptions options) : options_(std::move(options)) {
  srf_engine::Context::Options local;
  local.name = "twin-meter";
  local.network = options_.viewers;
  local.network.name = local.name;
  local.executor_threads = 4;
  local.time_source = robot_clock_;
  context_ = std::make_unique<srf_engine::Context>(std::move(local));
  strand_ = std::make_shared<srf_engine::Strand>(context_->executor());
  node_ = std::make_unique<srf_engine::Node>(*context_, "twin");
  listener_ = std::make_unique<srf_tf::TransformListener>(tf_, *node_);

  srf_engine::Context::Options remote;
  remote.name = "twin-meter-link";
  remote.network = options_.network;
  remote.network.name = remote.name;
  remote.network.host.clear();
  remote.network.trust_known_apps = true;
  remote.publish_parameter_events = false;
  link_ = std::make_unique<srf_engine::Context>(std::move(remote));

  link_->topics().subscribe<JointState>(srf_engine::JOINT_STATES_TOPIC_NAME, [this](const JointState& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t i = 0; i < std::min(m.name.size(), m.position.size()); ++i) joints_[m.name[i]] = m.position[i];
  });
  link_->topics().subscribe<LaserScan>(options_.scan_topic, [this](const LaserScan& m) {
    auto scan = std::make_shared<const LaserScan>(m);
    std::lock_guard<std::mutex> lock(mutex_);
    scan_ = std::move(scan);
  }, srf_engine::QOS_SENSOR_DATA);
  follow<JointState>(srf_engine::JOINT_STATES_TOPIC_NAME, srf_engine::QOS_DEFAULT);
  follow<LaserScan>(options_.scan_topic, srf_engine::QOS_SENSOR_DATA);
  follow<Image>(options_.image_topic, srf_engine::QOS_SENSOR_DATA);
  follow<Image>(options_.depth_topic, srf_engine::QOS_SENSOR_DATA);
  for (const char* topic : {"imu", "imu/data"}) follow<Imu>(topic, srf_engine::QOS_SENSOR_DATA);
}

RealRobot::~RealRobot() {
  link_->shutdown();
  link_.reset();
  context_->executor().join();  // 넘겨 둔 것까지 끝낸다
  listener_.reset(), node_.reset();
}

template <class T>
void RealRobot::follow(const std::string& topic, srf_engine::QoS qos) {
  const auto subscription = link_->topics().subscribe<T>(topic, [this, topic, qos](const T& m) {
    arrived(topic, m.header.stamp);
    auto message = std::make_shared<T>(m);
    if constexpr (std::is_same_v<T, LaserScan>) message->header.frame_id = kLidarFrame;
    if constexpr (std::is_same_v<T, Image>) message->header.frame_id = kCameraFrame;
    // 넘겨서 낸다: 받은 자리에서 바로 내면 "남의 것" 으로 남아 문을 열었을 때 이쪽에 붙은 viz 에게 안 간다. 한 줄로 넘겨 차례를 지킨다
    strand_->post([this, topic, qos, message = std::shared_ptr<const T>(std::move(message))] { context_->topics().publish<T>(topic, message, qos); });
  }, qos);
  std::lock_guard<std::mutex> lock(mutex_);
  topics_[topic].stats = [subscription] { return subscription.stats(); };
}

void RealRobot::read_clock() {
  std::optional<srf_engine::net::ClockOffset> found;
  for (const auto& clock : link_->peer_network()->clocks())
    if (clock.hops == 0) found = clock;
  std::lock_guard<std::mutex> lock(mutex_);
  clock_ = found;
}

void RealRobot::arrived(const std::string& topic, double stamp) {
  const double now = link_->now();
  std::lock_guard<std::mutex> lock(mutex_);
  Topic& one = topics_[topic];
  std::optional<double> network, total;
  if (one.stats)
    if (const auto stats = one.stats(); stats.age >= 0.0 && !stats.age_unknown) network = stats.age;  // 엔진이 잰 것: 시계 차이를 뺐다
  if (clock_ && !clock_->simulated && std::isfinite(stamp)) total = now + clock_->offset - stamp;
  if (clock_ && clock_->simulated) network.reset();
  one.delay.add(link_->time_source().monotonic(), network, total);
  if ((topic != options_.scan_topic && topic != srf_engine::JOINT_STATES_TOPIC_NAME) || !std::isfinite(stamp)) return;
  time_ = stamp;
  robot_clock_->heard(stamp);
}

void RealRobot::drive(const Twist& speed) { link_->topics().publish(options_.drive_topic, speed, srf_engine::QOS_CMD_VEL); }

RealState RealRobot::state() const {
  const_cast<RealRobot*>(this)->read_clock();
  RealState out;
  out.connected = !link_->peer_network()->peer_endpoints().empty();
  try {
    out.body = tf_.lookup_transform("map", kLidarFrame).transform;
  } catch (const srf_tf::TransformException&) {  // 아직 위치를 못 잡았다
  }
  std::lock_guard<std::mutex> lock(mutex_);
  out.clock = clock_, out.time = time_, out.joints = joints_;
  if (clock_) out.name = clock_->name;
  for (const auto& [topic, one] : topics_)
    if (const auto summary = one.delay.summary(); summary.messages > 0) out.delays[topic] = summary;
  return out;
}

void RealRobot::add_render_instances(std::vector<render::Instance>& out) const {
  const auto now = state();
  if (!now.body) return;
  std::shared_ptr<const LaserScan> scan;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    scan = scan_;
  }
  const auto& t = now.body->translation;
  const double yaw = srf_engine::math::yaw_of(now.body->rotation);
  if (scan) {
    auto points = std::make_shared<render::PointSet>();
    points->size = 0.025F;
    for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
      const double r = scan->ranges[i], a = scan->angle_min + static_cast<double>(i) * scan->angle_increment + yaw;
      if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) continue;
      points->positions.push_back({static_cast<float>(t.x + r * std::cos(a)), static_cast<float>(t.y + r * std::sin(a)), 0.1F});  // 라이다의 높이는 모른다: 보이게만 띄운다
    }
    points->colors.assign(points->positions.size(), {230, 50, 50});
    render::Instance seen;
    seen.points = std::move(points);
    out.push_back(std::move(seen));
  }
  // 어떻게 생겼는지 모른다: 라이다의 자리에 앞을 가리키는 화살표만
  const auto here = render::Pose::translation(t.x, t.y, 0.1) * render::Pose::yaw(yaw);
  const auto add = [&](double length, double width, double x) {
    render::Instance one;
    one.mesh = render::make_box(length, width, 0.02), one.pose = here * render::Pose::translation(x, 0.0, 0.0), one.material = render::solid({0.95F, 0.45F, 0.1F});
    out.push_back(std::move(one));
  };
  add(0.08, 0.08, 0.0), add(0.2, 0.025, 0.1);
}

}  // namespace srf_twin
