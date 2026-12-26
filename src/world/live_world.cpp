#include "srf_twin/world/live_world.hpp"

#include <QImage>

#include <array>
#include <cmath>
#include <numbers>
#include <optional>
#include <span>
#include <utility>

#include "srf_engine/cloud_io.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_simulator/render/surface_instance.hpp"

namespace srf_twin {

namespace math = srf_engine::math;
namespace render = srf_simulator::render;
using srf_point_cloud_reconstruction::PointCloudReconstructionNode;
using srf_point_cloud_reconstruction::TsdfMesh;

namespace {
constexpr const char* kColorFrame = "color_eye";
constexpr int kLost = 5;        // 스캔이 잇달아 이만큼 안 맞으면 놓친 것이다
constexpr double kPair = 0.02;  // s: 색과 뎁스가 이보다 멀면 같은 때의 것이 아니다 (GaussianSplattingNode 와 같다)

// 눈의 좌표 (오른쪽 · 아래 · 앞) → 라이다
srf_engine::msgs::TransformStamped place_of(const CameraModel& eye, const char* frame) {
  srf_engine::msgs::TransformStamped out;
  out.header.frame_id = kLidarFrame, out.child_frame_id = frame;
  out.transform.translation = {eye.x, eye.y, eye.z};
  out.transform.rotation = math::multiply(math::from_rpy(eye.roll, eye.pitch, eye.yaw), math::from_rpy(-0.5 * std::numbers::pi, 0.0, -0.5 * std::numbers::pi));
  return out;
}

srf_engine::msgs::CameraInfo info_of(const CameraModel& eye, const char* frame, double stamp) {
  srf_engine::msgs::CameraInfo out;
  out.header.stamp = stamp, out.header.frame_id = frame, out.width = static_cast<std::uint32_t>(eye.width), out.height = static_cast<std::uint32_t>(eye.height);
  out.k = {eye.fx, 0.0, eye.cx, 0.0, eye.fy, eye.cy, 0.0, 0.0, 1.0};
  return out;
}

double area_of(const TsdfMesh& mesh, std::size_t triangles) {
  double sum = 0.0;
  for (std::size_t i = 0; i < triangles; ++i) {
    const auto &a = mesh.positions[mesh.triangles[i][0]], &b = mesh.positions[mesh.triangles[i][1]], &c = mesh.positions[mesh.triangles[i][2]];
    const double u[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]}, v[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    sum += 0.5 * std::hypot(u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]);
  }
  return sum;
}
}  // namespace

LiveWorld::LiveWorld(RealRobot& robot, Parameters parameters, Parameters slam) : robot_(robot),
    slam_(robot.context(), "twin_slam", [&] {
      slam.insert_or_assign("mode", std::string("mapping"));
      slam.insert_or_assign("scan_topic", robot.options().scan_topic), slam.insert_or_assign("points_topic", std::string());
      slam.insert_or_assign("map_frame", std::string("map")), slam.insert_or_assign("odom_frame", std::string("start")), slam.insert_or_assign("tracking_frame", std::string(kLidarFrame));
      // 바퀴를 모른다: 앞 자리에서 시작해 스캔마다 맞춘다. 창 = 스캔 한 장 (0.1 s) 동안 움직일 수 있는 만큼
      slam.insert_or_assign("odom_static", true);
      slam.try_emplace("matcher.translation_delta_cost_weight", 0.0), slam.try_emplace("matcher.rotation_delta_cost_weight", 0.0);
      slam.try_emplace("linear_search_window", 0.1), slam.try_emplace("angular_search_window", 0.2);
      slam.try_emplace("relocalize_linear_window", 3.0);  // m, 놓치면 (seek) 이만큼까지 · 모든 방향으로 찾는다
      return std::move(slam);
    }()),
    node_(robot.context(), "point_cloud_reconstruction", [&] {
      parameters.insert_or_assign("cloud_topic", std::string("twin_cloud")), parameters.insert_or_assign("base_frame", std::string(kLidarFrame)), parameters.insert_or_assign("map_frame", std::string("map"));
      parameters.insert_or_assign("slam_status_topic", std::string("slam_status"));  // SLAM 이 새로 시작하면 (clear) 세상도 비운다
      parameters.try_emplace("enable_objects", false), parameters.try_emplace("enable_floor", false);
      return std::move(parameters);
    }()),
    splats_(robot.context(), "gaussian_splatting", {{"color_topic", std::string("twin_color/image")}, {"depth_topic", std::string("twin_depth/image")}, {"slam_status_topic", std::string("slam_status")},
                                                    {"odom_frame", std::string("map")}, {"base_frame", std::string(kLidarFrame)}}),  // 바퀴를 모른다: 움직임은 map 에서만 보인다 (start 는 라이다에 붙어 있다)
    watcher_(robot.context(), "twin_world") {
  srf_engine::msgs::TransformStamped still;
  still.header.frame_id = "start", still.child_frame_id = kLidarFrame, still.transform.rotation.w = 1.0;
  srf_tf::StaticTransformBroadcaster(watcher_).send_transform(still);
  cloud_ = watcher_.create_publisher<srf_engine::msgs::PointCloud2>("twin_cloud", srf_engine::QOS_SENSOR_DATA);
  watcher_.subscribe<srf_engine::msgs::Image>(robot.options().image_topic, [this](const srf_engine::msgs::Image& m) {
    auto image = std::make_shared<const srf_engine::msgs::Image>(m);
    std::lock_guard<std::mutex> lock(mutex_);
    image_ = std::move(image);
    take_photo();
  }, srf_engine::QOS_SENSOR_DATA);
  watcher_.subscribe<srf_engine::msgs::Image>(robot.options().depth_topic, [this](const srf_engine::msgs::Image& m) { look(m); }, srf_engine::QOS_SENSOR_DATA);
  node_.set_mesh_listener([this](std::shared_ptr<const TsdfMesh> mesh) {
    const std::span<const std::array<std::uint32_t, 3>> all(mesh->triangles), seen = all.first(all.size() - mesh->filled), filled = all.last(mesh->filled);
    std::vector<render::Instance> drawn;
    if (auto instance = render::surface_instance(mesh->positions, mesh->normals, mesh->colors, seen)) drawn.push_back(std::move(*instance));
    if (auto instance = render::surface_instance(mesh->positions, mesh->normals, mesh->colors, filled)) {  // 짐작한 면은 옅게 (MapWorld 와 같다)
      instance->material.blend = render::Blend::Alpha, instance->material.see_through = true, instance->material.opacity = 0.35F;
      drawn.push_back(std::move(*instance));
    }
    const double area = area_of(*mesh, seen.size());
    std::lock_guard<std::mutex> lock(mutex_);
    mesh_ = std::move(mesh), drawn_ = std::move(drawn), area_ = area, ++updates_;
  });
  watcher_.subscribe<srf_engine::msgs::LaserScan>(robot.options().scan_topic, [this](const srf_engine::msgs::LaserScan& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    scanned_at_ = m.header.stamp;
  }, srf_engine::QOS_SENSOR_DATA);
  watcher_.create_wall_timer(0.01, [this] { follow(); });
  watcher_.create_wall_timer(0.5, [this] {  // 로봇을 다시 켰다 (시각이 뒤로 갔다): 앞의 것은 자리가 맞지 않는다
    const auto real = robot_.state();
    if (!real.time) return;
    if (*real.time < time_ - 1.0) clear();
    time_ = *real.time;
  });
}

LiveWorld::~LiveWorld() {
  watcher_.shutdown();
  node_.set_mesh_listener(nullptr);
}

void LiveWorld::see(const std::optional<CameraModel>& depth, const std::optional<CameraModel>& camera) {
  bool keep = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    camera_ = camera;
    if (!depth && !depth_) return;
    if (depth && depth_ && std::abs(depth->fx / depth_->fx - 1.0) < 0.005 && std::hypot(depth->x - depth_->x, depth->y - depth_->y, depth->z - depth_->z) < 0.004 && std::abs(depth->pitch - depth_->pitch) + std::abs(depth->yaw - depth_->yaw) < 0.005) return;
    keep = learning_ && depth && depth_;
    depth_ = depth;
    if (!keep) mesh_.reset(), drawn_.clear(), area_ = 0.0;
  }
  if (depth) srf_tf::StaticTransformBroadcaster(watcher_).send_transform(place_of(*depth, kCameraFrame));
  if (keep) return;
  node_.reset();
  (void)watcher_.call_service<srf_engine::msgs::TriggerRequest, srf_engine::msgs::TriggerResponse>("gaussian_splatting/reset", {});
}

void LiveWorld::seek(bool on) {
  if (std::lock_guard<std::mutex> lock(mutex_); std::exchange(seeking_, on) == on) return;
  robot_.context().parameters().set(slam_.name(), "relocalize_after_rejects", std::int64_t{on ? kLost : 0});
}

std::optional<LiveWorld::Place> LiveWorld::place() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return place_;
}

// SLAM 이 스캔을 하나 더 보았으면: 맞았나, 어디인가. 스캔 (10 Hz) 보다 자주 본다
void LiveWorld::follow() {
  const int scans = slam_.scans(), rejected = slam_.rejected();
  const auto at = slam_.map_to_odom();  // start 는 라이다에 붙어 있다: 곧 라이다의 자리
  std::lock_guard<std::mutex> lock(mutex_);
  if (scans == scans_) return;
  const bool missed = scans > scans_ && rejected - rejected_ >= scans - scans_;
  misses_ = missed ? misses_ + scans - scans_ : 0, scans_ = scans, rejected_ = rejected;
  if (!missed) place_ = Place{scanned_at_, {at[0], at[1], at[2]}};
}

void LiveWorld::learn(bool on) {
  std::lock_guard<std::mutex> lock(mutex_);
  learning_ = on;
}

// 같은 때의 색과 뎁스가 다 왔으면 스플랫에 준다 (어느 쪽이 먼저 올지 모른다). 로봇이 말한 값이 아니라 잰 눈으로. mutex_ 아래에서 부른다
void LiveWorld::take_photo() {
  if (!learning_ || misses_ > 0 || !depth_ || !camera_ || !image_ || !depth_image_) return;
  const double stamp = depth_image_->header.stamp;
  if (stamp == photo_at_ || std::abs(image_->header.stamp - stamp) > kPair) return;
  const QImage colors = picture_of(*image_).convertToFormat(QImage::Format_RGB888);
  if (colors.width() != camera_->width || colors.height() != camera_->height) return;
  photo_at_ = stamp;
  if (photo_eye_ != camera_) {
    photo_eye_ = camera_;
    srf_tf::StaticTransformBroadcaster(watcher_).send_transform(place_of(*camera_, kColorFrame));
  }
  srf_engine::msgs::Image color, depth = *depth_image_;
  color.header.stamp = image_->header.stamp, color.header.frame_id = kColorFrame, depth.header.frame_id = kCameraFrame;
  color.encoding = "rgb8", color.width = static_cast<std::uint32_t>(colors.width()), color.height = static_cast<std::uint32_t>(colors.height()), color.step = static_cast<std::uint32_t>(colors.bytesPerLine());
  color.data.assign(colors.constBits(), colors.constBits() + colors.sizeInBytes());
  watcher_.publish("twin_color/camera_info", info_of(*camera_, kColorFrame, color.header.stamp), srf_engine::QOS_SENSOR_DATA);
  watcher_.publish("twin_depth/camera_info", info_of(*depth_, kCameraFrame, stamp), srf_engine::QOS_SENSOR_DATA);
  watcher_.publish("twin_color/image", std::move(color), srf_engine::QOS_SENSOR_DATA);
  watcher_.publish("twin_depth/image", std::move(depth), srf_engine::QOS_SENSOR_DATA);
}

void LiveWorld::look(const srf_engine::msgs::Image& depth) {
  std::optional<CameraModel> eye, camera;
  std::shared_ptr<const srf_engine::msgs::Image> image;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (misses_ > 0) return;  // 어디서 본 것인지 모른다
    eye = depth_, camera = camera_, image = image_;
  }
  if (!eye || depth.encoding != "16UC1" || depth.data.size() < static_cast<std::size_t>(depth.step) * depth.height || static_cast<int>(depth.width) != eye->width || static_cast<int>(depth.height) != eye->height) return;
  if (std::lock_guard<std::mutex> lock(mutex_); learning_) {
    depth_image_ = std::make_shared<const srf_engine::msgs::Image>(depth);
    take_photo();
  }
  const QImage colors = image ? picture_of(*image) : QImage();
  const bool painted = camera && colors.width() == camera->width && colors.height() == camera->height;
  const auto turn = math::from_rpy(eye->roll, eye->pitch, eye->yaw);
  std::vector<std::array<float, 3>> points;
  std::vector<std::array<std::uint8_t, 3>> rgb;
  for (std::uint32_t v = 0; v < depth.height; v += 2)
    for (std::uint32_t u = 0; u < depth.width; u += 2) {
      const std::size_t at = static_cast<std::size_t>(v) * depth.step + static_cast<std::size_t>(u) * 2;
      const double z = 0.001 * (depth.data[at] | depth.data[at + 1] << 8);
      if (z <= 0.0) continue;
      const double right = (u - eye->cx) / eye->fx * z, down = (v - eye->cy) / eye->fy * z;
      points.push_back({static_cast<float>(right), static_cast<float>(down), static_cast<float>(z)});
      QRgb color = qRgb(160, 160, 160);  // 색 눈이 못 보는 곳
      if (painted) {
        const auto at = math::rotate(turn, srf_engine::msgs::Vector3{z, -right, -down});
        if (const auto pixel = project(*camera, {at.x + eye->x, at.y + eye->y, at.z + eye->z}, 0.0, 0.0); pixel && (*pixel)[0] >= 0.0 && (*pixel)[1] >= 0.0 && (*pixel)[0] < camera->width - 0.5 && (*pixel)[1] < camera->height - 0.5)
          color = colors.pixel(static_cast<int>(std::lround((*pixel)[0])), static_cast<int>(std::lround((*pixel)[1])));
      }
      rgb.push_back({static_cast<std::uint8_t>(qRed(color)), static_cast<std::uint8_t>(qGreen(color)), static_cast<std::uint8_t>(qBlue(color))});
    }
  cloud_.publish(srf_engine::make_cloud(points, rgb, kCameraFrame, depth.header.stamp));
}

LiveWorld::State LiveWorld::state() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return {misses_ >= kLost, node_.stats().clouds, mesh_ ? mesh_->triangles.size() - mesh_->filled : 0, updates_, area_};
}

void LiveWorld::add_render_instances(std::vector<render::Instance>& out) const {
  std::lock_guard<std::mutex> lock(mutex_);
  out.insert(out.end(), drawn_.begin(), drawn_.end());
}

void LiveWorld::clear() {
  auto& parameters = robot_.context().parameters();  // 쉬었다 다시: 지금 자리에서 새 지도를 시작한다. slam_status 를 듣는 node_ 도 비운다
  parameters.set(slam_.name(), "mode", std::string("idle")), parameters.set(slam_.name(), "mode", std::string("mapping"));
  std::lock_guard<std::mutex> lock(mutex_);
  mesh_.reset(), drawn_.clear(), area_ = 0.0;
}

bool LiveWorld::save(const std::string& ply) const {
  std::shared_ptr<const TsdfMesh> mesh;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    mesh = mesh_;
  }
  if (!mesh || mesh->triangles.size() == mesh->filled) return false;
  return srf_engine::write_ply(ply, srf_engine::make_cloud(mesh->positions, mesh->colors, "map", robot_.context().now()), {mesh->triangles, mesh->filled});
}

}  // namespace srf_twin
