#include "srf_twin/twin.hpp"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/i18n.hpp"
#include "srf_engine/util/json.hpp"

namespace srf_twin {

namespace {
double wall() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
}  // namespace

Twin::Twin(RealRobot& robot, LiveWorld& world, std::string directory) : robot_(robot), world_(world), directory_(std::move(directory)),
    saver_(robot.context(), "map_saver", {{"maps_directory", directory_ + "/maps"}, {"map_surface_topic", std::string()}}),  // surface.ply 는 save_map 이 면까지 적는다
    catalog_(robot.context(), "map_catalog", {{"maps_directory", directory_ + "/maps"}, {"map_marker", std::string()}}),
    meter_(robot), node_(robot.context(), "twin_guide") {
  node_.subscribe<srf_engine::msgs::LaserScan>(robot.options().scan_topic, [this](const auto& m) { mover_.scanned(m, wall()); }, srf_engine::QOS_SENSOR_DATA);
  node_.subscribe<srf_engine::msgs::Image>(robot.options().depth_topic, [this](const auto& m) {
    if (const auto eye = meter_.state().depth) mover_.looked(m, *eye, wall());
  }, srf_engine::QOS_SENSOR_DATA);
  node_.create_wall_timer(0.05, [this] { follow(); });
}

Twin::~Twin() {
  node_.shutdown();
  if (driven_) robot_.drive({});
}

void Twin::follow() {
  const auto now = robot_.state();
  std::lock_guard<std::mutex> lock(mutex_);
  const GuideStep* step = nullptr;
  if (now.body && now.time && now.connected) {
    if (!guide_ || (guide_->steps().front().handheld && !now.joints.empty())) guide_.emplace(guide_steps(!now.joints.empty()));  // 관절이 늦게 오면 로봇에 맞는 지침으로 바꾼다
    const auto* doing = guide_->finished() ? nullptr : &guide_->steps()[guide_->current()];
    const bool stands = guide_->settling() || (doing != nullptr && doing->kind == GuideStep::Kind::Still && guide_->progress() > 0.9);
    if (!(doing != nullptr && doing->part == GuideStep::Part::Drive && stands && meter_.state().looking))  // 영상이 느려도 상자를 다 보고 나서 넘어간다
      guide_->update(*now.time, {now.body->translation.x, now.body->translation.y, srf_engine::math::yaw_of(now.body->rotation)}, now.joints);
    if (!guide_->finished()) step = &guide_->steps()[guide_->current()];
    if (step != nullptr && step->kind == GuideStep::Kind::BoxPlace) meter_.set(Meter::Task::Camera, step->target);
    else if (step != nullptr && step->tilts()) {
      meter_.set(Meter::Task::Tilt, static_cast<double>(static_cast<int>(step->kind) - static_cast<int>(GuideStep::Kind::TiltForward)));
      if (meter_.state().tilted) guide_->confirm(), step = nullptr;
    } else if (step != nullptr && step->kind == GuideStep::Kind::Fast) {
      if (!fast_) mover_.stop();  // 빠르다: 이어서 하지 않고 사람이 다시 누르기를 기다린다
      meter_.set(Meter::Task::Limit);
    } else meter_.set(step != nullptr && step->part == GuideStep::Part::Drive ? Meter::Task::Drive : Meter::Task::None);
    fast_ = step != nullptr && step->kind == GuideStep::Kind::Fast;
  }
  const auto known = meter_.state();
  world_.see(known.depth, known.camera);
  const auto speed = mover_.command(step, guide_ && guide_->settling(), wall());
  const bool moving = mover_.state().moving;
  if (moving || driven_) robot_.drive(speed);
  meter_.commanded(speed.linear.x != 0.0 || speed.angular.z != 0.0);
  driven_ = moving;
}

std::optional<Guide> Twin::guide() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return guide_;
}

bool Twin::confirm() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!guide_ || guide_->finished() || guide_->steps()[guide_->current()].tilts()) return false;  // 기울인 것은 스스로 안다
  if (guide_->steps()[guide_->current()].kind == GuideStep::Kind::BoxPlace && !meter_.keep()) return false;
  if (guide_->steps()[guide_->current()].kind == GuideStep::Kind::BoxAway) world_.clear();  // 상자가 든 세상은 버린다
  guide_->confirm();
  return true;
}

void Twin::skip() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (guide_) guide_->skip();
}

void Twin::restart() {
  std::lock_guard<std::mutex> lock(mutex_);
  mover_.stop();
  meter_.forget_camera();
  if (guide_) guide_->restart();
}

void Twin::restart(GuideStep::Part part) {
  std::lock_guard<std::mutex> lock(mutex_);
  mover_.stop();
  if (part == GuideStep::Part::Camera) {  // 바퀴는 카메라로 잰 것이다: 같이 다시
    meter_.forget_camera();
    if (guide_) guide_->restart(GuideStep::Part::Limit), guide_->restart(GuideStep::Part::Drive);
  }
  if (part == GuideStep::Part::Drive) {  // 한계의 속도는 바퀴의 크기로 센다
    meter_.forget_drive();
    if (guide_) guide_->restart(GuideStep::Part::Limit);
  }
  if (part == GuideStep::Part::Limit) meter_.forget_limit();
  if (part == GuideStep::Part::Tilt) meter_.forget_tilt();
  if (guide_) guide_->restart(part);
}

std::string Twin::surface_path() const { return (std::filesystem::path(directory_) / "surface.ply").string(); }

std::string Twin::save_map(const std::string& name) {
  namespace i18n = srf_engine::i18n;
  if (!robot_.state().body) return i18n::tr("srf-twin.map.no_map");
  std::filesystem::create_directories(std::filesystem::path(directory_) / "maps");
  srf_map::SaveMapRequest request;
  request.map_url = name;
  if (!node_.call_service<srf_map::SaveMapRequest, srf_map::SaveMapResponse>("map_catalog/save_map", request).result) return catalog_.status();
  const auto ply = std::filesystem::path(directory_) / "maps" / catalog_.loaded_name() / "surface.ply";
  return world_.save(ply.string()) ? std::string() : i18n::tr("srf-twin.map.no_surface");
}

bool Twin::save() {
  std::filesystem::create_directories(directory_);
  const auto real = robot_.state();
  const auto guide = this->guide();
  const std::string path = (std::filesystem::path(directory_) / "guide.yaml").string();
  std::ofstream out(path);
  out << "# 진짜 로봇에서 잰 것. 시각은 로봇의 메시지 시각 (s), 늦음은 s\nrobot: " << srf_engine::Json(real.name).dump() << "\n";
  if (real.clock) out << "clock: {simulated: " << (real.clock->simulated ? "true" : "false") << ", offset: " << real.clock->offset << ", uncertainty: " << real.clock->uncertainty << "}\n";
  out << "delays:\n";
  const auto write = [&](const char* name, const std::optional<double>& middle, const std::optional<double>& worst) {
    if (middle) out << ", " << name << ": {median: " << *middle << ", p95: " << *worst << "}";
  };
  for (const auto& [topic, d] : real.delays) {
    out << "  " << topic << ": {rate: " << d.rate << ", longest_gap: " << d.longest_gap;
    write("network", d.network, d.network_worst), write("total", d.total, d.total_worst);
    out << "}\n";
  }
  const auto measured = meter_.state();
  if (measured.spots > 0) {  // 상자로 잰 것 (m · rad)
    out << "measured:\n";
    for (const auto& [name, one] : measured.values) out << "  " << name << ": {value: " << one.value << ", sigma: " << one.sigma << "}\n";
  }
  if (guide) {
    out << "guide:\n" << std::fixed;
    for (const auto& step : guide->steps()) {
      if (step.by_hand() && step.kind != GuideStep::Kind::BoxPlace) continue;
      out << "  - {part: " << name(step.part) << ", step: " << name(step.kind);
      if (step.kind == GuideStep::Kind::BoxPlace) {  // ended = 놓았다고 한 때: 그때의 영상에 상자가 그 자리에 있다
        out << ", distance: " << step.target;
        if (step.ended && !step.skipped) out << ", ended: " << *step.ended;
      } else if (step.ended && !step.skipped) out << ", began: " << *step.began << ", ended: " << *step.ended;
      out << "}\n";
    }
  }
  if (const auto urdf = meter_.urdf(); !urdf.empty()) std::ofstream(std::filesystem::path(directory_) / "robot.urdf") << urdf;
  if (!out.flush()) throw std::runtime_error(path + ": 쓰지 못했다");
  return world_.save(surface_path());
}

}  // namespace srf_twin
