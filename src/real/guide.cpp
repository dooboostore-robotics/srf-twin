#include "srf_twin/real/guide.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "srf_engine/util/i18n.hpp"
#include "srf_twin/calibration/box.hpp"

namespace srf_twin {

namespace i18n = srf_engine::i18n;
using Kind = GuideStep::Kind;

namespace {
constexpr double kPi = std::numbers::pi, kDegree = kPi / 180.0;
constexpr double kRest = 1.0;       // s, 동작 끝에 이만큼 서 있어야 끝난다: 늦게 따라오는 것까지 녹화에 든다
constexpr double kNear = 0.1;       // m, 앞뒤로 갈 때 모자라도 되는 몫
double distance(const srf_engine::msgs::Pose2D& a, const srf_engine::msgs::Pose2D& b) { return std::hypot(a.x - b.x, a.y - b.y); }
}  // namespace

std::vector<GuideStep> guide_steps(bool wheels) {
  std::vector<GuideStep> out;
  auto part = GuideStep::Part::World;
  const auto add = [&](Kind kind, double target) { out.push_back({.kind = kind, .part = part, .target = target, .handheld = !wheels}); };
  if (wheels) {
    part = GuideStep::Part::Camera;
    add(Kind::BoxMake, 0.0);
    for (const double spot : kBoxSpots) add(Kind::BoxPlace, spot);
    part = GuideStep::Part::Drive;
    add(Kind::Still, 3.0);
    add(Kind::Forward, kBoxDrive), add(Kind::Back, 2.0 * kBoxDrive);
    add(Kind::TurnLeft, 2.0 * kPi), add(Kind::TurnRight, 2.0 * kPi);
    part = GuideStep::Part::Tilt;
    for (const auto kind : {Kind::TiltForward, Kind::TiltLeft, Kind::TiltBack, Kind::TiltRight}) add(kind, 15.0 * kDegree);
    part = GuideStep::Part::Limit;
    add(Kind::Fast, 4.0);
    part = GuideStep::Part::World;
    add(Kind::BoxAway, 0.0);
  } else {
    add(Kind::Still, 5.0), add(Kind::TurnLeft, 2.0 * kPi), add(Kind::TurnRight, 2.0 * kPi);
  }
  add(Kind::LookAround, 6.0);
  return out;
}

const char* name(Kind kind) {
  switch (kind) {
    case Kind::BoxMake: return "box_make";
    case Kind::BoxPlace: return "box_place";
    case Kind::BoxAway: return "box_away";
    case Kind::TiltForward: return "tilt_forward";
    case Kind::TiltLeft: return "tilt_left";
    case Kind::TiltBack: return "tilt_back";
    case Kind::TiltRight: return "tilt_right";
    case Kind::Still: return "still";
    case Kind::Forward: return "forward";
    case Kind::Back: return "back";
    case Kind::TurnLeft: return "turn_left";
    case Kind::TurnRight: return "turn_right";
    case Kind::Fast: return "fast";
    case Kind::LookAround: return "look_around";
  }
  return "";
}

std::string title(const GuideStep& step) {
  switch (step.kind) {
    case Kind::BoxMake: return i18n::tr("srf-twin.guide.box_make");
    case Kind::BoxPlace: return i18n::text("srf-twin.guide.box_place", step.target);
    case Kind::BoxAway: return i18n::tr("srf-twin.guide.box_away");
    case Kind::TiltForward: return i18n::tr("srf-twin.guide.tilt_forward");
    case Kind::TiltLeft: return i18n::tr("srf-twin.guide.tilt_left");
    case Kind::TiltBack: return i18n::tr("srf-twin.guide.tilt_back");
    case Kind::TiltRight: return i18n::tr("srf-twin.guide.tilt_right");
    case Kind::Still: return i18n::tr("srf-twin.guide.still");
    case Kind::Forward: return i18n::tr("srf-twin.guide.forward");
    case Kind::Back: return i18n::tr("srf-twin.guide.back");
    case Kind::TurnLeft: return i18n::tr("srf-twin.guide.turn_left");
    case Kind::TurnRight: return i18n::tr("srf-twin.guide.turn_right");
    case Kind::Fast: return i18n::tr("srf-twin.guide.fast");
    case Kind::LookAround: return i18n::tr("srf-twin.guide.look_around");
  }
  return {};
}

const char* name(GuideStep::Part part) {
  using Part = GuideStep::Part;
  switch (part) {
    case Part::Camera: return "camera";
    case Part::Drive: return "drive";
    case Part::Tilt: return "tilt";
    case Part::Limit: return "limit";
    case Part::World: return "world";
  }
  return "";
}

std::string title(GuideStep::Part part) {
  using Part = GuideStep::Part;
  switch (part) {
    case Part::Camera: return i18n::tr("srf-twin.guide.part_camera");
    case Part::Drive: return i18n::tr("srf-twin.guide.part_drive");
    case Part::Tilt: return i18n::tr("srf-twin.guide.part_tilt");
    case Part::Limit: return i18n::tr("srf-twin.guide.part_limit");
    case Part::World: return i18n::tr("srf-twin.guide.part_world");
  }
  return {};
}

std::string instruction(const GuideStep& step) {
  switch (step.kind) {
    case Kind::BoxMake: return i18n::tr("srf-twin.guide.box_make_do");
    case Kind::BoxPlace: return i18n::text("srf-twin.guide.box_place_do", step.target);
    case Kind::BoxAway: return i18n::tr("srf-twin.guide.box_away_do");
    case Kind::TiltForward: return i18n::text("srf-twin.guide.tilt_forward_do", step.target / kDegree);
    case Kind::TiltLeft: return i18n::text("srf-twin.guide.tilt_left_do", step.target / kDegree);
    case Kind::TiltBack: return i18n::text("srf-twin.guide.tilt_back_do", step.target / kDegree);
    case Kind::TiltRight: return i18n::text("srf-twin.guide.tilt_right_do", step.target / kDegree);
    case Kind::Still: return step.handheld ? i18n::text("srf-twin.guide.still_hold", step.target) : i18n::text("srf-twin.guide.still_stand", step.target);
    case Kind::Forward: return i18n::text("srf-twin.guide.forward_drive", step.target);
    case Kind::Back: return i18n::text("srf-twin.guide.back_drive", step.target);
    case Kind::TurnLeft: return i18n::tr(step.handheld ? i18n::tr_later("srf-twin.guide.turn_left_hold") : i18n::tr_later("srf-twin.guide.turn_left_drive"));
    case Kind::TurnRight: return i18n::tr(step.handheld ? i18n::tr_later("srf-twin.guide.turn_right_hold") : i18n::tr_later("srf-twin.guide.turn_right_drive"));
    case Kind::Fast: return i18n::text("srf-twin.guide.fast_drive", step.target);
    case Kind::LookAround: return step.handheld ? i18n::text("srf-twin.guide.look_around_hold", step.target) : i18n::tr("srf-twin.guide.look_around_drive");
  }
  return {};
}

void Guide::advance() {  // 다음에 할 동작: 아직 안 한 것. 뒤에 없으면 앞에서 찾는다
  const auto left = [](const GuideStep& step) { return !step.done && !step.skipped; };
  const auto here = steps_.begin() + static_cast<std::ptrdiff_t>(current_);
  auto step = std::find_if(here, steps_.end(), left);
  if (step == steps_.end()) step = std::find_if(steps_.begin(), here, left);
  current_ = step == here && !left(*here) ? steps_.size() : static_cast<std::size_t>(step - steps_.begin());
  progress_ = 0.0, reached_ = false, last_time_.reset();
}

void Guide::next(double time) {
  steps_[current_].ended = time, steps_[current_].done = true;
  advance();
}

void Guide::confirm() {
  if (finished() || !steps_[current_].by_hand()) return;
  steps_[current_].ended = now_, steps_[current_].done = true;
  advance();
}

void Guide::skip() {
  if (finished()) return;
  steps_[current_].skipped = true;
  advance();
}

void Guide::restart() {
  for (auto& step : steps_) step.began.reset(), step.ended.reset(), step.done = step.skipped = false;
  current_ = 0, progress_ = 0.0, reached_ = false, last_time_.reset();
}

void Guide::restart(GuideStep::Part part) {
  const auto first = std::find_if(steps_.begin(), steps_.end(), [part](const GuideStep& step) { return step.part == part; });
  if (first == steps_.end()) return;
  for (auto& step : steps_)
    if (step.part == part) step.began.reset(), step.ended.reset(), step.done = step.skipped = false;
  current_ = static_cast<std::size_t>(first - steps_.begin()), progress_ = 0.0, reached_ = false, last_time_.reset();
}

void Guide::restart(std::size_t step) {
  if (step >= steps_.size()) return;
  const auto again = [this](std::size_t i) { steps_[i].began.reset(), steps_[i].ended.reset(), steps_[i].done = steps_[i].skipped = false; };
  again(step), current_ = step;
  if (steps_[step].part == GuideStep::Part::Drive)
    while (current_ > 0 && steps_[current_].kind != Kind::Still) --current_;
  again(current_);
  progress_ = 0.0, reached_ = false, last_time_.reset();
}

void Guide::update(double time, const srf_engine::msgs::Pose2D& body, const std::map<std::string, double>& joints) {
  if (finished()) return;
  now_ = time;
  GuideStep& step = steps_[current_];
  if (step.by_hand() && step.kind != Kind::LookAround) return;
  if (last_time_ && time < *last_time_ - 1.0) last_time_.reset();  // 로봇을 다시 켰다: 이 동작을 처음부터
  if (!last_time_) {
    last_time_ = time, start_ = last_ = rest_ = body, rest_since_ = time, rest_joints_ = joints;
    turned_ = travelled_ = busy_ = progress_ = 0.0, reached_ = false, step.began = time;
    return;
  }
  if (time <= *last_time_) return;
  const double passed = time - *last_time_;
  last_time_ = time;
  turned_ += std::remainder(body.theta - last_.theta, 2.0 * kPi);
  if (const double moved = distance(body, last_); moved > 0.02) travelled_ += moved, last_.x = body.x, last_.y = body.y;  // 떨림은 거리로 세지 않는다
  last_.theta = body.theta;

  const bool rolls = !step.handheld && !joints.empty();  // 바퀴의 각도가 오면 자리는 안 본다: SLAM 이 고치면 서 있어도 움직인다
  const bool moved = (!rolls && (distance(body, rest_) > (step.handheld ? 0.05 : 0.01) || std::abs(std::remainder(body.theta - rest_.theta, 2.0 * kPi)) > (step.handheld ? 5.0 : 1.0) * kDegree)) ||
                     std::any_of(joints.begin(), joints.end(), [this](const auto& joint) {
                       const auto before = rest_joints_.find(joint.first);
                       return before == rest_joints_.end() || std::abs(joint.second - before->second) > 0.03;
                     });
  if (moved) busy_ += passed;
  if (moved) rest_ = body, rest_joints_ = joints, rest_since_ = time;
  const double rested = time - rest_since_;

  const double along = (body.x - start_.x) * std::cos(start_.theta) + (body.y - start_.y) * std::sin(start_.theta);
  double done = 0.0;
  switch (step.kind) {
    case Kind::BoxMake: case Kind::BoxPlace: case Kind::BoxAway: case Kind::TiltForward: case Kind::TiltLeft: case Kind::TiltBack: case Kind::TiltRight: return;  // confirm 이 넘긴다
    case Kind::Still: progress_ = std::min(1.0, rested / step.target); if (rested >= step.target) step.began = rest_since_, next(time); return;
    case Kind::Forward: done = along / (step.target - kNear); break;
    case Kind::Back: done = -along / (step.target - kNear); break;
    case Kind::TurnLeft: done = turned_ / (step.target - 10.0 * kDegree); break;
    case Kind::TurnRight: done = -turned_ / (step.target - 10.0 * kDegree); break;
    case Kind::Fast: done = busy_ / step.target; break;  // 너무 빨라 스캔으로 잡은 자리는 못 믿는다
    case Kind::LookAround: progress_ = std::min(1.0, travelled_ / step.target); return;  // 얼마나 다녔나만 센다. 지도가 다 됐는지는 사람이 정한다 (confirm)
  }
  progress_ = std::clamp(std::max(progress_, done), 0.0, 1.0);
  reached_ = reached_ || done >= 1.0;
  if (reached_ && rested >= kRest) next(time);
}

}  // namespace srf_twin
