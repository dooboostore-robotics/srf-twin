#include "srf_twin/real/guidance.hpp"

#include <cmath>
#include <numbers>

#include "srf_engine/util/i18n.hpp"
#include "srf_twin/calibration/box.hpp"

namespace srf_twin {

namespace i18n = srf_engine::i18n;
using Kind = GuideStep::Kind;
using Mood = Guidance::Mood;

namespace {
constexpr double kDegree = std::numbers::pi / 180.0;

std::string wonder(const GuideStep& step) {
  switch (step.kind) {
    case Kind::BoxMake: return i18n::tr("srf-twin.wonder.box_make");
    case Kind::BoxPlace: return i18n::tr(step.target == kBoxSpots[0] ? i18n::tr_later("srf-twin.wonder.box_first") : step.target == kBoxSpots[1] ? i18n::tr_later("srf-twin.wonder.box_second") : i18n::tr_later("srf-twin.wonder.box_last"));
    case Kind::Still: return i18n::tr("srf-twin.wonder.still");
    case Kind::Forward: return i18n::tr("srf-twin.wonder.forward");
    case Kind::Back: return i18n::tr("srf-twin.wonder.back");
    case Kind::TurnLeft: return i18n::tr("srf-twin.wonder.turn_left");
    case Kind::TurnRight: return i18n::tr("srf-twin.wonder.turn_right");
    case Kind::TiltForward: return i18n::tr("srf-twin.wonder.tilt_forward");
    case Kind::TiltLeft: return i18n::tr("srf-twin.wonder.tilt_left");
    case Kind::TiltBack: return i18n::tr("srf-twin.wonder.tilt_back");
    case Kind::TiltRight: return i18n::tr("srf-twin.wonder.tilt_right");
    case Kind::Fast: return i18n::tr("srf-twin.wonder.fast");
    case Kind::BoxAway: return i18n::tr("srf-twin.wonder.box_away");
    case Kind::LookAround: return i18n::tr("srf-twin.wonder.look_around");
  }
  return {};
}

std::string answer(Kind kind) {
  switch (kind) {
    case Kind::BoxMake: return i18n::tr("srf-twin.answer.box_make");
    case Kind::BoxPlace: return i18n::tr("srf-twin.answer.box_place");
    case Kind::BoxAway: return i18n::tr("srf-twin.answer.box_away");
    case Kind::LookAround: return i18n::tr("srf-twin.answer.look_around");
    default: return {};
  }
}

// 기울였는데 못 쓴 까닭
std::string why(Meter::Again again) {
  switch (again) {
    case Meter::Again::More: return i18n::text("srf-twin.again.more", kTiltEnough / kDegree);
    case Meter::Again::Slower: return i18n::tr("srf-twin.again.slower");
    case Meter::Again::OtherWay: return i18n::tr("srf-twin.again.other_way");
    case Meter::Again::NoFloor: return i18n::tr("srf-twin.again.no_floor");
    case Meter::Again::No: break;
  }
  return {};
}

void feel(Guidance& out, const GuideStep& step, const Meter::State& now) {
  const auto say = [&out](Mood mood, std::string text) { out.mood = mood, out.feeling = std::move(text); };
  if (step.kind == Kind::BoxPlace) {
    if (!now.seen || !now.box) say(Mood::Bad, i18n::tr("srf-twin.feel.no_box"));
    else if (!now.placed && std::abs(now.box->x - step.target) < 0.2 * step.target) say(Mood::Plain, i18n::tr("srf-twin.feel.box_moves"));
    else if (!now.placed) say(Mood::Bad, i18n::text("srf-twin.feel.box_elsewhere", now.box->x));
    else if (now.spots >= 2 && std::abs(now.box->x - step.target) > 0.03) say(Mood::Warn, i18n::text("srf-twin.feel.box_off", step.target, now.box->x));
    else say(Mood::Good, i18n::tr("srf-twin.feel.box"));
  } else if (step.tilts()) {
    if (!now.tilt) say(Mood::Plain, i18n::tr("srf-twin.feel.no_imu"));
    else say(*now.tilt > kTiltEnough ? Mood::Good : Mood::Plain, i18n::text("srf-twin.feel.tilt", *now.tilt / kDegree));
  } else if (step.part == GuideStep::Part::Drive) {
    if (!now.box) say(Mood::Plain, i18n::tr("srf-twin.feel.drive_no_box"));
    else if (!now.forward) say(Mood::Plain, i18n::text("srf-twin.feel.box_range", std::hypot(now.box->x, now.box->y)));
    else say(Mood::Plain, i18n::text(*now.forward >= 0.0 ? "srf-twin.feel.box_nearer" : "srf-twin.feel.box_farther", std::hypot(now.box->x, now.box->y), std::abs(*now.forward) * 100.0));
  }
}
}  // namespace

Guidance guidance(const Guide* guide, const Meter::State& now, const Mover::State& moving, double area, bool lost) {
  Guidance out;
  if (guide == nullptr) {
    out.thought = i18n::tr("srf-twin.wonder.waking"), out.order = i18n::tr("srf-twin.wonder.waking_do");
    return out;
  }
  if (guide->finished()) {
    out.thought = i18n::tr("srf-twin.wonder.finished"), out.order = i18n::tr("srf-twin.wonder.finished_do");
    return out;
  }
  const GuideStep& step = guide->steps()[guide->current()];
  out.thought = wonder(step), out.order = instruction(step), out.stopped = moving.stopped;
  feel(out, step, now);
  if (step.tilts()) {
    out.stopped = why(now.again), out.move_away = now.tight || now.again == Meter::Again::NoFloor;
    if (now.tight) out.thought = i18n::tr("srf-twin.wonder.too_tight"), out.order = i18n::text("srf-twin.wonder.too_tight_do", title(step)), out.feeling.clear();
  }
  if (step.kind == Kind::LookAround) out.mood = Mood::Good, out.feeling = i18n::text("srf-twin.feel.mapping", area);
  if (lost && !step.tilts() && step.kind != Kind::Fast) out.mood = Mood::Warn, out.feeling = i18n::tr("srf-twin.feel.lost");
  out.answer = answer(step.kind);
  out.ready = !out.answer.empty() && (step.kind != Kind::BoxPlace || now.placed) && (step.kind != Kind::LookAround || area > 0.0);
  out.start = !step.by_hand() && !step.handheld && !moving.moving;
  return out;
}

}  // namespace srf_twin
