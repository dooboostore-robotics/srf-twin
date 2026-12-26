#pragma once
// 지금 사람에게 할 말: 로봇이 보낸 것 (Meter · Mover · LiveWorld 가 본 것) 만으로 정한다. app 은 그대로 보여 주고, 사람이 누른 것을 Twin 에 전한다
#include <string>

#include "srf_twin/calibration/meter.hpp"
#include "srf_twin/real/guide.hpp"
#include "srf_twin/real/mover.hpp"

namespace srf_twin {

struct Guidance {
  enum class Mood { Plain, Good, Warn, Bad };
  std::string thought;         // 지금 무엇이 궁금한가
  std::string order;           // 사람이 할 일, 또는 로봇이 할 일
  std::string stopped;         // 왜 섰나 · 왜 못 넘어가나. "" = 그런 일 없다
  std::string feeling;         // 지금 느끼는 것
  Mood mood = Mood::Plain;     // feeling 의
  std::string answer;          // 사람이 다 했다고 답하는 말 (Twin::confirm). "" = 답할 것이 없다: 감각으로 스스로 안다
  bool ready = false;          // 답해도 된다
  bool start = false;          // 로봇이 움직일 차례인데 사람이 아직 시작 (Twin::go) 을 안 눌렀다
  bool move_away = false;      // 기울일 쪽이 막혔다: 넓은 곳으로 옮기는 것이 먼저다
};

// guide = nullptr: 아직 스캔으로 자리를 못 잡았다. area = 본 세상 (m²), lost = 어디 있는지 놓쳤다
[[nodiscard]] Guidance guidance(const Guide* guide, const Meter::State& now, const Mover::State& moving, double area, bool lost = false);

}  // namespace srf_twin
