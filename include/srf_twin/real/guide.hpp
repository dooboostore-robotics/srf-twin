#pragma once
// 재는 데 필요한 동작들과 그 차례. 상자를 놓는 것은 사람이, 바퀴가 있으면 움직이는 것은 twin 이 한다 (Mover). 다 했는지는 로봇의 감각만 보고 안다
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"

namespace srf_twin {

struct GuideStep {
  enum class Kind { BoxMake, BoxPlace, BoxAway, TiltForward, TiltLeft, TiltBack, TiltRight, Still, Forward, Back, TurnLeft, TurnRight, Fast, LookAround } kind;
  // 무엇을 맞추는 동작인가. 장비마다 따로 다시 잴 수 있다. 차례가 뜻이 있다: 카메라가 맞아야 그것으로 상자까지의 거리를 재서 바퀴를 맞춘다
  enum class Part { Camera, Drive, Tilt, Limit, World } part = Part::World;
  double target = 0.0;         // s · m · rad. BoxPlace 는 카메라 렌즈에서 종이까지 (m, 줄자로)
  bool handheld = false;       // 바퀴가 없다 (손에 든 센서): 말이 다르고 "서 있다" 를 느슨하게 본다
  // 한 때 (메시지의 시각, s): 녹화에서 이 동작을 꺼내 쓴다
  std::optional<double> began{}, ended{};
  bool done = false, skipped = false;
  // 사람이 하는 일. 다 했는지는 사람이 알리거나 (상자 · 지도) 감각으로 안다 (기울이기) → Guide::confirm
  [[nodiscard]] bool by_hand() const { return kind <= Kind::TiltRight || kind == Kind::LookAround; }
  [[nodiscard]] bool tilts() const { return kind >= Kind::TiltForward && kind <= Kind::TiltRight; }
};

// 로봇은 세워 두고 A4 붙인 상자를 옮겨 카메라를 잰 다음 (box.hpp), 상자는 두고 로봇이 움직여 바퀴를 잰다. wheels = 관절의 각도가 온다 (없으면 손에 든 센서로 본다)
[[nodiscard]] std::vector<GuideStep> guide_steps(bool wheels);
[[nodiscard]] std::string title(const GuideStep& step);        // 화면의 글 (srf_engine::i18n 의 언어로)
[[nodiscard]] std::string instruction(const GuideStep& step);
[[nodiscard]] std::string title(GuideStep::Part part);
[[nodiscard]] const char* name(GuideStep::Kind kind);          // 파일에 적는 이름
[[nodiscard]] const char* name(GuideStep::Part part);

class Guide {
 public:
  explicit Guide(std::vector<GuideStep> steps) : steps_(std::move(steps)) {}

  // 로봇이 보낸 지금 (time 은 메시지의 시각). 시각이 앞으로 가지 않으면 버린다
  void update(double time, const srf_engine::msgs::Pose2D& body, const std::map<std::string, double>& joints);
  void confirm();  // 사람이 하는 일 (by_hand) 을 다 했다
  void skip();
  void restart();  // 처음부터
  void restart(GuideStep::Part part);  // 이것만 다시. 끝나면 아직 안 한 동작으로 간다
  void restart(std::size_t step);      // 이 동작 하나만 다시. 바퀴를 재는 움직임은 먼저 서서 상자를 본다 (Still)

  [[nodiscard]] const std::vector<GuideStep>& steps() const { return steps_; }
  [[nodiscard]] std::size_t current() const { return current_; }  // steps().size() = 다 했다
  [[nodiscard]] bool finished() const { return current_ >= steps_.size(); }
  [[nodiscard]] double progress() const { return progress_; }  // 지금 동작의 0–1
  [[nodiscard]] bool settling() const { return reached_ && !finished(); }  // 다 움직였다: 이제 서 있으면 끝난다

 private:
  void next(double time);
  void advance();
  std::vector<GuideStep> steps_;
  std::size_t current_ = 0;
  double progress_ = 0.0;
  bool reached_ = false;
  std::optional<double> last_time_, now_;  // now_ = 맨 나중 메시지의 시각
  srf_engine::msgs::Pose2D start_, last_, rest_;  // 이 동작을 시작한 자리 · 앞 자리 · 서 있기 시작한 자리
  double turned_ = 0.0, travelled_ = 0.0, busy_ = 0.0;  // rad · m · s
  double rest_since_ = 0.0;
  std::map<std::string, double> rest_joints_;
};

}  // namespace srf_twin
