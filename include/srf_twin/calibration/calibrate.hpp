#pragma once
// 맞추기 (system identification): 정해진 두 동작의 녹화로 시뮬 로봇의 물리값을 찾는다. 로봇에 대한 것은 모두 CalibrationSetup 으로 받는다.
//   팔 (fit_arm) → 바퀴 (fit_base, 팔에서 찾은 값에서 이어서) → 정리 (conclude)
#include <cstddef>
#include <functional>
#include <span>
#include <string>
#include <vector>

#include "srf_twin/calibration/fit.hpp"
#include "srf_twin/calibration/scan_match.hpp"
#include "srf_twin/track.hpp"

namespace srf_twin {

struct CalibrationSetup {
  std::span<const Parameter> parameters;             // 물리값의 표
  std::vector<std::size_t> arm_values, base_values;  // 팔 · 바퀴 동작으로 맞추는 값의 순번
  std::size_t command_delay, status_delay;           // 늦음의 순번 (command_delay 는 arm_values 에 든다). 왕복 하나로만 보인다 → 상태 늦음은 보통 값에 두고 명령 늦음으로 합을 맞춘다
  std::vector<std::string> arm_joints, wheel_joints;
  Lidar lidar;
  double joint_sigma, effort_sigma;                  // 잔차 1 의 크기: 관절 각 (rad) · 관절 힘 (joint_states 의 effort 단위)
  double wheel_sigma, position_sigma, yaw_sigma;     // 바퀴 각 (rad) · 스캔으로 잰 몸 자리 (m) · 방향 (rad)
  double reading_period;                             // s, 모터 상태가 새로 읽히는 주기
  std::vector<double> arm_phases, base_phases;       // s, 명령이 모터로 나가는 박자의 어긋남 후보 (녹화에는 없다)
  double delay_step;                                 // s, 박자와 같이 훑는 명령 늦음의 걸음
  // 녹화의 명령을 이 물리값의 시뮬 로봇에 phase 만큼 어긋난 박자로 되튼다. 여러 스레드에서 동시에 부른다
  std::function<Response(const Recording& recording, const std::vector<double>& values, double phase)> respond;
};

// 표의 보통 값에서 시작해 팔의 값을 찾는다. recording.commands.torque = 토크를 끄고 켠 시각. 팔 명령이 없으면 std::runtime_error
Fit fit_arm(const CalibrationSetup& setup, const Recording& recording, int threads, int iterations);
// start (표의 차례) 에서 시작해 바퀴 · 몸의 값을 찾는다. 스캔으로 몸 자리를 못 재면 std::runtime_error
Fit fit_base(const CalibrationSetup& setup, const Recording& recording, const std::vector<double>& start, int threads, int iterations);

struct Calibration {
  std::vector<double> found, sigma;  // 표의 차례. sigma = 불확실도 1σ, 못 가린 값은 보통 폭 그대로
  double round_trip_sigma = 0.0;     // s, 왕복 (명령 + 상태) 늦음의 1σ. 따로의 sigma 를 더하면 나뉘는 몫까지 두 번 센다
  bool good = false;                 // 거짓 = 잔차가 커서 찾은 값이 녹화를 설명하지 못한다
  std::string report;                // 사람이 읽는 표
};
// seconds = 맞추는 데 걸린 시간, played · driven = 팔 · 바퀴 녹화의 끝 시각 (보고서에 적는다)
Calibration conclude(const CalibrationSetup& setup, const Fit& arm, const Fit& base, double seconds, double played, double driven, int threads);

}  // namespace srf_twin
