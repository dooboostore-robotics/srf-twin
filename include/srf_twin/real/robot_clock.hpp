#pragma once
// 이쪽 노드들의 시계 = 로봇이 보낸 시각. 로봇의 시계는 이 PC 와 다르고 (시뮬 로봇은 0 부터 센다), 이 PC 의 시각으로 낸 map → odom 은 로봇의 메시지와 짝이 안 맞는다
//   타이머는 이 PC 의 시계로 돈다. 로봇을 다시 켜면 시각이 뒤로 가는데 srf_engine::SimulatedTimeSource 는 뒤로 못 가서 따로 둔다
#include <algorithm>
#include <mutex>

#include "srf_engine/time/time.hpp"

namespace srf_twin {

class RobotClock final : public srf_engine::TimeSource {
 public:
  void heard(double stamp) {  // 로봇의 메시지가 왔다
    std::lock_guard<std::mutex> lock(mutex_);
    if (stamp < shown_ - 1.0) shown_ = stamp;  // 로봇을 다시 켰다
    stamp_ = stamp, at_ = system_.monotonic();
  }
  [[nodiscard]] double now() const override {  // 끊기면 0.1 초 뒤에 선다. 잔떨림으로는 뒤로 안 간다
    std::lock_guard<std::mutex> lock(mutex_);
    return shown_ = std::max(shown_, stamp_ + std::min(0.1, system_.monotonic() - at_));
  }
  [[nodiscard]] double monotonic() const override { return system_.monotonic(); }
  [[nodiscard]] bool realtime() const override { return true; }

 private:
  srf_engine::SystemTimeSource system_;
  mutable std::mutex mutex_;
  double stamp_ = 0.0, at_ = 0.0;
  mutable double shown_ = 0.0;
};

}  // namespace srf_twin
