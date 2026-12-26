#pragma once
// 토픽 하나가 진짜 로봇에서 여기까지 얼마나 늦게 오는가. 시각을 재는 것은 부르는 쪽 (RealRobot) 이고 여기서는 모아서 셈한다
#include <cstdint>
#include <deque>
#include <optional>

namespace srf_twin {

struct DelaySummary {
  std::uint64_t messages = 0;
  double rate = 0.0;         // Hz
  double longest_gap = 0.0;  // s, 가장 오래 안 온 때
  // 네트워크: 로봇의 App 이 낸 때 → 여기 온 때 (두 시계의 차이는 뺐다). 못 재면 비어 있다 (로봇이 시뮬 시간으로 돈다 · 아직 시계를 못 쟀다)
  std::optional<double> network, network_worst;  // s, 가운데값 · 95 %
  // 전체: 센서가 잰 때 (header.stamp) → 여기 온 때
  std::optional<double> total, total_worst;
};

class LinkDelay {
 public:
  void add(double arrived, std::optional<double> network, std::optional<double> total);  // arrived = 여기 온 때 (단조 시계, s)
  [[nodiscard]] DelaySummary summary() const;                                            // 최근 kWindow 개로

 private:
  static constexpr std::size_t kWindow = 1000;
  struct Sample {
    double arrived;
    std::optional<double> network, total;
  };
  std::deque<Sample> samples_;
  std::uint64_t messages_ = 0;
  double longest_gap_ = 0.0;
};

}  // namespace srf_twin
