#pragma once
// 작은 최소제곱 (값 수십 개): 잔차 (σ 로 나눈 것) 와 (값 − 처음)/폭 을 함께 줄인다. 기울기는 유한 차분, 크게 벗어난 잔차는 덜 믿는다 (Huber)
//   fit.hpp 는 로봇을 되틀어 맞추는 느린 문제용이다 (넓은 차분 걸음 · 표본의 무게가 다르다)
#include <functional>
#include <vector>

namespace srf_twin {

struct Solution {
  std::vector<double> found;
  std::vector<std::vector<double>> covariance;
  double residual = 0.0;  // 잔차의 RMS (σ 단위)
};

[[nodiscard]] std::vector<std::vector<double>> inverse(std::vector<std::vector<double>> matrix);  // 역행렬이 없으면 std::runtime_error

// residuals: 값 → 잔차를 뒤에 붙인다 (늘 같은 길이). spread = 처음 값이 이만큼 다를 수 있다 (1σ)
[[nodiscard]] Solution least_squares(const std::vector<double>& start, const std::vector<double>& spread, const std::function<void(const std::vector<double>&, std::vector<double>&)>& residuals, int iterations = 12);

}  // namespace srf_twin
