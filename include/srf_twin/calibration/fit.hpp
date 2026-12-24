#pragma once
// 되틀기로 물리값 찾기: 잔차 (녹화 − 되틀기)/σ 와 (값 − 보통 값)/폭 의 최소제곱. 기울기는 유한 차분, 걸음은 Levenberg–Marquardt
#include <cstddef>
#include <functional>
#include <span>
#include <vector>

namespace srf_twin {

// 물리값 하나. 로봇마다의 표는 앱이 준다
//   typical = 데이터시트 · URDF 로 아는 보통 값, spread = 로봇마다 그만큼 다를 수 있는 폭 (1σ), why = 폭의 근거
struct Parameter {
  const char* name;
  const char* unit;
  double typical, spread;
  const char* why;
};

struct Fit {
  std::vector<double> found;                     // 표의 차례, 안 맞춘 값은 start 그대로
  std::vector<std::size_t> free;                 // 맞춘 값의 순번
  std::vector<double> sigma;                     // 그 값의 불확실도 (1σ, 값의 단위)
  std::vector<std::vector<double>> correlation;  // 서로 바꿔치기되는 정도 (−1 ~ 1)
  double before = 0.0, after = 0.0;              // 잔차 제곱 평균 (σ 단위)
  int replays = 0;                               // 되틀기 횟수
};

// table = 물리값의 표, start = 시작 값 (표의 차례). residuals = 물리값 → 잔차들 (길이가 늘 같다). 여러 스레드 (threads) 에서 동시에 부른다. least_step = 유한 차분 걸음을 어디까지 줄이나 (폭의 몫, 처음 0.8): 응답이 매끄러우면 작게. iterations = 많아야 이만큼 (1 이상)
Fit fit(std::span<const Parameter> table, const std::vector<double>& start, std::vector<std::size_t> free, const std::function<std::vector<double>(const std::vector<double>&)>& residuals, int threads, double least_step, int iterations);

}  // namespace srf_twin
