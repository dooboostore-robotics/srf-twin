// 맞추기 계산 (fit)
#include <cmath>
#include <vector>

#include "srf_twin/calibration/fit.hpp"
#include "test_framework.hpp"

// 잔차에 나타나는 값은 찾고, 안 나타나는 값은 보통 값 · 보통 폭 그대로 남는다 ("가릴 수 없음")
SRF_TEST(fit_finds_what_the_residuals_show) {
  const std::vector<srf_twin::Parameter> table{{"gain", "N·m/rad", 30.0, 4.0, ""}, {"zero", "rad", 0.0, 0.0087, ""}, {"grip_force", "N", 10.0, 2.0, ""}};
  const std::vector<double> hidden{35.0, 0.01, 10.0};
  const auto residuals = [&](const std::vector<double>& p) {
    std::vector<double> out;
    for (int i = 0; i < 4000; ++i) out.push_back((p[0] - hidden[0]) * std::sin(0.01 * i) + (p[1] - hidden[1]) * 1e3 * std::cos(0.013 * i));
    return out;
  };
  const auto fit = srf_twin::fit(table, {30.0, 0.0, 10.0}, {0, 1, 2}, residuals, 2, 0.1, 16);
  CHECK_NEAR(hidden[0], fit.found[0], 0.1);
  CHECK_NEAR(hidden[1], fit.found[1], 2e-4);
  CHECK(fit.sigma[0] < 0.5 * table[0].spread);
  CHECK_NEAR(table[2].typical, fit.found[2], 1e-6);
  CHECK_NEAR(table[2].spread, fit.sigma[2], 1e-6);
}
