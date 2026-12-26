#include "srf_twin/calibration/least_squares.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace srf_twin {

std::vector<std::vector<double>> inverse(std::vector<std::vector<double>> a) {
  const std::size_t n = a.size();
  std::vector<std::vector<double>> out(n, std::vector<double>(n));
  for (std::size_t i = 0; i < n; ++i) out[i][i] = 1.0;
  for (std::size_t i = 0; i < n; ++i) {
    std::size_t pivot = i;
    for (std::size_t k = i + 1; k < n; ++k) if (std::abs(a[k][i]) > std::abs(a[pivot][i])) pivot = k;
    if (std::abs(a[pivot][i]) < 1e-12) throw std::runtime_error("맞추기: 역행렬이 없다");
    std::swap(a[i], a[pivot]), std::swap(out[i], out[pivot]);
    const double by = a[i][i];
    for (std::size_t j = 0; j < n; ++j) a[i][j] /= by, out[i][j] /= by;
    for (std::size_t k = 0; k < n; ++k) {
      if (k == i || a[k][i] == 0.0) continue;
      const double f = a[k][i];
      for (std::size_t j = 0; j < n; ++j) a[k][j] -= f * a[i][j], out[k][j] -= f * out[i][j];
    }
  }
  return out;
}

Solution least_squares(const std::vector<double>& start, const std::vector<double>& spread, const std::function<void(const std::vector<double>&, std::vector<double>&)>& residuals, int iterations) {
  constexpr double kHuber = 3.0, kStep = 1e-4;
  const std::size_t n = start.size();
  std::vector<double> u(n);  // (값 − 처음) / 폭
  const auto evaluate = [&](const std::vector<double>& at) {
    std::vector<double> values(n), r;
    for (std::size_t i = 0; i < n; ++i) values[i] = start[i] + at[i] * spread[i];
    residuals(values, r);
    return r;
  };
  const auto cost = [&](const std::vector<double>& r, const std::vector<double>& at) {
    double sum = 0.0;
    for (const double v : r) sum += std::abs(v) < kHuber ? v * v : kHuber * (2.0 * std::abs(v) - kHuber);
    for (const double v : at) sum += v * v;
    return sum;
  };
  auto r = evaluate(u);
  std::vector<std::vector<double>> h;
  double damping = 1e-4;
  for (int iteration = 0; iteration < iterations; ++iteration) {
    std::vector<std::vector<double>> jacobian(n);
    for (std::size_t i = 0; i < n; ++i) {
      auto at = u;
      at[i] += kStep;
      jacobian[i] = evaluate(at);
      for (std::size_t k = 0; k < r.size(); ++k) jacobian[i][k] = (jacobian[i][k] - r[k]) / kStep;
    }
    h.assign(n, std::vector<double>(n));
    std::vector<double> g(u);
    for (std::size_t k = 0; k < r.size(); ++k) {
      const double trust = std::abs(r[k]) < kHuber ? 1.0 : kHuber / std::abs(r[k]);
      for (std::size_t i = 0; i < n; ++i) {
        if (jacobian[i][k] == 0.0) continue;
        g[i] += trust * jacobian[i][k] * r[k];
        for (std::size_t j = i; j < n; ++j) h[i][j] += trust * jacobian[i][k] * jacobian[j][k];
      }
    }
    for (std::size_t i = 0; i < n; ++i) {
      h[i][i] += 1.0;
      for (std::size_t j = 0; j < i; ++j) h[i][j] = h[j][i];
    }
    const double old = cost(r, u);
    double gained = 0.0;
    for (int attempt = 0; attempt < 6; ++attempt) {
      auto damped = h;
      for (std::size_t i = 0; i < n; ++i) damped[i][i] *= 1.0 + damping;
      const auto inverted = inverse(std::move(damped));
      auto at = u;
      for (std::size_t i = 0; i < n; ++i)
        for (std::size_t j = 0; j < n; ++j) at[i] -= inverted[i][j] * g[j];
      auto tried = evaluate(at);
      if (const double now = cost(tried, at); now < old) {
        gained = (old - now) / old, u = std::move(at), r = std::move(tried), damping = std::max(1e-9, 0.1 * damping);
        break;
      }
      damping *= 10.0;
    }
    if (gained < 1e-5) break;
  }
  Solution out;
  out.covariance = inverse(h);
  for (std::size_t i = 0; i < n; ++i) {
    out.found.push_back(start[i] + u[i] * spread[i]);
    for (std::size_t j = 0; j < n; ++j) out.covariance[i][j] *= spread[i] * spread[j];
  }
  for (const double v : r) out.residual += v * v;
  out.residual = r.empty() ? 0.0 : std::sqrt(out.residual / static_cast<double>(r.size()));
  return out;
}

}  // namespace srf_twin
