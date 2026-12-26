#include "srf_twin/real/link_delay.hpp"

#include <algorithm>
#include <vector>

namespace srf_twin {

void LinkDelay::add(double arrived, std::optional<double> network, std::optional<double> total) {
  if (!samples_.empty()) longest_gap_ = std::max(longest_gap_, arrived - samples_.back().arrived);
  samples_.push_back({arrived, network, total});
  if (samples_.size() > kWindow) samples_.pop_front();
  ++messages_;
}

DelaySummary LinkDelay::summary() const {
  DelaySummary out;
  out.messages = messages_, out.longest_gap = longest_gap_;
  if (samples_.size() > 1) out.rate = static_cast<double>(samples_.size() - 1) / std::max(1e-9, samples_.back().arrived - samples_.front().arrived);
  const auto measure = [this](std::optional<double> Sample::*value, std::optional<double>& middle, std::optional<double>& worst) {
    std::vector<double> all;
    for (const Sample& s : samples_)
      if (s.*value) all.push_back(*(s.*value));
    if (all.empty()) return;
    std::sort(all.begin(), all.end());
    middle = all[all.size() / 2], worst = all[(all.size() - 1) * 95 / 100];
  };
  measure(&Sample::network, out.network, out.network_worst);
  measure(&Sample::total, out.total, out.total_worst);
  return out;
}

}  // namespace srf_twin
