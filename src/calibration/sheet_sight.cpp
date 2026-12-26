#include "srf_twin/calibration/sheet_sight.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "srf_engine/math.hpp"
#include "srf_twin/calibration/least_squares.hpp"
#include "srf_twin/calibration/box.hpp"

namespace srf_twin {

namespace math = srf_engine::math;

namespace {
constexpr double kLine = 0.01;      // m, 매직으로 그은 줄의 폭
constexpr double kPixel = 0.3;      // px, 줄 하나를 읽는 오차 (1σ)
constexpr int kSamples = 24;        // 줄마다
constexpr double kContrast = 0.35;  // 흰 종이보다 이 몫은 어두워야 줄 · 변이다

struct Line {
  double across0, up0, across1, up1;
  bool bar;           // 검은 줄 (가운데를 찾는다). 아니면 종이의 변 (흰 안쪽 → 어두운 바깥)
  double out0, out1;  // 종이 위에서 줄에 수직인 방향. 변이면 바깥쪽
  double skip;        // 0–1, 다른 줄과 만나는 자리 (둘레 7 % 는 안 본다). −1 = 없음
};
constexpr double kHalf = kPaperShort / 2.0;
constexpr std::array<Line, 5> kLines{{
    {0.0, 0.015, 0.0, kPaperLong - 0.01, true, 1.0, 0.0, (kPaperLong / 2.0 - 0.015) / (kPaperLong - 0.025)},
    {-kHalf + 0.01, kPaperLong / 2.0, kHalf - 0.01, kPaperLong / 2.0, true, 0.0, 1.0, 0.5},
    {kHalf, 0.02, kHalf, kPaperLong - 0.01, false, 1.0, 0.0, (kPaperLong / 2.0 - 0.02) / (kPaperLong - 0.03)},
    {-kHalf, 0.02, -kHalf, kPaperLong - 0.01, false, -1.0, 0.0, (kPaperLong / 2.0 - 0.02) / (kPaperLong - 0.03)},
    {-kHalf + 0.01, kPaperLong, kHalf - 0.01, kPaperLong, false, 0.0, 1.0, 0.5},
}};

struct Seen {
  double across, up, u, v, nu, nv, along, offset;
};

// 어림한 자리에서 수직으로 훑어 줄 (변) 까지의 거리 (px). 못 찾으면 nullopt
std::optional<double> offset_to(const GrayImage& image, double u, double v, double nu, double nv, bool bar, double half, double search, double white) {
  const auto dark = [&](double at) { return std::clamp(1.0 - image.at(u + at * nu, v + at * nv) / white, 0.0, 1.0); };
  double best = 0.0, where = 0.0;
  for (double at = -search; at <= search; at += 0.5) {
    double score;
    if (bar) score = dark(at) - std::max(dark(at - half - 2.0), dark(at + half + 2.0));
    else score = 0.5 * (dark(at + 0.8) + dark(at + 1.6)) - std::max({dark(at - 1.5), dark(at - 3.0), dark(at - 5.0)});  // 안쪽은 넓게 희다
    score -= 0.1 * std::abs(at) / std::max(1.0, search);  // 비슷하면 가까운 것
    if (score > best) best = score, where = at;
  }
  if (best < kContrast) return std::nullopt;
  if (bar) {  // 어두운 정도의 무게 중심
    double sum = 0.0, moment = 0.0;
    for (int pass = 0; pass < 2; ++pass) {
      sum = moment = 0.0;
      for (double k = -half - 1.5; k <= half + 1.5; k += 0.25) {
        const double weight = std::max(0.0, dark(where + k) - 0.1);
        sum += weight, moment += weight * k;
      }
      if (sum <= 0.0) return std::nullopt;
      where += moment / sum;
    }
    return where;
  }
  // 변: 안쪽 흰 값과 바깥쪽 가장 어두운 값의 가운데를 지나는 자리
  double deepest = 0.0;
  for (double k = 0.0; k <= 2.5; k += 0.25) deepest = std::max(deepest, dark(where + k));
  const double inside = 0.5 * (dark(where - 3.0) + dark(where - 4.0)), middle = 0.5 * (inside + deepest);
  for (double k = -2.5; k <= 2.5; k += 0.25)
    if (const double a = dark(where + k), b = dark(where + k + 0.25); a < middle && b >= middle) return where + k + 0.25 * (middle - a) / (b - a);
  return std::nullopt;
}
}  // namespace

double GrayImage::at(double u, double v) const {
  u = std::clamp(u, 0.0, width - 1.001), v = std::clamp(v, 0.0, height - 1.001);
  const int x = static_cast<int>(u), y = static_cast<int>(v);
  const double a = u - x, b = v - y;
  const auto* p = &pixels[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) + static_cast<std::size_t>(x)];
  return (1.0 - b) * ((1.0 - a) * p[0] + a * p[1]) + b * ((1.0 - a) * p[width] + a * p[width + 1]);
}

std::optional<std::array<double, 2>> project(const CameraModel& c, const SheetPose& s, double across, double up) {
  const auto on_sheet = math::rotate(math::from_rpy(s.roll, s.pitch, s.yaw), srf_engine::msgs::Vector3{0.0, across, up});
  const auto seen = math::rotate(math::conjugate(math::from_rpy(c.roll, c.pitch, c.yaw)), srf_engine::msgs::Vector3{s.x + on_sheet.x - c.x, s.y + on_sheet.y - c.y, s.z + on_sheet.z - c.z});
  if (seen.x < 0.02) return std::nullopt;
  const double a = -seen.y / seen.x, b = -seen.z / seen.x, r2 = a * a + b * b;
  const auto& d = c.distortion;
  const double radial = 1.0 + r2 * (d[0] + r2 * (d[1] + r2 * d[4]));
  return std::array{c.cx + c.fx * (a * radial + 2.0 * d[2] * a * b + d[3] * (r2 + 2.0 * a * a)), c.cy + c.fy * (b * radial + d[2] * (r2 + 2.0 * b * b) + 2.0 * d[3] * a * b)};
}

namespace {
std::optional<SheetSight> look(const GrayImage& image, const CameraModel& camera, const SheetPose& sheet, double search, bool edges) {
  // 흰 종이의 밝기: 네 칸의 가운데 (어림한 자리)
  std::vector<double> whites;
  for (const double a : {-0.5, 0.5})
    for (const double b : {0.25, 0.75})
      if (const auto p = project(camera, sheet, a * kHalf, b * kPaperLong)) whites.push_back(image.at((*p)[0], (*p)[1]));
  if (whites.empty()) return std::nullopt;
  std::sort(whites.begin(), whites.end());
  const double white = whites[whites.size() - 1 - whites.size() / 4];
  if (white < 40.0) return std::nullopt;

  SheetSight out;
  for (std::size_t index = 0; index < kLines.size(); ++index) {
    const Line& line = kLines[index];
    if (!line.bar && !edges) continue;
    std::vector<Seen> seen;
    int asked = 0;
    for (int i = 0; i < kSamples; ++i) {
      const double along = (i + 0.5) / kSamples;
      if (std::abs(along - line.skip) < 0.07) continue;
      const double across = line.across0 + along * (line.across1 - line.across0), up = line.up0 + along * (line.up1 - line.up0);
      const auto here = project(camera, sheet, across, up), out_of = project(camera, sheet, across + 0.001 * line.out0, up + 0.001 * line.out1);
      const auto next = project(camera, sheet, across + 0.001 * line.out1, up + 0.001 * line.out0);
      if (!here || !out_of || !next) continue;
      const auto [u, v] = *here;
      if (u < 3.0 || v < 3.0 || u > image.width - 4.0 || v > image.height - 4.0) continue;
      // 화면에서 줄에 수직인 방향
      double nu = -((*next)[1] - v), nv = (*next)[0] - u;
      const double length = std::hypot(nu, nv), du = (*out_of)[0] - u, dv = (*out_of)[1] - v;
      if (length < 1e-9) continue;
      nu /= length, nv /= length;
      if (nu * du + nv * dv < 0.0) nu = -nu, nv = -nv;
      const double per_metre = 1000.0 * (nu * du + nv * dv);
      if (per_metre < 30.0) continue;  // 너무 멀거나 비스듬하다
      ++asked;
      if (const auto offset = offset_to(image, u, v, nu, nv, line.bar, 0.5 * kLine * per_metre, search, white)) {
        const double at_u = u + *offset * nu, at_v = v + *offset * nv;
        if (at_u > 3.0 && at_v > 3.0 && at_u < image.width - 4.0 && at_v < image.height - 4.0) seen.push_back({across, up, at_u, at_v, nu, nv, along, *offset});
      }
    }
    // 거리는 줄을 따라 곧게 바뀐다: 두 표본을 잇는 줄 가운데 가장 많은 표본이 따르는 것
    std::vector<std::size_t> best;
    for (std::size_t i = 0; i < seen.size(); ++i)
      for (std::size_t j = i + 3; j < seen.size(); ++j) {
        const double slope = (seen[j].offset - seen[i].offset) / (seen[j].along - seen[i].along);
        std::vector<std::size_t> agree;
        for (std::size_t k = 0; k < seen.size(); ++k)
          if (std::abs(seen[i].offset + slope * (seen[k].along - seen[i].along) - seen[k].offset) < 0.8) agree.push_back(k);
        if (agree.size() > best.size()) best = std::move(agree);
      }
    const bool found = best.size() >= 6 && static_cast<double>(best.size()) >= 0.5 * asked;
    if (!found && index < 4) return std::nullopt;  // 위의 변은 가까우면 화면 밖이다
    if (!found) continue;
    const double weight = 1.0 / (kPixel * std::sqrt(static_cast<double>(best.size()) / 2.0));
    for (const auto k : best) out.samples.push_back({seen[k].across, seen[k].up, seen[k].u, seen[k].v, seen[k].nu, seen[k].nv, weight});
    out.lines.push_back({seen[best.front()].u, seen[best.front()].v, seen[best.back()].u, seen[best.back()].v});
  }
  return out;
}

// 찾은 줄에 맞게 종이의 자리를 옮긴다 (카메라는 그대로)
SheetPose settle(const CameraModel& camera, const SheetPose& guess, const SheetSight& sight, bool distance) {
  const std::vector<double> spread{distance ? 0.3 : 0.001, 0.3, 0.1, 0.1, distance ? 0.1 : 0.001, distance ? 0.2 : 0.001};
  const auto at = [&](const std::vector<double>& p) { return SheetPose{guess.x + p[0], guess.y + p[1], guess.z + p[2], guess.roll + p[3], guess.pitch + p[4], guess.yaw + p[5]}; };
  const auto solved = least_squares(std::vector<double>(6, 0.0), spread, [&](const std::vector<double>& p, std::vector<double>& r) {
    for (const auto& one : sight.samples) {
      const auto pixel = project(camera, at(p), one.across, one.up);
      r.push_back(pixel ? one.weight * (((*pixel)[0] - one.u) * one.normal_u + ((*pixel)[1] - one.v) * one.normal_v) : 100.0);
    }
  }, 8);
  return at(solved.found);
}
}  // namespace

SheetPose locate_sheet(const CameraModel& camera, const SheetPose& guess, const SheetSight& sight) {
  const auto at = [&](const std::vector<double>& p) { return SheetPose{guess.x + p[0], guess.y + p[1], p[3], p[4], p[5], guess.yaw + p[2]}; };
  const double tilt = 0.5 * std::numbers::pi / 180.0;
  const auto solved = least_squares(std::vector<double>(6, 0.0), {0.5, 0.5, 0.5, 0.002, tilt, tilt}, [&](const std::vector<double>& p, std::vector<double>& r) {
    for (const auto& one : sight.samples) {
      const auto pixel = project(camera, at(p), one.across, one.up);
      r.push_back(pixel ? one.weight * (((*pixel)[0] - one.u) * one.normal_u + ((*pixel)[1] - one.v) * one.normal_v) : 100.0);
    }
  }, 10);
  return at(solved.found);
}

std::optional<SheetSight> find_sheet(const GrayImage& image, const CameraModel& camera, const SheetPose& sheet, double search) {
  // 십자부터 넓게 찾아 옮겨 놓고, 변까지 좁게 다시 본다
  auto sight = look(image, camera, sheet, search, false);
  if (!sight) return std::nullopt;
  SheetPose at = settle(camera, sheet, *sight, false);
  for (const double around : {std::max(6.0, 0.7 * search), 5.0, 3.0}) {
    sight = look(image, camera, at, around, true);
    if (!sight) return std::nullopt;
    at = settle(camera, at, *sight, true);
  }
  // 다섯 줄이 한 장의 종이처럼 놓여 있나: 아니면 다른 것을 본 것이다
  double sum = 0.0;
  for (const auto& one : sight->samples) {
    const auto pixel = project(camera, at, one.across, one.up);
    if (!pixel) return std::nullopt;
    sum += std::pow(((*pixel)[0] - one.u) * one.normal_u + ((*pixel)[1] - one.v) * one.normal_v, 2);
  }
  if (std::sqrt(sum / static_cast<double>(sight->samples.size())) > 1.0) return std::nullopt;
  sight->pose = at;
  return sight;
}

CameraModel nominal_camera(int width, int height) {
  const double focal = 0.5 * width / std::tan(35.0 * std::numbers::pi / 180.0);
  return {.width = width, .height = height, .fx = focal, .fy = focal, .cx = 0.5 * (width - 1), .cy = 0.5 * (height - 1)};
}

std::optional<SheetSight> search_sheet(const GrayImage& image, double distance) {
  constexpr double kGap = 40.0;  // px, 훑는 간격
  const auto camera = nominal_camera(image.width, image.height);
  for (const double scale : {0.9, 1.15, 0.7, 1.5}) {  // 화각이 다르면 다른 거리에 있는 것처럼 보인다 (52° – 92°)
    const double x = scale * distance;
    for (double u = 0.0; u <= 0.3 * image.width; u += kGap)
      for (double v = 0.0; v <= 0.5 * image.height; v += kGap)
        for (const double du : {u, -u}) {
          for (const double dv : {v, -v}) {
            if (auto found = find_sheet(image, camera, {x, -du * x / camera.fx, -dv * x / camera.fy - 0.5 * kPaperLong}, 25.0)) return found;
            if (v == 0.0) break;
          }
          if (u == 0.0) break;
        }
  }
  return std::nullopt;
}

}  // namespace srf_twin
