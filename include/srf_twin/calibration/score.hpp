#pragma once
// 채점: 되튼 로봇이 진짜와 얼마나 다르게 움직였나. 참 자세 (ground truth) 를 아는 곳에서만 잰다
#include <string>
#include <vector>

#include "srf_twin/calibration/fingertip.hpp"
#include "srf_twin/track.hpp"

namespace srf_twin {

struct Score {
  double joint_rms = 0.0, joint_worst = 0.0;  // rad, 팔 관절
  Spread tip;                                 // m, 손끝
  double body = 0.0, yaw = 0.0;               // m · rad, 끝난 자리
};
// readings = 진짜의 잰 관절 (fresh), truth = 진짜 몸의 참 자세, joints = 팔 관절 (fingertip 과 같은 차례)
Score score(const Track<srf_engine::msgs::JointState>& readings, const Track<srf_engine::msgs::Pose2D>& truth, const Response& twin, const std::vector<std::string>& joints, const Fingertip& fingertip);

// 스캔으로 잰 몸 자리가 참 자세와 얼마나 다른가 (재는 도구 자체의 오차)
struct ScanScore {
  Spread position, yaw;  // m · rad
};
ScanScore scan_score(const Track<srf_engine::msgs::Pose2D>& measured, const Track<srf_engine::msgs::Pose2D>& truth);

}  // namespace srf_twin
