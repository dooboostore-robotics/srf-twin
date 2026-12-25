// 채점 (score)
#include <stdexcept>
#include <string>
#include <vector>

#include "srf_twin/calibration/score.hpp"
#include "test_framework.hpp"

// 겹치는 표본이 없거나 자세가 비면 숫자 대신 오류
SRF_TEST(score_without_overlap_fails) {
  using srf_engine::msgs::Pose2D;
  const srf_twin::Fingertip fingertip(R"(<robot name="r"><link name="tip"/></robot>)", "", "tip", {"joint"});
  srf_engine::msgs::JointState state;
  state.name = {"joint"}, state.position = {0.5};
  const srf_twin::Track<Pose2D> still{{0.0, Pose2D{}}, {1.0, Pose2D{}}};
  srf_twin::Response twin;
  twin.joints = {{0.0, state}, {1.0, state}}, twin.body = still;
  CHECK_NEAR(0.0, (srf_twin::score({{0.5, state}}, still, twin, {"joint"}, fingertip).joint_rms), 1e-12);
  CHECK_THROWS_AS((srf_twin::score({{5.0, state}}, still, twin, {"joint"}, fingertip)), std::runtime_error);  // 시각이 안 겹친다
  CHECK_THROWS_AS((srf_twin::score({{0.5, state}}, {}, twin, {"joint"}, fingertip)), std::runtime_error);
  twin.body.clear();
  CHECK_THROWS_AS((srf_twin::score({{0.5, state}}, still, twin, {"joint"}, fingertip)), std::runtime_error);
}
