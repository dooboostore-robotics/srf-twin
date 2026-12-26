#pragma once
// 진짜 로봇이 보는 대로 세상을 다시 만든다: 스캔만으로 위치를 잡고 (srf-cartographer), 뎁스와 영상을 잰 카메라 (Meter) 로 펴서 색 있는 면으로 쌓는다 (srf-point-cloud-reconstruction)
//   사진 같은 겉모습 (가우시안 스플랫, GaussianSplattingNode) 도 같이 배운다: learn 을 켠 동안의 영상으로. 저장은 그 노드의 gaussian_splatting/save (map_saver 가 부른다)
//   카메라를 재기 전에는 위치만 잡는다: 화각을 모르면 뎁스를 펼 수 없다
//   다 봤으면 save 로 surface.ply 를 적고, 그것을 MapWorld 가 부딪히기까지 되는 시뮬의 세상으로 읽는다
#include <cstddef>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_cartographer/nodes/cartographer_node.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/parameter.hpp"
#include "srf_point_cloud_reconstruction/nodes/gaussian_splatting_node.hpp"
#include "srf_point_cloud_reconstruction/nodes/point_cloud_reconstruction_node.hpp"
#include "srf_simulator/render/scene_renderer.hpp"
#include "srf_tf/tf_topics.hpp"
#include "srf_twin/calibration/sheet_sight.hpp"
#include "srf_twin/real/real_robot.hpp"

namespace srf_twin {

class LiveWorld {
 public:
  using Parameters = std::map<std::string, srf_engine::ParamValue>;
  // parameters: point_cloud_reconstruction 의 (voxel_size · fill_holes …), slam: cartographer_node 의 (submap.plugin …). 토픽과 좌표계 이름은 여기서 정한다
  explicit LiveWorld(RealRobot& robot, Parameters parameters = {}, Parameters slam = {});
  ~LiveWorld();
  LiveWorld(const LiveWorld&) = delete;
  LiveWorld& operator=(const LiveWorld&) = delete;

  // 잰 뎁스 눈과 색 눈 (Meter::State 의 depth · camera). 뎁스 눈이 달라지면 쌓은 것을 비우고 다시 쌓는다 (learn 을 켠 동안은 조금 고친 것이니 그대로 두고 앞으로 볼 것에만 쓴다). nullopt = 아직 모른다
  void see(const std::optional<CameraModel>& depth, const std::optional<CameraModel>& camera);

  // 사진을 모은다 (지도를 만드는 동안만: 재는 동안의 영상에는 상자가 있고, GPU 도 쓴다). 꺼도 모은 것으로 마저 배운다
  void learn(bool on);
  [[nodiscard]] srf_point_cloud_reconstruction::GaussianSplattingNode::Stats splats() const { return splats_.stats(); }

  // 자리를 놓치면 (로봇을 들어 옮겼다) 지도에서 넓게 다시 찾는다. 몸을 기울이거나 힘껏 도는 동안은 끈다: 스캔이 지도와 안 맞는 것이 당연하다
  void seek(bool on);
  struct Place {
    double stamp = 0.0;  // 스캔의 시각
    srf_engine::msgs::Pose2D lidar;  // map 에서
  };
  [[nodiscard]] std::optional<Place> place() const;  // 지도와 맞은 마지막 스캔

  struct State {
    bool lost = false;          // 스캔이 지도와 안 맞는다: 어디 있는지 모른다. 그동안 본 것은 쌓지 않는다
    std::uint64_t clouds = 0;
    std::size_t triangles = 0;
    std::uint64_t updates = 0;  // 면을 새로 만든 횟수
    double area = 0.0;        // m², 본 면
  };
  [[nodiscard]] State state() const;
  void add_render_instances(std::vector<srf_simulator::render::Instance>& out) const;
  void clear();                               // 지도도 세상도 비우고 지금 자리에서 처음부터
  [[nodiscard]] bool save(const std::string& ply) const;  // 지금까지의 면. 본 것이 없거나 못 쓰면 false

 private:
  void look(const srf_engine::msgs::Image& depth);
  void take_photo();
  void follow();
  RealRobot& robot_;
  mutable std::mutex mutex_;
  double time_ = 0.0;
  std::optional<CameraModel> depth_, camera_;
  std::shared_ptr<const srf_engine::msgs::Image> image_, depth_image_;  // 마지막 색 영상 · 뎁스
  bool learning_ = false, seeking_ = false;
  double scanned_at_ = 0.0;           // 마지막 스캔의 시각
  int scans_ = 0, rejected_ = 0, misses_ = 0;  // SLAM 이 본 스캔 · 못 맞춘 것 · 잇달아 못 맞춘 것
  std::optional<Place> place_;
  double photo_at_ = 0.0;             // 마지막으로 스플랫에 준 뎁스의 시각
  std::optional<CameraModel> photo_eye_;  // 그때 알린 색 눈의 자리
  std::shared_ptr<const srf_point_cloud_reconstruction::TsdfMesh> mesh_;
  std::vector<srf_simulator::render::Instance> drawn_;
  double area_ = 0.0;
  std::uint64_t updates_ = 0;
  srf_cartographer::CartographerNode slam_;
  srf_point_cloud_reconstruction::PointCloudReconstructionNode node_;
  srf_point_cloud_reconstruction::GaussianSplattingNode splats_;
  srf_engine::Publisher<srf_engine::msgs::PointCloud2> cloud_;
  srf_engine::Node watcher_;  // 맨 먼저 멈춘다
};

}  // namespace srf_twin
