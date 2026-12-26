#pragma once
// twin 의 가운데: 로봇이 보낸 것으로 지침 (guide.hpp) 을 넘기고, 다 하면 잰 것을 남긴다. 화면은 app 이 그린다
#include <future>
#include <mutex>
#include <optional>
#include <string>

#include "srf_engine/node.hpp"
#include "srf_map/nodes/map_catalog_node.hpp"
#include "srf_map/nodes/map_saver_node.hpp"
#include "srf_twin/calibration/meter.hpp"
#include "srf_twin/real/guidance.hpp"
#include "srf_twin/real/guide.hpp"
#include "srf_twin/real/mover.hpp"
#include "srf_twin/real/real_robot.hpp"
#include "srf_twin/world/live_world.hpp"

namespace srf_twin {

class Twin {
 public:
  // directory: save 가 적는 폴더 — surface.ply (세상, MapWorld 가 읽는다) · guide.yaml (동작마다 한 때 · 지연 · 잰 값) · robot.urdf (알아낸 몸, 주행까지 쟀을 때)
  //   · maps/<이름>/ (save_map). map_saver · map_catalog 가 이 twin 의 App 에 있다: 웹 지도 패널의 "다른 로봇에서 지도 복사" 로 로봇에 옮긴다
  Twin(RealRobot& robot, LiveWorld& world, std::string directory);
  ~Twin();

  [[nodiscard]] std::optional<Guide> guide() const;  // 스캔으로 아직 자리를 못 잡았으면 nullopt
  [[nodiscard]] Guidance guidance() const;           // 지금 사람에게 할 말. 화면은 이것을 그린다
  // 로봇이 움직인다! 지금 동작부터 사람이 할 일이 나올 때까지 이어서 한다. 앞이 막히거나 스캔이 끊기면 선다 (Mover)
  void go() { mover_.start(); }
  void stop() { mover_.stop(); }
  void steer(const srf_engine::msgs::Twist& wanted);  // 지도를 만들 때 (LookAround) 사람이 몬다. 누르고 있는 동안 계속 부른다: 0.3 s 끊기면 선다
  [[nodiscard]] Mover::State moving() const { return mover_.state(); }
  [[nodiscard]] Meter::State measured() const { return meter_.state(); }  // 상자로 잰 값들
  bool confirm();  // 사람이 하는 일을 다 했다. 상자가 시킨 자리에 안 보이거나, 지도를 다 만들었다는데 (LookAround) 저장하지 못했으면 false (넘어가지 않는다). 지도 · 세상 · 몸의 저장은 여기서 한다
  void skip();
  void restart();
  void restart(std::size_t step);      // 이 동작 하나만 다시 (Guide::steps 의 번호). 잰 다른 값은 남는다
  void restart(GuideStep::Part part);  // 이 장비만 다시
  [[nodiscard]] bool save();  // 본 세상이 없으면 guide.yaml 만 적고 false
  [[nodiscard]] std::string surface_path() const;
  // 로봇이 쓰는 지도 폴더 (srf-map): map.yaml · map.pgm 은 로봇의 2D 지도 그대로, surface.ply 는 여기서 만든 세상의 면, splats.ply 는 사진 같은 겉모습 (뎁스 카메라가 있을 때. 뒤에서 적고, 다 배우면 한 번 더 적는다). 셋이 같은 좌표계 (map) 라 로봇이 바로 불러온다
  //   name "" = 날짜-시각. 못 하면 까닭 ("" = 저장했다)
  [[nodiscard]] std::string save_map(const std::string& name = {});

 private:
  void follow();
  void finish_splats();
  RealRobot& robot_;
  LiveWorld& world_;
  std::string directory_;
  mutable std::mutex mutex_;
  std::optional<Guide> guide_;
  std::string unsaved_;  // 지도를 왜 저장하지 못했나 (화면의 글)
  std::string splats_;   // 다 배우면 다시 적을 splats.ply. "" = 없다
  std::future<void> writing_;
  Mover mover_;
  bool fast_ = false;    // 앞 동작이 Fast 였다
  srf_engine::msgs::Twist wanted_;
  double wanted_at_ = -1e9;
  bool driven_ = false;  // 앞에 속도를 보냈다: 그치면 0 을 한 번 보낸다
  srf_map::MapSaverNode saver_;
  srf_map::MapCatalogNode catalog_;
  Meter meter_;
  srf_engine::Node node_;  // 맨 먼저 멈춘다
};

}  // namespace srf_twin
