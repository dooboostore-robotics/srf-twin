[English](plan.md) · 한국어

# srf-twin 계획

2026-12-23. 사용자와 같이 보면서 만든다. 여기 적은 것은 **할 일 후보와 지금까지 안 것**이지 정한 설계가 아니다.

**큰 목적** (사용자): 트윈으로 같은 세상을 맞춰 싱크 → [srf-gym](https://github.com/dooboostore-robotics/srf-gym/blob/main/README_KO.md) 에서 주행 · 집기를 RL → ONNX 두 개 → 진짜로 돌려 본다. 실기기가 없는 동안 진짜 = truth 시뮬.
**목적**: 시뮬 ↔ 리얼 맞추기 (캘리브레이션) 와 옮기기. 트윈 안에서 로봇을 주행시키는 것은 목적이 아니다.
**잣대**: 같은 자리의 진짜 센서와 시뮬 센서가 얼마나 같은가, 같은 명령에 얼마나 같게 움직이나.
**방법** (사용자): 손에 든 카메라가 아니라 **로봇을 직접 움직이면서** 리얼 → 심. 로봇이 다니고 팔을 움직이는 동안 손목 D435 가 세상을 찍고, 같은 녹화의 명령 · 관절 · 바퀴로 물리값도 맞춘다. 그래서 손목 카메라의 붙은 각도 맞추기가 가장 앞선다.
**로봇**: 분리수거 로봇 (OpenMANIPULATOR-X 터틀봇, 손목 link5 에 D435). 몸 설명은 recycling-ws 의 것 하나를 같이 쓴다.

## 할 것

### 1. world — 센서로 본 세상
- [ ] 저장한 지도 (`surface.ply`) → 시뮬 세상. 보이는 모양 = 본 면, 부딪히는 모양 = 5 cm 칸 상자
- [ ] 진짜 D435 깊이 ↔ 시뮬 D435 깊이 비교를 합격선 안으로 (가운데 3 cm · 90 % 10 cm)
- [ ] 저장한 지도 말고 실시간 센서 (토픽의 메시) 로도
- [ ] 움직인 물건을 어떻게 할지

### 2. calibration — 맞추기
- [ ] 바퀴 · 팔의 물리값 (무게 · 마찰 · 모터) 을 녹화에서 찾기
- [ ] 손목 카메라가 붙은 각도 · 자리
- [ ] 진짜 로봇의 녹화로 (지금까지는 진짜 역할을 하는 시뮬로만 했다)
- [ ] 관절의 armature (모터 회전자의 관성) 도 물리값으로. 지금 표에는 없다
- [ ] 물리값 이름을 stiffness · damping · friction · effort_limit 로 바꿀지 (저장한 `found.yaml` 도 같이 바뀐다)
- [x] 맞춘 값과 sigma 를 파일 하나로 (Isaac 쪽 calibration 의 `fit.json` 자리): 앱의 `physical_ai_twin_calibrate --robot NAME` 이 쓴다. 어느 로봇에서 쟀는지 적힌다
- [ ] 학습 쪽 robot cfg 가 `fit.json` 을 명시적으로 읽어 domain randomization 의 가운데 · 폭으로 쓴다. 기본은 비움 (손으로 적은 범위로 돌고 "재지 않은 폭" 이라고 남긴다). 적었는데 파일이 없거나 로봇이 다르면 멈춘다. 지연은 이 파일로 좁히지 않는다: 무선 구간이 들어 있지 않다

### 3. mirror — 실시간으로 따라가기
- [ ] 진짜와 복제를 나란히 보는 창 둘, 차이를 숫자로
- [ ] 트윈으로 리더 · 팔로워 조종: 노드는 [srf-teleop](https://github.com/dooboostore-robotics/srf-teleop/blob/main/README_KO.md) 의 `leader_follower` 를 그대로 쓴다. 벌어지면 멈추는 것이 먼저다

## 있는 코드 (2026-12-24 에 옮겼다)

`srf-examples/examples/physical-ai-ws/twin/` 에 있던 엔진을 동작 그대로 옮겼다. 엔진은 여기, 그것을 실행해 눈으로 확인하는 것은 physical-ai-ws 다 (사용자, 2026-12-24).

| 옛 파일 | 지금 |
|---|---|
| `map_world.*` | `world/map_world` |
| `map_world_score_main.cpp` 의 부딪힘 재기 | `world/clearance`. 시뮬 D435 의 깊이를 찍는 쪽은 앱에 남겼다: 옮기면 라이브러리가 카메라 드라이버 (realsense-srf) 에 기댄다 |
| `fit.*` · `scan_match.*` · `fingertip.hpp` | `calibration/` 의 같은 이름 |
| `calibrate_main.cpp` · `score_main.cpp` 의 셈 | `calibration/calibrate` · `calibration/score`. 인자 · 파일 읽고 쓰기는 앱 |
| `live.*` · `window.hpp` | `mirror/` 의 같은 이름. 복제 로봇은 앱이 `SimRobot` 으로 만들어 넘긴다 |
| 앱 `simulator/` 의 `Track` · `Commands` · `Recording` · `Response` · `Spread` 와 그 셈 | `track.hpp`: 위의 것들이 모두 쓰는데 라이브러리가 앱을 볼 수는 없다 |

앱에 있는 것: `truth_main` (진짜 역할) · `scene.hpp` · `twin_main` 등 실행하는 것 · 로봇의 물리값 표 · 녹화 읽기 · `map_world_main` (지도 안 주행).

## Isaac 의 개념 ↔ 우리 자리

개념과 이름은 Isaac Sim · Isaac Lab 을 따른다 (사용자, 2026-12-24). 물리는 MuJoCo, 언어는 C++.

| Isaac | 우리 | 다르게 한 것 · 까닭 |
|---|---|---|
| Scene (`World`, `InteractiveScene`) | `world` 의 `MapWorld` | 로봇은 앱이 세상에 넣는다 |
| real2sim 재구성 (NuRec: 보이는 메시 + 따로 붙인 collider) | `MapWorld`: 보이는 것 = 잰 면, 부딪히는 것 = `collision_boxes` | 상자로 한다: MuJoCo 는 메시를 볼록 껍질로 부딪힌다 |
| `Articulation` + `spawn` | `SimRobot` + `LiveOptions::spawn` | 관절 텐서가 아니라 진짜 로봇과 같은 토픽으로 몬다: 진짜와 같은 컨트롤러를 거쳐야 차이를 견줄 수 있다 |
| robot cfg (`ArticulationCfg`) | `CalibrationSetup` · `LiveOptions` (앱의 `twin/robot_cfg.hpp` 가 채운다) | – |
| actuator 의 stiffness · damping · friction · effort_limit | 앱의 물리값 표의 `jointN_gain` · `jointN_damping` · `jointN_friction` · `arm_torque_limit` | 이름은 그대로 두었다: 저장한 맞춘 값 (`found.yaml`) 의 열쇠다 |
| actuator 의 armature | 없다 | 할 일 (2. calibration) |
| actuator 의 delay (`DelayedPDActuator`) | `command_delay` · `status_delay` | 명령과 상태를 나눈다. 녹화로는 합만 보인다 |
| 센서 cfg (offset · 최소 거리) | `Lidar{offset_x, min_range}` | – |
| 시스템 식별 (같은 명령을 sim · real 에 넣고 응답을 견준다) | `calibration`: `Recording` (진짜의 명령 · 응답) → `respond` (시뮬의 응답) → `fit_arm` · `fit_base` | 진짜의 녹화를 그대로 되튼다. 응답 요약 (gain · 지연 · τ) 의 차이가 아니라 물리값을 바로 찾는다 |
| domain randomization 의 범위 | `Parameter{typical, spread}` 와 맞춘 뒤의 `sigma` | 앱이 `fit.json` 으로 쓴다. 학습 쪽이 읽는 것은 할 일 (2. calibration) |
| ground truth | 진짜 역할의 시뮬이 쓴 참 자세 | 채점만 읽는다 |

## 지금까지 안 것 (2026-12-23)

- **세상**: 첫 비교는 불합격. 지도에 안 넣은 녹화에서 차이 가운데 7.1 cm, 90 % 가 90 cm, 진짜는 보이는데 시뮬이 빈 곳 67 %. 큰 까닭 하나를 찾았다: 지도를 저장할 때 가까운 면 뒤 1.5 m 안의 이미 잰 곳을 지워 (`srf-cartographer` 의 파라미터 `occluded_clear_m`, 그때는 1.5 m 로 박혀 있었고 지금 기본은 0), 본 바닥이 "채운 면" 이 된다. 0 으로 바꿔 보면 가운데 5.7 cm, 빈 곳 45 % (아직 불합격). 잃는 것 (녹화 도중 옮긴 물건의 옛 면이 남음) 은 재지 않았다.
- **아직 모르는 것**: 책상 윗면이 시뮬에 없는 까닭, 오른쪽 벽의 30 cm 띠가 자리 오차인지 지도 오차인지. 카메라 붙은 각도는 못 쟀다.
- **물리값** (진짜 역할의 시뮬, 숨긴 값): 아는 종류의 어긋남이면 몸 자리 오차 81 → 8.9 mm (8 번 다). 합격선을 다 넘지는 못했다 (팔 굽은 길). 모델에 없는 어긋남이면 팔은 0.58 배로 줄고 몸은 1.07 배로 나아지지 않았다. 손목 카메라가 없던 때의 값이다.
- **물건 자리**: 집기 점수는 물건 자리를 안다고 치고 잰 것이다.
- 자세한 것: `srf-examples/tests/rgbd-slam/artifacts/report-1223/twin-world.md` (이 PC 에만 있다)

## 볼 것 (아직 써 보지 않았다, 라이선스 확인 안 함)

- **사용자가 준 글** (2026-12-23): https://x.com/cellinlab/status/2135567261956194408 — 폰으로 가게를 걸으며 찍으면, 물건마다 네모를 치고 오른쪽에 깨끗한 3D 가게 (선반은 반듯한 상자, 물건은 제자리에 하나씩, 걸은 길은 점선) 가 생긴다. 화면 한 장만 봤고 무엇으로 만들었는지는 모른다.
  **방향만 같다. 우리는 저것보다 좋아야 한다** (사용자): 반듯한 도형으로 바꾸지 않는다. **진짜와 같은 울퉁불퉁함** (잰 면 그대로) 을 지키면서, 물건은 하나씩 따로, 구멍은 없게
- [Scan2Sim](https://github.com/DanielTong50/3d-visualization): 폰 영상 → 물건을 하나씩 떼어 무게 · 마찰까지, MuJoCo 로 내보낸다고 한다. 빽빽한 선반은 옆 물건과 붙는다고 적혀 있다
- [DISCOVERSE](https://arxiv.org/pdf/2507.21981): 가우시안 스플래팅 + MuJoCo
- [Support2Sim](https://arxiv.org/pdf/2611.32727): 물건이 받쳐진 채로 시뮬에
- [OpenReal2Sim](https://x.com/PointsCoder/status/1989533076511207559): 사진 · 영상 → 만질 수 있는 장면

## 같이 정할 것

1. 무엇부터: 세상 · 물리값 · 따라가기. 세상이면 첫 걸음 추천 = 먼저 손목 카메라 각도를 맞추고, 로봇이 팔로 물건 하나를 여러 쪽에서 보게 해 잰 모양 그대로 시뮬에 따로 놓고 진짜 깊이와 겹쳐 본다
2. 합격선이 맞나 (가운데 3 cm · 90 % 10 cm)
3. 못 본 곳을 비울지, 채운 면으로 보일지
4. 진짜 로봇 녹화를 언제, 어떤 동작으로
