[English](README.md) · 한국어

# srf-twin — 진짜 로봇과 그 세상을 시뮬레이터 안에 그대로

> **요약**: 디지털 트윈의 엔진. [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator) (MuJoCo) 위에서, 센서로 만든 3D 지도가 시뮬의 **세상 (world)** 이 되고, **맞추기 (calibration)** 가 시뮬 로봇을 진짜처럼 움직이게 하는 물리값을 찾고, **거울 (mirror)** 이 진짜를 실시간으로 따라가며 차이를 잰다. 로봇 · 장면 · 실행 프로그램은 앱의 것이다.

[srf 패밀리](https://github.com/dooboostore-robotics/srf#the-srf-family)의 하나로, static 라이브러리 `srf_twin` 하나다 (CMake 타깃 `srf_twin::srf_twin`).

> **상태**: 지금까지는 다른 시뮬레이터에 진짜 역할을 맡겨 써 봤고, 진짜 로봇으로는 아직이다. `MapWorld` 는 정확도 목표를 아직 못 넘었다. 숫자와 다음 할 일은 [docs/plan.md](docs/plan.md).

| 폴더 | 내용 |
|---|---|
| `world` | `MapWorld` (`world/map_world.hpp`): 3D 지도 (`surface.ply`) 가 시뮬의 세상이 된다. 카메라 · 라이다에는 잰 면이 보이고, 부딪히는 것은 그 면으로 만든 상자다. `clearances` (`world/clearance.hpp`): 로봇을 놓은 자리마다 가장 가까운 장애물까지의 거리 |
| `calibration` | `fit_arm` · `fit_base` · `conclude` (`calibration/calibrate.hpp`): 녹화한 두 동작에서 물리값과 그 불확실도를 찾는다. `fit`: 최소제곱 찾기 자체. `ScanMatcher`: 라이다만으로 잰 몸 자리. `score`: 참 자세를 알 때의 차이 |
| `mirror` | `LiveTwin` (`mirror/live.hpp`): 복제 둘 (맞추기 전 · 후) 이 진짜와 같은 명령을 받고, 그 차이를 실시간으로 잰다. `mirror/window.hpp` (두 창을 나란히) 는 헤더뿐이라 앱이 `Qt6::Widgets` 를 링크한다 |

같이 쓰는 자료형 (녹화, 시각이 붙은 값의 줄) 은 `srf_twin/track.hpp` 에 있다.

## 빌드

srf-engine과 srf-simulator를 이 repo 옆에 둔다(또는 `-DSRF_ENGINE_DIR=` · `-DSRF_SIMULATOR_DIR=`를 준다. 둘 다 없으면 GitHub에서 한 번 받아 온다). Qt 6.4 이상이 있어야 하고, 첫 빌드는 MuJoCo도 빌드한다(몇 분).

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
git clone https://github.com/dooboostore-robotics/srf-simulator.git
git clone https://github.com/dooboostore-robotics/srf-twin.git && cd srf-twin
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure      # srf_twin_tests
```

내 프로젝트에서는 srf-engine과 srf-simulator 다음에:

```cmake
add_subdirectory(../srf-twin srf_twin)
target_link_libraries(my_twin PRIVATE srf_twin::srf_twin)
```

## 앱이 주는 것

| 쓰는 곳 | 앱이 준다 |
|---|---|
| `MapWorld` | `surface.ply` 의 자리와 로봇 |
| `fit_arm` · `fit_base` | `CalibrationSetup`: 물리값의 표 (이름 · 보통 값 · 폭), 관절 이름, 라이다 자리, 재는 오차, 그리고 `respond` (녹화의 명령을 주어진 물리값의 시뮬 로봇에 되튼다) |
| `LiveTwin` | `LiveOptions`: `connect` (진짜의 App 에 붙는, 받기만 하는 링크) 와 `spawn` (`SimRobot`: 컨트롤러까지 갖춘 시뮬 로봇) |

쓰는 토픽: 진짜에서 `joint_states` · `arm_joint_command` · `cmd_vel` · `scan` · `arm/torque_state` 를 받는다. 내는 것은 복제에게만이다.

진짜 역할까지 시뮬로 둔 앱 하나가 [physical-ai-ws](https://github.com/dooboostore-robotics/srf-examples/tree/main/examples/physical-ai-ws) 다.

## 라이선스

MIT — [LICENSE](LICENSE) 참고.
