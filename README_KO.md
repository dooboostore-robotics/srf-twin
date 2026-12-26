[English](README.md) · 한국어

# srf-twin — 진짜 로봇과 그 세상을 시뮬레이터 안에 그대로

**내 로봇처럼 움직이는 복제.** 재어 온 지도를 시뮬레이터 세계로 바꾸고, 시뮬레이션 로봇이 진짜처럼 움직이게 하는 값을 찾는다. [소개 페이지](https://dooboostore-robotics.github.io/twin).

![같은 방에서 같은 길을 달린 팔 달린 로봇 둘](docs/images/front/hero.jpg)

*왼쪽은 본뜰 로봇, 오른쪽은 같은 길을 달린 복제. 여기서는 왼쪽도 시뮬레이터다.*

| 값을 찾는다 | 차이를 본다 | 진짜 로봇으로는 아직 |
|---|---|---|
| 녹화한 동작 둘에서 모터의 힘, 마찰, 늦음을 찾고, 얼마나 확실한지도 말한다. | 복제가 같은 명령을 바로 따라 하고, 얼마나 어긋나는지 보여 준다. | 지금까지는 다른 시뮬레이터가 진짜 노릇을 했다. 좋은 숫자도 나쁜 숫자도 [잰 값](#잰-값)에 있다. |

## 해 보기: 이 모터는 얼마나 뻣뻣한가

모터가 설명서보다 뻣뻣하다. 늦게 따라오는 모양에서 얼마나인지 찾아낸다:

```text
stiffness: typical 30.0, found 35.0
```

```cpp
#include <cmath>
#include <cstdio>
#include "srf_twin/calibration/fit.hpp"

int main() {
  // One motor. Typical stiffness 30, but this one is 35. We only see how far it lags.
  const auto lag = [](double stiffness, int i) { return std::sin(0.01 * i) / stiffness; };
  const std::vector<srf_twin::Parameter> table{{"stiffness", "N·m/rad", 30.0, 4.0, ""}};
  const auto difference = [&](const std::vector<double>& guess) {
    std::vector<double> out;
    for (int i = 0; i < 1000; ++i)
      out.push_back((lag(guess[0], i) - lag(35.0, i)) / 1e-4);
    return out;
  };
  const auto fit = srf_twin::fit(table, {30.0}, {0}, difference, 1, 0.1, 16);
  std::printf("stiffness: typical 30.0, found %.1f\n", fit.found[0]);
}
```

여기서는 찾는 계산만 한다. 로봇 전체로 하는 것은 [physical-ai-ws](https://github.com/dooboostore-robotics/srf-examples/tree/main/examples/physical-ai-ws)에 있다. [빌드](#빌드)대로 빌드한다.

## 무엇이 들어 있나

> **요약**: 디지털 트윈의 엔진. [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator) (MuJoCo) 위에서, 센서로 만든 3D 지도가 시뮬의 **세상 (world)** 이 되고, **맞추기 (calibration)** 가 시뮬 로봇을 진짜처럼 움직이게 하는 물리값을 찾고, **거울 (mirror)** 이 진짜를 실시간으로 따라가며 차이를 잰다. 로봇 · 장면 · 실행 프로그램은 앱의 것이다.

[srf 패밀리](https://github.com/dooboostore-robotics/srf/blob/main/README_KO.md#srf-패밀리)의 하나로, static 라이브러리 `srf_twin` 하나다 (CMake 타깃 `srf_twin::srf_twin`).

> **상태**: 지금까지는 다른 시뮬레이터에 진짜 역할을 맡겨 써 봤고, 진짜 로봇으로는 아직이다. `MapWorld` 는 정확도 목표를 아직 못 넘었다. 숫자는 [잰 값](#잰-값), 다음 할 일은 [docs/plan.md](docs/plan_KO.md).

## 흐름

```mermaid
flowchart LR
    R["진짜 로봇"] -- "녹화" --> C["맞추기<br/>물리값 찾기"]
    M["3D 지도"] --> W["세상<br/>MapWorld"]
    C --> S["시뮬 로봇<br/>(앱의 것)"]
    W --> S
    S --> L["거울<br/>LiveTwin"]
    R -- "지금 명령<br/>· 관절" --> L
    L --> D["차이<br/>전 · 후"]
```

부분 · 스레드 · 맞추기와 거울의 차례 · 거울의 상태: [architecture](docs/architecture_KO.md).

![같은 길을 간 뒤의 두 시뮬 창: 왼쪽은 진짜 역할, 오른쪽은 복제와 그 차이 (맞추기 전 · 맞춘 뒤)](docs/images/truth-twin.jpg)

## 내용

| 폴더 | 내용 |
|---|---|
| `world` | `MapWorld` (`world/map_world.hpp`): 3D 지도 (`surface.ply`) 가 시뮬의 세상이 된다. 카메라 · 라이다에는 잰 면이 보이고, 부딪히는 것은 그 면으로 만든 상자다. `clearances` (`world/clearance.hpp`): 로봇을 놓은 자리마다 가장 가까운 장애물까지의 거리 |
| `calibration` | `fit_arm` · `fit_base` · `conclude` (`calibration/calibrate.hpp`): 녹화한 두 동작에서 물리값과 그 불확실도를 찾는다. `fit`: 최소제곱 찾기 자체. `ScanMatcher`: 라이다만으로 잰 몸 자리. `score`: 참 자세를 알 때의 차이 |
| `Twin` (`twin.hpp`) | 모르는 로봇을 감각 (scan · 영상 · 뎁스 · 관절 · IMU) 만으로 알아 간다. 스스로 로봇을 움직이고, 못 하는 일은 사람에게 부탁한다 (A4 를 붙인 상자 놓기, 로봇 기울이기). `real/`: `RealRobot` (켜져 있는 로봇에 붙는다. SLAM 은 제 것), `Guide` (16 단계), `Mover`. `calibration/meter.hpp`: `Meter` 가 화각, 카메라 자리, 바퀴 반지름 · 간격, 라이다 높이 · 기울기, 최고 속도, 지연을 재어 URDF 로 적는다. `world/live_world.hpp`: 그동안 본 세상. 앱: [tests/twin](https://github.com/dooboostore-robotics/srf-examples/tree/main/tests/twin) |
| `mirror` | `LiveTwin` (`mirror/live.hpp`): 복제 둘 (맞추기 전 · 후) 이 진짜와 같은 명령을 받고, 그 차이를 실시간으로 잰다. `mirror/window.hpp` (두 창을 나란히) 는 헤더뿐이라 앱이 `Qt6::Widgets` 를 링크한다 |

같이 쓰는 자료형 (녹화, 시각이 붙은 값의 줄) 은 `srf_twin/track.hpp` 에 있다.

## 빌드

srf-engine과 srf-simulator를 이 repo 옆에 둔다(또는 `-DSRF_ENGINE_DIR=` · `-DSRF_SIMULATOR_DIR=`를 준다. 둘 다 없으면 GitHub에서 한 번 받아 온다). srf-tf · srf-map · srf-point-cloud-reconstruction · srf-cartographer도 같은 방법으로 찾는다. Qt 6.4 이상이 있어야 하고, 첫 빌드는 MuJoCo도 빌드한다(몇 분).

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

쓰는 토픽 ([형과 QoS](docs/architecture_KO.md#메시지)): 진짜에서 `joint_states` · `arm_joint_command` · `cmd_vel` · `scan` · `arm/torque_state` 를 받는다. 내는 것은 복제에게만이다.

진짜 역할까지 시뮬로 둔 앱 하나가 [physical-ai-ws](https://github.com/dooboostore-robotics/srf-examples/tree/main/examples/physical-ai-ws) 다.

## 잰 값

노트북, 2026-12-23, **다른 시뮬레이터가 진짜 로봇 역할** ([physical-ai-ws](https://github.com/dooboostore-robotics/srf-examples/tree/main/examples/physical-ai-ws)): 물리값을 숨긴 로봇 8 대를, 맞추기에 안 쓴 동작으로 채점했다. 8 대의 가운데값이다. **진짜 로봇에서는 아직 안 쟀다.** 손목 카메라 (브래킷까지 100 g) 가 없는 로봇으로 잰 값이다 (12-23). 지금 앱의 로봇에는 달려 있어서 다시 재는 중이다.

| | 보통 값 | 맞춘 뒤 | 나아진 것 |
|---|---|---|---|
| 굽은 길: 몸이 끝난 자리 | 81 mm · 4.9° | 8.9 mm · 0.38° (가장 나쁜 것 26 mm) | 8 / 8 |
| 다가가서 집기: 몸이 끝난 자리 | 16 mm | 2.8 mm | 8 / 8 |
| 집기: 팔 관절 RMS | 0.24° | 0.11° | 8 / 8 |
| 굽은 길: 팔 관절 RMS | 0.23° | 0.24° (나아지지 않음: 명령 박자의 어긋남이 그만큼 크다) | 4 / 8 |
| **모델에 없는 효과를 넣으면**: 굽은 길, 몸 | 623 mm | **669 mm (더 나쁨)** | 2 / 8 |
| 같은 것: 집기, 팔 관절 | 0.41° | 0.22° | 8 / 8 |

- 8 대 가운데 하나는 팔을 맞추지 못했다 (잔차 44 → 42). 지금 코드는 팔이 떨어지는 구간을 빼고 먼저 맞추고, 안 되면 값 대신 실패를 알린다. 이 고침은 같은 표로 다시 채점하지 않았다.
- 맞추기 한 번에 스레드 4 개로 3–13 분.
- `MapWorld`: 지도에 안 넣은 깊이 녹화와 견주면 가운데값 7.1 cm 어긋나고 (목표 3 cm), 진짜 카메라가 본 화소의 67 % 가 시뮬에서 비어 있다. 아직 쓸 만하지 않다.

## 라이선스

MIT — [LICENSE](LICENSE) 참고.
