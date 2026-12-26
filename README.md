English · [한국어](README_KO.md)

# srf-twin — the real robot and its world, copied into the simulator

**A copy of your robot that moves like it.** It turns a sensed map into a simulator world, and finds the numbers that make the simulated robot move like the real one. [See it on the site](https://dooboostore-robotics.github.io/twin).

![Two robots with an arm in the same room, after the same drive](docs/images/front/hero.jpg)

*Left: the robot to be copied. Right: its twin, after the same drive. Here the left one is a simulator too.*

| Find the numbers | Watch the difference | Not on a real robot yet |
|---|---|---|
| From two recorded motions it works out motor strength, friction and delays, and how sure it is. | The twin follows the same commands live and shows how far off it is. | So far a second simulator played the real one. The numbers, good and bad: [Measured](#measured). |

## Try it: how stiff is this motor?

A motor is stiffer than the data sheet says. From the way it lags, the fit finds how much:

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

This is the search alone. A whole robot is in [physical-ai-ws](https://github.com/dooboostore-robotics/srf-examples/tree/main/examples/physical-ai-ws). Build it as in [Build](#build).

## What is inside

> **Summary**: The engine of a digital twin, on top of [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator) (MuJoCo): a sensed 3D map becomes the simulator's **world**, **calibration** finds the physical values that make the simulated robot move like the real one, and a **mirror** follows the real robot live and measures the difference. The robot, its scene and the programs that run all this belong to the app.

Part of the [srf family](https://github.com/dooboostore-robotics/srf#the-srf-family): one static library, `srf_twin` (CMake target `srf_twin::srf_twin`).

> **Status**: used so far only with a second simulator in the role of the real robot, not with a real one. `MapWorld` does not reach its accuracy goal yet. Numbers: [Measured](#measured). Next steps: [docs/plan.md](docs/plan.md).

## Flow

```mermaid
flowchart LR
    R["real robot"] -- "recording" --> C["calibration<br/>physical values"]
    M["3D map"] --> W["world<br/>MapWorld"]
    C --> S["simulated robot<br/>(the app's)"]
    W --> S
    S --> L["mirror<br/>LiveTwin"]
    R -- "live commands<br/>and joints" --> L
    L --> D["difference<br/>before · after"]
```

Parts, threads, both flows and the states of the mirror: [architecture](docs/architecture.md).

![Two simulator windows after the same drive: the stand-in for the real robot (left) and the twin with its difference before and after calibration (right)](docs/images/truth-twin.jpg)

## Contents

| Folder | Contents |
|---|---|
| `world` | `MapWorld` (`world/map_world.hpp`): a 3D map (`surface.ply`) becomes a simulator world. Cameras and lidar see the measured surface, the robot collides with boxes made from it. `clearances` (`world/clearance.hpp`): how far a robot placed at given poses is from the nearest obstacle |
| `calibration` | `fit_arm` · `fit_base` · `conclude` (`calibration/calibrate.hpp`): physical values from two recorded motions, with their uncertainty. `fit`: the least-squares search itself. `ScanMatcher`: body position from the lidar alone. `score`: difference to a known true pose |
| `Twin` (`twin.hpp`) | Learns an unknown robot from its senses alone (scan, image, depth, joints, IMU): it drives the robot itself and asks a person for what it cannot do (put a box with an A4 sheet in front, tilt the robot). `real/`: `RealRobot` (attaches to a running robot, with its own SLAM), `Guide` (the 16 steps), `Mover`. `calibration/meter.hpp`: `Meter` finds field of view, camera pose, wheel radii and separation, lidar height and tilt, top speed and delay, and writes them as a URDF. `world/live_world.hpp`: the world it sees meanwhile. App: [tests/twin](https://github.com/dooboostore-robotics/srf-examples/tree/main/tests/twin) |
| `mirror` | `LiveTwin` (`mirror/live.hpp`): two simulated copies (before and after calibration) get the same commands as the real robot, and the difference is measured live. `mirror/window.hpp` (two windows side by side) is header-only and needs `Qt6::Widgets` in your target |

Shared types (recordings, time-stamped tracks) are in `srf_twin/track.hpp`.

## Build

Put srf-engine and srf-simulator next to this repo (or pass `-DSRF_ENGINE_DIR=` · `-DSRF_SIMULATOR_DIR=`; without either they are fetched from GitHub once). srf-tf, srf-map, srf-point-cloud-reconstruction and srf-cartographer are found the same way. Needs Qt 6.4 or newer; the first build compiles MuJoCo (a few minutes).

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
git clone https://github.com/dooboostore-robotics/srf-simulator.git
git clone https://github.com/dooboostore-robotics/srf-twin.git && cd srf-twin
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure      # srf_twin_tests
```

In your project, after srf-engine and srf-simulator:

```cmake
add_subdirectory(../srf-twin srf_twin)
target_link_libraries(my_twin PRIVATE srf_twin::srf_twin)
```

## What the app provides

| For | The app gives |
|---|---|
| `MapWorld` | the path of a `surface.ply`, and its robot |
| `fit_arm` · `fit_base` | `CalibrationSetup`: the table of physical values (name, typical value, spread), joint names, lidar position, measurement noise, and `respond`: play recorded commands on the simulated robot with given values |
| `LiveTwin` | `LiveOptions`: `connect` (a receive-only link to the real robot's app) and `spawn` (a `SimRobot`: the simulated robot with its controllers) |

Topics it uses ([with types and QoS](docs/architecture.md#messages)): `joint_states`, `arm_joint_command`, `cmd_vel`, `scan`, `arm/torque_state` from the real robot; it publishes only to the simulated copies.

A complete app, with a simulator in the role of the real robot: [physical-ai-ws](https://github.com/dooboostore-robotics/srf-examples/tree/main/examples/physical-ai-ws).

## Measured

On a laptop, 2026-12-23, with **a second simulator in the role of the real robot** ([physical-ai-ws](https://github.com/dooboostore-robotics/srf-examples/tree/main/examples/physical-ai-ws)): 8 robots with hidden physical values, scored on motions that were not used for the calibration. Medians of the 8. **Not measured on a real robot yet.** The robot of these recordings had no wrist camera (100 g with its bracket), which the app's robot has now; the table is being measured again.

| | Typical values | After calibration | Better in |
|---|---|---|---|
| Curved path: where the body ends | 81 mm · 4.9° | 8.9 mm · 0.38° (worst 26 mm) | 8 / 8 |
| Drive up and pick: where the body ends | 16 mm | 2.8 mm | 8 / 8 |
| Pick: arm joints, RMS | 0.24° | 0.11° | 8 / 8 |
| Curved path: arm joints, RMS | 0.23° | 0.24° (no gain: timing jitter is as large) | 4 / 8 |
| **Effects the model does not have**: curved path, body | 623 mm | **669 mm (worse)** | 2 / 8 |
| the same: pick, arm joints | 0.41° | 0.22° | 8 / 8 |

- In one of the 8 the arm could not be fitted (residual 44 → 42). The code now fits without the drop of the arm first and reports a failure instead of values; that fix has not been scored on the same table.
- One calibration takes 3–13 minutes on 4 threads.
- `MapWorld`, against a depth recording that was not in the map: median 7.1 cm off (goal 3 cm), and 67 % of the pixels the real camera saw are empty in the simulator. It is not good enough yet.

## License

MIT — see [LICENSE](LICENSE).
