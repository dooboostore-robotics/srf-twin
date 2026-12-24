English · [한국어](README_KO.md)

# srf-twin — the real robot and its world, copied into the simulator

> **Summary**: The engine of a digital twin, on top of [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator) (MuJoCo): a sensed 3D map becomes the simulator's **world**, **calibration** finds the physical values that make the simulated robot move like the real one, and a **mirror** follows the real robot live and measures the difference. The robot, its scene and the programs that run all this belong to the app.

Part of the [srf family](https://github.com/dooboostore-robotics/srf#the-srf-family): one static library, `srf_twin` (CMake target `srf_twin::srf_twin`).

> **Status**: used so far only with a second simulator in the role of the real robot, not with a real one. `MapWorld` does not reach its accuracy goal yet. Numbers and next steps: [docs/plan.md](docs/plan.md) (Korean).

| Folder | Contents |
|---|---|
| `world` | `MapWorld` (`world/map_world.hpp`): a 3D map (`surface.ply`) becomes a simulator world. Cameras and lidar see the measured surface, the robot collides with boxes made from it. `clearances` (`world/clearance.hpp`): how far a robot placed at given poses is from the nearest obstacle |
| `calibration` | `fit_arm` · `fit_base` · `conclude` (`calibration/calibrate.hpp`): physical values from two recorded motions, with their uncertainty. `fit`: the least-squares search itself. `ScanMatcher`: body position from the lidar alone. `score`: difference to a known true pose |
| `mirror` | `LiveTwin` (`mirror/live.hpp`): two simulated copies (before and after calibration) get the same commands as the real robot, and the difference is measured live. `mirror/window.hpp` (two windows side by side) is header-only and needs `Qt6::Widgets` in your target |

Shared types (recordings, time-stamped tracks) are in `srf_twin/track.hpp`.

## Build

Put srf-engine and srf-simulator next to this repo (or pass `-DSRF_ENGINE_DIR=` · `-DSRF_SIMULATOR_DIR=`; without either they are fetched from GitHub once). Needs Qt 6.4 or newer; the first build compiles MuJoCo (a few minutes).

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

Topics it uses: `joint_states`, `arm_joint_command`, `cmd_vel`, `scan`, `arm/torque_state` from the real robot; it publishes only to the simulated copies.

A complete app, with a simulator in the role of the real robot: [physical-ai-ws](https://github.com/dooboostore-robotics/srf-examples/tree/main/examples/physical-ai-ws).

## License

MIT — see [LICENSE](LICENSE).
