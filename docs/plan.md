English · [한국어](plan_KO.md)

# srf-twin plan

2026-12-23. Built together with the user. What is written here is **candidate work and what we know so far**, not a settled design.

**Big goal** (user): match the twin to the same world and keep it in sync → RL for driving and picking in [srf-gym](https://github.com/dooboostore-robotics/srf-gym) → two ONNX files → run them for real. While there is no real robot at hand, "real" = the truth simulation.
**Goal**: match simulation ↔ real (calibration) and carry things over. Driving a robot around inside the twin is not a goal.
**Yardstick**: how alike the real and simulated sensors are at the same place, and how alike the two move on the same command.
**Method** (user): not with a hand-held camera but by **moving the robot itself**, real → sim. While the robot drives and moves its arm, the wrist D435 films the world, and the commands, joints and wheels of the same recording give the physical values too. That is why the mounting angle of the wrist camera comes first.
**Robot**: the recycling robot (a TurtleBot with OpenMANIPULATOR-X and a D435 on the wrist link5). The body description is shared: the one of recycling-ws.

## To do

### 1. world — the world as sensed
- [ ] Saved map (`surface.ply`) → simulated world. What is seen = the measured surface, what is hit = boxes of 5 cm cells
- [ ] Bring the comparison real D435 depth ↔ simulated D435 depth inside the pass line (median 3 cm · 90 % 10 cm)
- [ ] Also from live sensors (the mesh on a topic), not only a saved map
- [ ] What to do with objects that moved

### 2. calibration — matching
- [ ] Find the physical values of the wheels and the arm (mass, friction, motors) from a recording
- [ ] Mounting angle and position of the wrist camera
- [ ] With a recording of the real robot (so far only with a simulation playing the real one)
- [ ] The armature of the joints (inertia of the motor rotor) as a physical value too. The table does not have it now
- [ ] Whether to rename the physical values to stiffness · damping · friction · effort_limit (saved `found.yaml` files would change with it)
- [x] Fitted values and sigma in one file (the place of `fit.json` in Isaac's calibration): the app's `physical_ai_twin_calibrate --robot NAME` writes it. It records which robot was measured
- [ ] The robot cfg on the training side reads `fit.json` explicitly and uses it as center and width of domain randomization. Default: empty (runs with the hand-written ranges and records "width not measured"). When it is given but the file is missing or the robot differs, stop. Delays are not narrowed with this file: the wireless part is not in it

### 3. mirror — following live
- [ ] Two windows showing real and copy side by side, the difference in numbers
- [ ] Leader · follower control through the twin: use the `leader_follower` node of [srf-teleop](https://github.com/dooboostore-robotics/srf-teleop) as it is. Stopping when the two drift apart comes first

## Existing code (moved on 2026-12-24)

The engine that lived in `srf-examples/examples/physical-ai-ws/twin/` was moved here with unchanged behaviour. The engine is here; running it and checking it by eye is physical-ai-ws (user, 2026-12-24).

| Old file | Now |
|---|---|
| `map_world.*` | `world/map_world` |
| Collision measuring of `map_world_score_main.cpp` | `world/clearance`. The part that takes the simulated D435 depth stayed in the app: moving it would make the library depend on the camera driver (realsense-srf) |
| `fit.*` · `scan_match.*` · `fingertip.hpp` | same names in `calibration/` |
| The computation in `calibrate_main.cpp` · `score_main.cpp` | `calibration/calibrate` · `calibration/score`. Arguments and file reading and writing are the app's |
| `live.*` · `window.hpp` | same names in `mirror/`. The app builds the copy robots as `SimRobot` and hands them over |
| `Track` · `Commands` · `Recording` · `Response` · `Spread` and their computation in the app's `simulator/` | `track.hpp`: everything above uses them, and a library cannot look into an app |

In the app: `truth_main` (plays the real robot) · `scene.hpp` · the programs such as `twin_main` · the robot's table of physical values · reading recordings · `map_world_main` (driving inside the map).

## Isaac's concepts ↔ ours

Concepts and names follow Isaac Sim and Isaac Lab (user, 2026-12-24). Physics is MuJoCo, the language is C++.

| Isaac | Ours | What differs · why |
|---|---|---|
| Scene (`World`, `InteractiveScene`) | `MapWorld` of `world` | The app puts the robot into the world |
| real2sim reconstruction (NuRec: a visible mesh + a separate collider) | `MapWorld`: seen = measured surface, hit = `collision_boxes` | Boxes, because MuJoCo collides a mesh as its convex hull |
| `Articulation` + `spawn` | `SimRobot` + `LiveOptions::spawn` | Driven by the same topics as the real robot, not by joint tensors: only through the same controllers can the difference be compared |
| robot cfg (`ArticulationCfg`) | `CalibrationSetup` · `LiveOptions` (filled by the app's `twin/robot_cfg.hpp`) | – |
| stiffness · damping · friction · effort_limit of an actuator | `jointN_gain` · `jointN_damping` · `jointN_friction` · `arm_torque_limit` in the app's table of physical values | Names were left alone: they are the keys of saved fitted values (`found.yaml`) |
| armature of an actuator | none | To do (2. calibration) |
| delay of an actuator (`DelayedPDActuator`) | `command_delay` · `status_delay` | Command and status are separate. A recording shows only their sum |
| sensor cfg (offset · minimum range) | `Lidar{offset_x, min_range}` | – |
| system identification (feed the same commands to sim and real, compare the responses) | `calibration`: `Recording` (commands and responses of the real one) → `respond` (response of the simulation) → `fit_arm` · `fit_base` | Replays the real recording as it is. Finds the physical values directly, not the difference of response summaries (gain · delay · τ) |
| ranges of domain randomization | `Parameter{typical, spread}` and `sigma` after fitting | The app writes them to `fit.json`. Reading it on the training side is to do (2. calibration) |
| ground truth | the true pose written by the simulation that plays the real robot | Only the scoring reads it |

## What we know so far (2026-12-23)

- **World**: the first comparison failed. On a recording that was not used for the map: median difference 7.1 cm, 90 % at 90 cm, and in 67 % of the places the real camera saw something where the simulation was empty. One large cause was found: saving the map erased already measured places within 1.5 m behind a near surface (parameter `occluded_clear_m` of `srf-cartographer`; it was fixed at 1.5 m then, the default is 0 now), so that floor that had been seen became "filled surface". With 0: median 5.7 cm, empty places 45 % (still failing). What that costs (old surfaces of things moved during the recording stay) was not measured.
- **Not known yet**: why the desk top is missing in the simulation, and whether the 30 cm band on the right wall is a pose error or a map error. The mounting angle of the camera could not be measured.
- **Physical values** (simulation playing the real robot, hidden values): when the mismatch is of a known kind, the body position error goes from 81 to 8.9 mm (in all 8 runs). Not every pass line was met (the arm's curved path). With a mismatch the model does not have, the arm error shrank to 0.58 times, and the body, at 1.07 times, did not improve. These values are from before the wrist camera was there.
- **Object position**: the picking score was measured assuming the object position is known.
- Details: `srf-examples/tests/rgbd-slam/artifacts/report-1223/twin-world.md` (only on this PC)

## To look at (not tried yet, licenses not checked)

- **Post from the user** (2026-12-23): https://x.com/cellinlab/status/2135567261956194408 — walk through a shop filming with a phone; boxes appear around each object, and on the right a clean 3D shop (shelves as straight boxes, products one by one in their places, the walked path dotted). Only one screen was seen; what it is made with is unknown.
  **Only the direction is the same. Ours must be better** (user): do not replace things by straight shapes. Keep the **same unevenness as the real thing** (the measured surface as it is), with objects separate one by one and no holes
- [Scan2Sim](https://github.com/DanielTong50/3d-visualization): phone video → objects separated one by one, with mass and friction, said to export to MuJoCo. It says densely packed shelves stick to their neighbours
- [DISCOVERSE](https://arxiv.org/pdf/2507.21981): Gaussian splatting + MuJoCo
- [Support2Sim](https://arxiv.org/pdf/2611.32727): objects into simulation while still supported
- [OpenReal2Sim](https://x.com/PointsCoder/status/1989533076511207559): photo · video → a scene you can touch

## To decide together

1. What first: world, physical values or following. For the world the suggested first step is to match the wrist camera angle, then have the robot look at one object from several sides with its arm, put it into the simulation separately in its measured shape, and lay it over the real depth
2. Whether the pass line is right (median 3 cm · 90 % 10 cm)
3. Leave unseen places empty, or show them as filled surface
4. When to record the real robot, and with which motion
