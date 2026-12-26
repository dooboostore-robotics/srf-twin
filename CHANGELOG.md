# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- While a person drives freely at the last step, `Meter` keeps correcting the wheels and the axle (`Task::Free`, `fit_walks`: how far the wheels turned against how far SLAM saw the lidar move) and the depth camera. What was measured with the box is where it starts from. The colour camera is not corrected.
- `LiveWorld` notices when the scans stop fitting the map (`State::lost`, the robot was carried), adds nothing to the world meanwhile, searches its place again within 3 m in every direction (`relocalize_after_rejects` of srf-cartographer) and `Twin::guidance` says so. In a place that looks the same from two sides it can pick the wrong one.
- `Twin` also learns Gaussian splats while it makes the map at the last step, when the robot has a depth camera (`GaussianSplattingNode`, with the camera values that `Meter` measured). They are saved with the map as `splats.ply`, once when the map is saved and again when the learning is done. `LiveWorld::learn`, `LiveWorld::splats`.
- `Twin` (`RealRobot`, `Guide`, `Mover`, `Meter`, `LiveWorld`): learns the body and the world of a running robot from its senses, driving it and asking a person for the rest. Tried only with a simulator in the role of the robot. The size of the footprint is rough (± 5 cm): while tilting, the contact moves from the wheel to the edge of the body.
- `Twin::guidance` (`real/guidance.hpp`): what to tell the person now, decided from the robot's senses alone, with the reason when a tilt did not count (`Meter::Again`: too little, too quick, the other way, no floor in sight). `Twin::confirm` saves the map, the world and the body at the last step.
- `Twin::restart(step)`: does a single step again and keeps the other values.
- `fit_tilt` takes the places of the wheels: an uneven floor (± 5 mm) no longer trades the height of the lidar against the width of the footprint. `floor_sides` tells which way the robot was tilted.
- `box_distances` · `misplaced` (`calibration/meter.hpp`): `Meter` notices a box that is not at the distance asked for (`State::moved`) and uses the distance found.
- `MapWorld` can write a measured world as a world file.
- `world` (`MapWorld`, `collision_boxes`, `clearances`), `calibration` (`fit`, `fit_arm` · `fit_base` · `conclude`, `ScanMatcher`, `Fingertip`, `score` · `scan_score`) and `mirror` (`LiveTwin`, `SimRobot`, `place_window`), moved out of srf-examples' physical-ai-ws with the fit test. Results are unchanged. What was fixed to one robot (joint names, the table of physical values, lidar position, measurement noise, how the simulated robot is built) is now passed in by the app.
- `Calibration::round_trip_sigma`: the uncertainty of the command + status delay together, which is all a recording shows.

### Fixed

- `LiveTwin` no longer stops for good after an error while it builds or steps the copies: it reports the error, keeps receiving, and `restart()` (or a restart of the real robot) starts the copies again. Before, its thread ended and messages piled up.
- `fit` and `score` throw when the recording and the replay share no samples. `fit` returned NaN, which passed the "good fit" check; `score` read past the end of an empty track.
