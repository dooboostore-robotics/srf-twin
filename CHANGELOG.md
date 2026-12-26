# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- `Twin` (`RealRobot`, `Guide`, `Mover`, `Meter`, `LiveWorld`): learns the body and the world of a running robot from its senses, driving it and asking a person for the rest. Tried only with a simulator in the role of the robot. The size of the footprint is rough (± 5 cm): while tilting, the contact moves from the wheel to the edge of the body.
- `MapWorld` can write a measured world as a world file.
- `world` (`MapWorld`, `collision_boxes`, `clearances`), `calibration` (`fit`, `fit_arm` · `fit_base` · `conclude`, `ScanMatcher`, `Fingertip`, `score` · `scan_score`) and `mirror` (`LiveTwin`, `SimRobot`, `place_window`), moved out of srf-examples' physical-ai-ws with the fit test. Results are unchanged. What was fixed to one robot (joint names, the table of physical values, lidar position, measurement noise, how the simulated robot is built) is now passed in by the app.
- `Calibration::round_trip_sigma`: the uncertainty of the command + status delay together, which is all a recording shows.

### Fixed

- `LiveTwin` no longer stops for good after an error while it builds or steps the copies: it reports the error, keeps receiving, and `restart()` (or a restart of the real robot) starts the copies again. Before, its thread ended and messages piled up.
- `fit` and `score` throw when the recording and the replay share no samples. `fit` returned NaN, which passed the "good fit" check; `score` read past the end of an empty track.
