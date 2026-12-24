# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- `world` (`MapWorld`, `collision_boxes`, `clearances`), `calibration` (`fit`, `fit_arm` · `fit_base` · `conclude`, `ScanMatcher`, `Fingertip`, `score` · `scan_score`) and `mirror` (`LiveTwin`, `SimRobot`, `place_window`), moved out of srf-examples' physical-ai-ws with the fit test. Results are unchanged. What was fixed to one robot (joint names, the table of physical values, lidar position, measurement noise, how the simulated robot is built) is now passed in by the app.
