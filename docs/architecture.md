English · [한국어](architecture_KO.md)

# Architecture

> **Summary**: Three independent parts. `world` turns a sensed map into a simulator world, `calibration` finds physical values from two recorded motions, and `mirror` runs two simulated copies next to the real robot. The robot itself always comes from the app, as functions the library calls.

## Parts

```mermaid
flowchart LR
    REAL["real robot's app"] -- "recording" --> CAL
    REAL -- "live topics" --> LT
    PLY["surface.ply"] --> MW
    subgraph T["srf-twin"]
        CAL["calibration<br/>fit_arm · fit_base"]
        LT["mirror<br/>LiveTwin"]
        MW["world<br/>MapWorld"]
    end
    CAL -- "values + sigma" --> APP["app<br/>respond · spawn"]
    APP -- "SimRobot" --> LT
    MW -- "world" --> APP
```

| Part | Code | What it does |
|---|---|---|
| world | `MapWorld`, `collision_boxes` | Reads the map. Cameras and lidar see the measured surface; the robot collides with boxes in 5 cm cells made from it. Filled surface is drawn only in the truth view, unseen space is empty |
| world | `clearances` | Puts the robot at given poses and returns the gap to the nearest thing that is not the floor (reported up to 6 cm) |
| calibration | `fit` | Least squares over replays: (recording − replay) / σ and (value − typical) / spread. Levenberg–Marquardt with finite differences |
| calibration | `fit_arm` → `fit_base` → `conclude` | Arm values first, then wheel and body values from there, then the uncertainty, the correlations and a readable report |
| calibration | `ScanMatcher`, `scan_poses` | Where the body is, from the lidar alone (point-to-line ICP). Needs more than two visible walls |
| calibration | `score`, `scan_score` | Difference to a true pose. Only where one is known |
| mirror | `LiveTwin`, `SimRobot` | Two copies (typical values, found values) get the same commands as the real robot |
| shared | `track.hpp` | `Recording`, `Response`, time-stamped tracks |

## Threads

| Work | Runs on |
|---|---|
| `fit`: replays with changed values | Up to `threads` threads at once: the app's `respond` must be safe to call in parallel |
| `LiveTwin` subscriptions | The executor of the Context that `connect` returned; they only put the message in a queue |
| `LiveTwin` copies: physics, comparison, `draw` | One thread of its own, for both copies |

The copies walk only up to the time stamp of the real `joint_states`. A slow network makes the twin late (`LiveState::behind`), not different.

## Flow

### Calibration

```mermaid
sequenceDiagram
    participant A as app
    participant C as calibration
    participant R as respond (app)
    A->>C: fit_arm(recording of the arm motion)
    loop until it stops improving or iterations
        C->>R: replay with changed values, in parallel
        R-->>C: joints, body
    end
    C-->>A: Fit
    A->>C: fit_base(recording of the base motion, start = arm values)
    C-->>A: Fit
    A->>C: conclude(arm, base)
    alt residual too large
        C-->>A: good = false: the values do not explain the recording
    else
        C-->>A: found, sigma, report
    end
```

A value the recording does not show keeps its typical spread as sigma, and the report says "가릴 수 없음" (cannot be told). No arm command in the recording, or a body position that the scans cannot give, throws `std::runtime_error`.

### Mirror

```mermaid
sequenceDiagram
    participant R as real robot's app
    participant L as LiveTwin
    participant B as copy, typical values
    participant F as copy, found values
    R->>L: scan (10 while standing still)
    L->>B: spawn at that place and pose
    L->>F: spawn at that place and pose
    loop every message
        R->>L: arm_joint_command, cmd_vel
        L->>B: the same command
        L->>F: the same command
        R->>L: joint_states at t
        L->>B: walk to t
        L->>F: walk to t
        L->>L: compare joints, fingertip, wheels, body
    end
```

`LiveTwin` publishes only to the copies, never to the real robot.

## States

`LiveTwin`:

```mermaid
stateDiagram-v2
    [*] --> Collecting: start()
    Collecting --> Running: 10 scans and joint_states
    Running --> Running: restart()
    Running --> Collecting: real clock jumps by more than 2 s
    Running --> Stopped: error in a copy
    Stopped --> Running: restart()
    Stopped --> Collecting: real clock jumps by more than 2 s
```

The differences mean something only while `LiveState::running` is true.

## Messages

This repository defines no message. It uses `sensor_msgs/JointState`, `geometry_msgs/Twist`, `sensor_msgs/LaserScan`, `nav_msgs/Odometry`, `std_msgs/String` and `std_srvs/SetBool` of [srf-engine](https://github.com/dooboostore-robotics/srf-engine).

| Name | Direction | Type | QoS |
|---|---|---|---|
| `joint_states` | from the real robot | `sensor_msgs/JointState` | `QOS_DEFAULT` |
| `arm_joint_command` | from the real robot, then to the copies | `sensor_msgs/JointState` | `QOS_DEFAULT` in, `QOS_COMMAND` out |
| `cmd_vel` | from the real robot, then to the copies | `geometry_msgs/Twist` | `QOS_DEFAULT` in, `QOS_CMD_VEL` out |
| `scan` | from the real robot | `sensor_msgs/LaserScan` | `QOS_SENSOR_DATA` |
| `arm/torque_state` | from the real robot | `std_msgs/String` (`on` · `off`) | `QOS_LATCHED` |
| `arm/set_torque` | service call to the copies | `std_srvs/SetBool` | – |
