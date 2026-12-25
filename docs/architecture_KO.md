[English](architecture.md) · 한국어

# 구조

> **한 줄로**: 서로 기대지 않는 세 부분이다. `world` 는 센서로 만든 지도를 시뮬레이터의 세상으로 바꾸고, `calibration` 은 녹화한 동작 둘에서 물리값을 찾고, `mirror` 는 진짜 로봇 옆에서 복제 시뮬 둘을 돌린다. 로봇 자체는 늘 앱이 준다. 라이브러리는 앱이 준 함수를 부른다.

## 부분

```mermaid
flowchart LR
    REAL["진짜 로봇의 앱"] -- "녹화" --> CAL
    REAL -- "실시간 topic" --> LT
    PLY["surface.ply"] --> MW
    subgraph T["srf-twin"]
        CAL["calibration<br/>fit_arm · fit_base"]
        LT["mirror<br/>LiveTwin"]
        MW["world<br/>MapWorld"]
    end
    CAL -- "값 + sigma" --> APP["앱<br/>respond · spawn"]
    APP -- "SimRobot" --> LT
    MW -- "세상" --> APP
```

| 부분 | 코드 | 하는 일 |
|---|---|---|
| world | `MapWorld`, `collision_boxes` | 지도를 읽는다. 카메라와 라이다는 잰 면을 보고, 로봇은 그 면에서 만든 5 cm 칸 상자에 부딪힌다. 채운 면은 참 보기에만 그리고, 못 본 곳은 비어 있다 |
| world | `clearances` | 로봇을 준 자세들에 놓고, 바닥이 아닌 가장 가까운 것까지의 틈을 돌려준다 (6 cm 까지만) |
| calibration | `fit` | 되돌려 본 결과로 푸는 최소제곱: (녹화 − 되틀기) / σ 와 (값 − 보통값) / 폭. Levenberg–Marquardt, 미분은 차분으로 |
| calibration | `fit_arm` → `fit_base` → `conclude` | 팔의 값을 먼저, 거기서 시작해 바퀴와 몸의 값, 끝으로 불확실도 · 상관 · 읽을 수 있는 보고 |
| calibration | `ScanMatcher`, `scan_poses` | 라이다만으로 몸이 어디 있는지 (점–선 ICP). 보이는 벽이 둘보다 많아야 한다 |
| calibration | `score`, `scan_score` | 참 자세와의 차이. 참을 아는 곳에서만 |
| mirror | `LiveTwin`, `SimRobot` | 복제 둘 (보통값, 찾은 값) 이 진짜 로봇과 같은 명령을 받는다 |
| 함께 | `track.hpp` | `Recording`, `Response`, 시각이 붙은 기록 |

## 스레드

| 일 | 도는 곳 |
|---|---|
| `fit`: 값을 바꿔 되틀기 | 한꺼번에 `threads` 개까지: 앱의 `respond` 는 나란히 불러도 안전해야 한다 |
| `LiveTwin` 의 구독 | `connect` 가 돌려준 Context 의 executor; 메시지를 줄에 넣기만 한다 |
| `LiveTwin` 의 복제: 물리, 견주기, `draw` | 제 스레드 하나가 복제 둘을 다 맡는다 |

복제는 진짜 `joint_states` 의 시각까지만 나아간다. 그래서 네트워크가 느리면 트윈은 늦어질 뿐 (`LiveState::behind`) 달라지지 않는다.

## 흐름

### 맞추기

```mermaid
sequenceDiagram
    participant A as 앱
    participant C as calibration
    participant R as respond (앱)
    A->>C: fit_arm(팔 동작의 녹화)
    loop 더 안 나아질 때까지, 또는 정한 횟수까지
        C->>R: 값을 바꿔 나란히 되틀기
        R-->>C: 관절, 몸
    end
    C-->>A: Fit
    A->>C: fit_base(몸 동작의 녹화, 시작 = 팔의 값)
    C-->>A: Fit
    A->>C: conclude(arm, base)
    alt 남은 차이가 너무 크다
        C-->>A: good = false: 이 값들로는 녹화를 설명하지 못한다
    else
        C-->>A: found, sigma, report
    end
```

녹화에 드러나지 않는 값은 보통의 폭을 그대로 sigma 로 갖고, 보고에는 "가릴 수 없음" 이라고 나온다. 녹화에 팔 명령이 없거나 scan 으로 몸의 자리를 알 수 없으면 `std::runtime_error` 를 던진다.

### 따라가기

```mermaid
sequenceDiagram
    participant R as 진짜 로봇의 앱
    participant L as LiveTwin
    participant B as 복제, 보통값
    participant F as 복제, 찾은 값
    R->>L: scan (서 있는 동안 10 장)
    L->>B: 그 자리 · 그 자세로 spawn
    L->>F: 그 자리 · 그 자세로 spawn
    loop 메시지마다
        R->>L: arm_joint_command, cmd_vel
        L->>B: 같은 명령
        L->>F: 같은 명령
        R->>L: 시각 t 의 joint_states
        L->>B: t 까지 나아가기
        L->>F: t 까지 나아가기
        L->>L: 관절, 손끝, 바퀴, 몸을 견준다
    end
```

`LiveTwin` 은 복제에만 publish 하고, 진짜 로봇에는 절대 보내지 않는다.

## 상태

`LiveTwin`:

```mermaid
stateDiagram-v2
    state "모으는 중" as Collecting
    state "도는 중" as Running
    state "멈춤" as Stopped
    [*] --> Collecting: start()
    Collecting --> Running: scan 10 장과 joint_states
    Running --> Running: restart()
    Running --> Collecting: 진짜 시계가 2 s 넘게 뛰었다
    Running --> Stopped: 복제에서 오류
    Stopped --> Running: restart()
    Stopped --> Collecting: 진짜 시계가 2 s 넘게 뛰었다
```

차이 값은 `LiveState::running` 이 true 일 때만 뜻이 있다.

## 메시지

이 저장소가 정한 메시지는 없다. [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 의 `sensor_msgs/JointState`, `geometry_msgs/Twist`, `sensor_msgs/LaserScan`, `nav_msgs/Odometry`, `std_msgs/String`, `std_srvs/SetBool` 을 쓴다.

| 이름 | 방향 | 타입 | QoS |
|---|---|---|---|
| `joint_states` | 진짜 로봇에서 | `sensor_msgs/JointState` | `QOS_DEFAULT` |
| `arm_joint_command` | 진짜 로봇에서, 그다음 복제로 | `sensor_msgs/JointState` | 받을 때 `QOS_DEFAULT`, 낼 때 `QOS_COMMAND` |
| `cmd_vel` | 진짜 로봇에서, 그다음 복제로 | `geometry_msgs/Twist` | 받을 때 `QOS_DEFAULT`, 낼 때 `QOS_CMD_VEL` |
| `scan` | 진짜 로봇에서 | `sensor_msgs/LaserScan` | `QOS_SENSOR_DATA` |
| `arm/torque_state` | 진짜 로봇에서 | `std_msgs/String` (`on` · `off`) | `QOS_LATCHED` |
| `arm/set_torque` | 복제에 부르는 서비스 | `std_srvs/SetBool` | – |
