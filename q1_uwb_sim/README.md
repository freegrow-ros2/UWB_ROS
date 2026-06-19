# q1_uwb_sim

GrowSpace UWB Creator Kit Q1의 **Gazebo 시뮬레이션** 패키지.
실제 `serial_tag_node`와 동일한 토픽/메시지를 퍼블리시하는 **드롭인 대체** 노드로,
하드웨어 없이 UWB 기반 알고리즘을 개발/테스트할 수 있다.

> **🚨 2026-05-07 — Gazebo Harmonic 마이그레이션 + center-origin 좌표계**
> Classic 11(`gazebo_ros`) → Harmonic(`gz-sim 8` + `ros_gz_*`).
> 좌표계: 박스 6.44 × 6.29 m, **박스 중앙 = (0, 0)**, 4 anchor가 각 코너에 z=0.
> 자세한 작업 내역, 테스트 방법, 향후 작업은 **[MIGRATION.md](MIGRATION.md)** 참조.
>
> 빠른 검증:
> ```bash
> source install/setup.bash
> pytest-3 -p no:anyio -xvs src/UWB_ROS/q1_uwb_sim/test/test_smoke.py
> # → 3 passed in ~48s (turtlebot / drone_swarm / integrated)
> ```

## 좌표계 (center-origin)

```
                    Y
                    ↑
                    │
      4B24 ●────────┼────────● 568C
   (-3.22,+3.145,0) │   (+3.22,+3.145,0)
                    │
                    │   비행 envelope
                    │   x∈[-2.92, +2.92]
                    │   y∈[-2.845, +2.845]
                    │
   ─────────────────★(0,0)─────────────── → X
                    │
                    │       ← 원점 = 박스 중앙
                    │
                    │       ⊙⊙⊙⊙⊙ ← 드론 5대 (y=-2)
                    │
      DC08 ●────────┼────────● 109F
   (-3.22,-3.145,0) │  (+3.22,-3.145,0)
```

- **앵커 4코너**: DC08(SW, red), 109F(SE, green), 4B24(NW, yellow), 568C(NE, blue), 모두 z=0
- **드론 시작**: (-2,-2), (-1,-2), (0,-2), (1,-2), (2,-2) — 박스 안 한 줄
- **TurtleBot 시작**: (0, 0) 기본 / (0, +1.5) 통합 시나리오
- **Formation/follow_me 중심**: (0, 0) — 원점

## 검증된 시나리오 (Harmonic)

| 런치 | 설명 | 헤드리스 검증 |
|---|---|---|
| `q1_uwb_world.launch.py` | TurtleBot 단독 + UWB sim | ✅ |
| `drone_gazebo_world.launch.py` | 드론 5대 + Gazebo 3D 시각화 | ✅ |
| `swarm_gazebo.launch.py` | 위 + swarm_show (formation 자동) | ✅ |
| `integrated.launch.py` | TurtleBot + 드론 5대 같은 월드 | ✅ |
| `turtlebot3_uwb_world.launch.py` | (alias → q1_uwb_world) | — |

위 런치 외 `follow_me`, `geofence`, `agv_geofence`, `odom_uwb_compare`, `swarm_show`,
`waypoint_mission`, `drone_follow_me`, `drone_uwb_world`, `drone_hover_test`,
`parallel_tune`, `real_*`은 Gazebo 의존성이 없어 변경 없이 동작.

## 실제 vs 시뮬레이션 비교

```mermaid
graph TB
    subgraph "실제 시스템 (q1_uwb)"
        HW_TAG["Developer Tag<br/>SpaceTag-DT1"] -- "USB Serial" --> HW_NODE["serial_tag_node"]
    end

    subgraph "시뮬레이션 (q1_uwb_sim)"
        GAZ["Gazebo diff_drive"] -- "/odom" --> SIM_NODE["uwb_sim_node"]
    end

    HW_NODE --> TOPICS
    SIM_NODE --> TOPICS

    subgraph TOPICS ["동일한 출력 토픽"]
        T1["q1/tag/pose<br/>(Tag)"]
        T2["q1/tag/point<br/>(PointStamped)"]
        T3["q1/tag/full<br/>(TagFullData)"]
    end

    TOPICS --> APP["다운스트림 노드<br/>(변경 없이 동작)"]

    style HW_NODE fill:#4CAF50,color:#fff
    style SIM_NODE fill:#2196F3,color:#fff
    style TOPICS fill:#FFF9C4
    style APP fill:#E1BEE7
```

## 시스템 아키텍처

```mermaid
graph TD
    subgraph "Gazebo Classic 11"
        WORLD["q1_uwb_room.world<br/>10m x 8m 방 + 앵커 마커 4개"]
        ROBOT["q1_uwb_robot.sdf<br/>diff_drive 로봇"]
        PLUGIN["libgazebo_ros_diff_drive"]
    end

    subgraph "ROS2 Humble"
        RSP["robot_state_publisher<br/>URDF → TF"]
        SIM["uwb_sim_node<br/>UWB 시뮬레이션"]
        TELEOP["teleop_twist_keyboard<br/>(사용자)"]
    end

    subgraph "토픽"
        CMD["/cmd_vel"]
        ODOM["/odom"]
        POSE["q1/tag/pose"]
        POINT["q1/tag/point"]
        FULL["q1/tag/full"]
    end

    TELEOP --> CMD --> PLUGIN
    PLUGIN --> ODOM --> SIM
    PLUGIN -- "TF: odom→base_footprint" --> RSP
    SIM --> POSE
    SIM --> POINT
    SIM --> FULL

    style WORLD fill:#FFF3E0
    style ROBOT fill:#FFF3E0
    style SIM fill:#2196F3,color:#fff
    style TELEOP fill:#4CAF50,color:#fff
```

## UWB 시뮬레이션 파이프라인

```mermaid
flowchart LR
    A["/odom에서<br/>로봇 위치 수신"] --> B["4개 앵커까지<br/>실제 거리 계산"]
    B --> C["Gaussian 노이즈<br/>추가<br/>(σ = 0.05m)"]
    C --> D["Least Squares<br/>삼변측량<br/>(Trilateration)"]
    D --> E["추정 위치 +<br/>Quality Factor<br/>계산"]
    E --> F["Tag / PointStamped /<br/>TagFullData<br/>퍼블리시"]
```

## TF 트리

```mermaid
graph TD
    ODOM["odom"] --> BF["base_footprint"]
    BF --> BL["base_link"]
    BL --> UWB["uwb_link"]
    BL --> WL["wheel_left_link"]
    BL --> WR["wheel_right_link"]
    BL --> CASTER["caster_link"]

    style ODOM fill:#BBDEFB
    style UWB fill:#C8E6C9
```

## 월드 레이아웃

```mermaid
graph TD
    subgraph "q1_uwb_room (10m x 8m)"
        A0["🔴 Anchor 0<br/>(-4.5, -3.5, 2.0)"]
        A1["🟢 Anchor 1<br/>(4.5, -3.5, 2.0)"]
        A2["🔵 Anchor 2<br/>(4.5, 3.5, 2.0)"]
        A3["🟡 Anchor 3<br/>(-4.5, 3.5, 2.0)"]
        ROBOT["🤖 Robot<br/>(0, 0)"]
    end

    style A0 fill:#FFCDD2
    style A1 fill:#C8E6C9
    style A2 fill:#BBDEFB
    style A3 fill:#FFF9C4
    style ROBOT fill:#E0E0E0
```

```
     -5        -4.5                     4.5       5
      ┌─────────●───────────────────────●─────────┐  y=4
      │      A3(노랑)               A2(파랑)       │
      │                                           │
      │                                           │
      │                 🤖 (0,0)                   │  y=0
      │                                           │
      │                                           │
      │      A0(빨강)               A1(초록)       │
      └─────────●───────────────────────●─────────┘  y=-4
     x=-5      -4.5                    4.5        5
```

## 패키지 구조

```
q1_uwb_sim/
├── package.xml
├── setup.py / setup.cfg
├── q1_uwb_sim/
│   ├── __init__.py
│   ├── uwb_sim_node.py              ← 핵심 UWB 시뮬레이션 노드
│   ├── odom_uwb_compare_node.py     ← 예제 1: Odom vs UWB 비교
│   ├── follow_me_node.py            ← 예제 2: 로봇 추종
│   ├── target_tag_sim_node.py       ← 예제 2: 가상 타깃 태그
│   └── geofence_node.py             ← 예제 3: 가상 구역 제어
├── config/
│   ├── uwb_sim_params.yaml          ← 앵커 위치, 노이즈 설정
│   ├── follow_me_params.yaml        ← Follow Me 파라미터
│   └── geofence_zones.yaml          ← 가상 구역 정의
├── launch/
│   ├── q1_uwb_world.launch.py       ← 메인 (Gazebo + 로봇 + UWB sim)
│   ├── robot_state_publisher.launch.py
│   ├── spawn_robot.launch.py
│   ├── odom_uwb_compare.launch.py   ← 예제 1 런치
│   ├── follow_me.launch.py          ← 예제 2 런치
│   └── geofence.launch.py           ← 예제 3 런치
├── rviz/
│   └── odom_uwb_compare.rviz        ← 예제 1 RViz 설정
├── models/q1_uwb_robot/
│   ├── model.config
│   └── q1_uwb_robot.sdf             ← Gazebo 로봇 모델
├── urdf/
│   └── q1_uwb_robot.urdf            ← TF용 URDF
└── worlds/
    └── q1_uwb_room.world            ← 10m x 8m 방 + 앵커 마커
```

## 빌드

```bash
cd ~/ros2_ws

# q1_gateway_msgs가 먼저 빌드되어야 함
colcon build --packages-select q1_gateway_msgs q1_uwb_sim
source install/setup.bash
```

## 실행

### 1. 시뮬레이션 전체 실행

```bash
# Terminal 1: Gazebo + 로봇 + UWB 시뮬레이션 노드
ros2 launch q1_uwb_sim q1_uwb_world.launch.py
```

### 2. 로봇 조종

```bash
# Terminal 2: 키보드로 로봇 이동
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### 3. UWB 데이터 확인

```bash
# Terminal 3: 태그 위치
ros2 topic echo q1/tag/pose

# 앵커 거리 포함 전체 데이터
ros2 topic echo q1/tag/full

# RViz용 PointStamped
ros2 topic echo q1/tag/point
```

### 실행 흐름 요약

```mermaid
sequenceDiagram
    participant U as 사용자 (키보드)
    participant G as Gazebo
    participant D as diff_drive plugin
    participant S as uwb_sim_node
    participant T as 다운스트림 노드

    U->>G: cmd_vel (Twist)
    G->>D: 물리 시뮬레이션
    D->>S: /odom (Odometry)
    Note over S: 앵커 거리 계산<br/>+ 노이즈 추가<br/>+ 삼변측량
    S->>T: q1/tag/pose (Tag)
    S->>T: q1/tag/point (PointStamped)
    S->>T: q1/tag/full (TagFullData)
```

---

## 예제 (Examples)

모든 예제는 **시뮬레이션이 먼저 실행 중**이어야 합니다.

```bash
# Terminal 1: 항상 먼저 실행
ros2 launch q1_uwb_sim q1_uwb_world.launch.py
```

### 예제 1 – Odom vs UWB 위치 비교

Odometry(추측 항법)와 UWB 추정 위치를 RViz2에 동시 표시하여 드리프트를 시각적으로 비교합니다.

```mermaid
graph LR
    subgraph Gazebo
        DD["diff_drive plugin"]
    end

    DD -- "/odom" --> CMP["odom_uwb_compare"]
    UWB["uwb_sim_node"] -- "q1/tag/pose" --> CMP

    CMP --> P1["compare/odom_path<br/>(Path, 초록)"]
    CMP --> P2["compare/uwb_path<br/>(Path, 파랑)"]
    CMP --> P3["compare/markers<br/>(MarkerArray)"]
    P1 & P2 & P3 --> RVIZ["RViz2"]

    style CMP fill:#9C27B0,color:#fff
    style RVIZ fill:#607D8B,color:#fff
```

```bash
# Terminal 2: 비교 노드 + RViz 실행
ros2 launch q1_uwb_sim odom_uwb_compare.launch.py

# Terminal 3: 키보드로 이동하며 경로 차이 관찰
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

RViz에서 확인 가능한 항목:
- **초록 경로**: Odom (부드럽지만 장기 드리프트)
- **파랑 경로**: UWB (노이즈 있지만 절대 위치)
- **빨간 선 + 텍스트**: 두 위치 간 실시간 편차(m)

---

### 예제 2 – Follow Me (로봇 추종)

사람이 소지한 **Human Tag**의 위치를 UWB 인프라(앵커 + Gateway)로 추적하고,
로봇이 해당 사람을 따라갑니다.

```mermaid
graph TB
    subgraph "실제 시스템"
        PERSON["사람<br/>(Human Tag)"] -. "UWB RF" .-> ANCHOR["Anchors"]
        ANCHOR -. "UWB RF" .-> GW["Gateway"]
        GW -- "MQTT" --> MQTT["mqtt_bridge_node"]
        MQTT -- "q1/tags<br/>(TagArray)" --> FM_REAL["follow_me_node"]
    end

    subgraph "시뮬레이션"
        SIM_PERSON["target_tag_sim<br/>(가상 사람)"]
        SIM_PERSON -- "q1/tags<br/>(TagArray)" --> FM_SIM["follow_me_node"]
    end

    FM_REAL -.- SAME["동일 코드"]
    FM_SIM -.- SAME

    style PERSON fill:#FF9800,color:#fff
    style SIM_PERSON fill:#FF9800,color:#fff
    style FM_REAL fill:#4CAF50,color:#fff
    style FM_SIM fill:#4CAF50,color:#fff
    style SAME fill:#E1BEE7
```

```mermaid
graph LR
    TGT["target_tag_sim<br/>(원형 경로)"] -- "q1/tags<br/>(TagArray)" --> FM["follow_me<br/>target_tag_id로 필터"]
    ODOM["/odom"] --> FM
    FM -- "/cmd_vel" --> ROBOT["Gazebo 로봇"]
    FM -- "follow_me/markers" --> RVIZ["RViz2"]

    style TGT fill:#FF9800,color:#fff
    style FM fill:#4CAF50,color:#fff
```

```mermaid
flowchart TD
    A["q1/tags 수신<br/>target_tag_id 필터"] --> B{QF 충분?<br/>타임아웃 X?}
    B -- No --> STOP["FAIL-SAFE: 즉시 정지<br/>cmd_vel = 0"]
    B -- Yes --> C["거리 & 방향 계산"]
    C --> D{"|거리 오차| > 1.0m?"}
    D -- Yes --> E["P-제어: 전진/후진<br/>+ 방향 보정"]
    D -- No --> F["정지 (허용 범위 내)<br/>방향만 보정"]
    E --> G["/cmd_vel 퍼블리시"]
    F --> G

    style STOP fill:#F44336,color:#fff
```

| 파라미터 | 값 | 설명 |
|----------|-----|------|
| `target_tag_id` | `HUMAN_01` | 추종할 Human Tag ID |
| `target_distance` | 1.0 m | 목표 유지 거리 |
| `distance_tolerance` | 1.0 m | 허용 오차 (±) |
| `qf_threshold` | 30 | QF 이하 시 정지 |
| `timeout_sec` | 2.0 s | 데이터 유실 시 정지 |
| `kp_linear` | 0.5 | 선속도 P 게인 |
| `kp_angular` | 1.5 | 각속도 P 게인 |

```bash
# Terminal 2: 가상 사람(Human Tag) + Follow Me 실행
ros2 launch q1_uwb_sim follow_me.launch.py

# RViz에서 사람(노란 구) + 허용 범위(원) + 상태 텍스트 확인
```

**실제 환경 전환**: `target_tag_sim` 대신 `mqtt_bridge_node`를 실행하면,
동일한 `follow_me_node`가 실제 Human Tag를 추종합니다.
`target_tag_id`만 실제 태그 ID로 변경하면 됩니다.

**수동 타깃 설정**: RViz에서 `Publish Point` 도구로 클릭하면 타깃이 해당 위치로 전환됩니다.

---

### 예제 3 – Geofencing (가상 구역 제어)

YAML로 정의된 사각형 구역에 로봇 진입/이탈 시 정지 또는 알림을 수행합니다.

```mermaid
graph LR
    UWB["uwb_sim_node"] -- "q1/tag/pose" --> GF["geofence_node"]
    GF -- "/cmd_vel (stop)" --> ROBOT["Gazebo 로봇"]
    GF -- "geofence/alerts<br/>(String)" --> LOG["터미널 로그"]
    GF -- "geofence/zones<br/>(MarkerArray)" --> RVIZ["RViz2"]

    style GF fill:#F44336,color:#fff
```

```mermaid
flowchart TD
    A["UWB 위치 수신"] --> B["각 구역별 포함 여부 판정"]
    B --> C{구역 타입?}
    C -- "forbidden" --> D["즉시 cmd_vel=0 전송<br/>+ ENTER 알림"]
    C -- "warn" --> E["경고 로그 출력<br/>+ ENTER 알림"]
    C -- "allowed" --> F["정보 로그만"]
    B --> G{이전과 상태 변경?}
    G -- "진입 (Enter)" --> H["geofence/alerts 퍼블리시"]
    G -- "이탈 (Exit)" --> I["geofence/alerts 퍼블리시"]
```

기본 구역 설정 (`config/geofence_zones.yaml`):

| 구역 | 타입 | 영역 | 동작 |
|------|------|------|------|
| `danger_zone` | `forbidden` | (3.0,2.0)-(4.5,3.5) | 로봇 정지 |
| `restricted_area` | `warn` | (-4.0,-3.5)-(-2.5,-2.0) | 경고 로그 |
| `charging_station` | `allowed` | (-1.0,-1.0)-(1.0,1.0) | 정보만 |

```bash
# Terminal 2: Geofence 노드 실행
ros2 launch q1_uwb_sim geofence.launch.py

# Terminal 3: 로봇을 이동시켜 구역 진입/이탈 테스트
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Terminal 4: 알림 모니터링
ros2 topic echo geofence/alerts
```

구역을 커스터마이즈하려면 `config/geofence_zones.yaml`을 수정하세요:

```yaml
geofence_node:
  ros__parameters:
    zone_names: ["my_zone"]
    my_zone:
      type: "forbidden"    # forbidden / warn / allowed
      x_min: 1.0
      x_max: 3.0
      y_min: -1.0
      y_max: 1.0
```

---

## 파라미터 설정

`config/uwb_sim_params.yaml`에서 조정 가능:

| 파라미터 | 기본값 | 설명 |
|----------|--------|------|
| `anchor0` | `[-4.5, -3.5, 2.0]` | 앵커 0 위치 (빨강) |
| `anchor1` | `[4.5, -3.5, 2.0]` | 앵커 1 위치 (초록) |
| `anchor2` | `[4.5, 3.5, 2.0]` | 앵커 2 위치 (파랑) |
| `anchor3` | `[-4.5, 3.5, 2.0]` | 앵커 3 위치 (노랑) |
| `range_noise_std` | `0.05` | 거리 측정 노이즈 표준편차 (m) |
| `tag_id` | `SIM_TAG_01` | 시뮬레이션 태그 ID |
| `pan_id` | `0001` | PAN ID |
| `frame_id` | `uwb_link` | TF 프레임 ID |
| `uwb_z_offset` | `0.3` | 로봇 위 태그 높이 (m) |
| `publish_rate` | `10.0` | 퍼블리시 주기 (Hz) |

### 노이즈 조정 예시

```bash
# 노이즈 크게 (열악한 환경 시뮬레이션)
ros2 launch q1_uwb_sim q1_uwb_world.launch.py

# 별도 터미널에서 런타임 파라미터 변경
ros2 param set /q1_uwb_sim range_noise_std 0.2
```

## 로봇 스펙

| 항목 | 값 |
|------|-----|
| 바디 | 0.30 x 0.26 x 0.10 m (box) |
| 구동 | 2-wheel diff drive |
| 휠 간격 | 0.30 m |
| 휠 직경 | 0.10 m |
| 캐스터 | 0.025 m 반경 (후방) |
| UWB 태그 | base_link 위 0.35 m |

## 의존성

- ROS2 Humble
- Gazebo Classic 11
- `q1_gateway_msgs` (같은 워크스페이스 필요)
- `gazebo_ros_pkgs`
- `robot_state_publisher`
- `teleop_twist_keyboard` (조종용)
- Python: `numpy`
