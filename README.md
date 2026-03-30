# UWB_ROS

GrowSpace Q1 UWB Creator Kit 기반 ROS2 Humble 실내 측위 통합 시스템

TurtleBot3 지상 로봇, Crazyflie 드론, Gazebo 시뮬레이션을 하나의 UWB 측위 인프라로 통합합니다.

---

## 시스템 아키텍처

```
┌─────────────────────────────────────────────────────────────────────────┐
│                          UWB_ROS Monorepo                               │
│                                                                         │
│  ┌─────────────────────────────────────────────────────────────────┐   │
│  │                    q1_gateway_msgs (ament_cmake)                 │   │
│  │         Tag · TagArray · TagFullData · AnchorDistance            │   │
│  │         Anchor · AnchorArray · GatewayStatus                    │   │
│  └──────────────────────┬──────────────────────────────────────────┘   │
│           ┌──────────────┼──────────────┬──────────────┐               │
│           ▼              ▼              ▼              ▼               │
│  ┌──────────────┐ ┌────────────┐ ┌────────────┐ ┌────────────────┐   │
│  │  q1_gateway   │ │q1_crazyflie│ │q1_turtlebot│ │  q1_uwb_sim    │   │
│  │              │ │            │ │            │ │                │   │
│  │ serial_tag   │ │ cf_driver  │ │ follow_me  │ │ uwb_sim        │   │
│  │ mqtt_bridge  │ │ uwb_extpos │ │ geofence   │ │ crazyflie_sim  │   │
│  │ serial_listen│ │ cf_scan    │ │ uwb_listen │ │ follow_me_sim  │   │
│  │              │ │            │ │ odom_uwb   │ │ geofence_sim   │   │
│  │              │ │            │ │            │ │ drone_sim      │   │
│  └──────────────┘ └────────────┘ └────────────┘ └────────────────┘   │
│    시리얼/MQTT       드론 제어      터틀봇 제어     Gazebo 시뮬레이션   │
└─────────────────────────────────────────────────────────────────────────┘
```

---

## 패키지 구성

| 패키지 | 설명 | 빌드 타입 | 노드 수 |
|--------|------|-----------|---------|
| `q1_gateway_msgs` | UWB 커스텀 메시지 정의 (Tag, TagArray, Anchor 등) | ament_cmake | - |
| `q1_gateway` | UWB 시리얼/MQTT 드라이버 (Developer Tag, Gateway) | ament_python | 3 |
| `q1_crazyflie` | Crazyflie 드론 드라이버 + UWB 외부 위치 연동 | ament_python | 3 |
| `q1_turtlebot` | TurtleBot3 Burger UWB 측위, Follow-Me, Geofence | ament_python | 4 |
| `q1_uwb_sim` | Gazebo 기반 UWB 시뮬레이션 (하드웨어 없이 테스트) | ament_python | 16 |

---

## 의존성 다이어그램

```mermaid
graph TD
    MSGS["q1_gateway_msgs<br/>(ament_cmake)<br/>메시지 정의"]

    GW["q1_gateway<br/>(ament_python)<br/>시리얼/MQTT 드라이버"]
    CF["q1_crazyflie<br/>(ament_python)<br/>드론 드라이버"]
    TB["q1_turtlebot<br/>(ament_python)<br/>터틀봇 제어"]
    SIM["q1_uwb_sim<br/>(ament_python)<br/>Gazebo 시뮬레이션"]

    GW --> MSGS
    CF --> MSGS
    TB --> MSGS
    SIM --> MSGS

    CF -.->|crazyswarm2| EXT_CS2["motion_capture_tracking_interfaces<br/>crazyflie_interfaces"]
    SIM -.->|Gazebo| EXT_GAZ["gazebo_ros_pkgs<br/>robot_state_publisher"]
    TB -.->|TurtleBot3| EXT_TB3["turtlebot3 패키지"]

    style MSGS fill:#4a90d9,color:#fff
    style GW fill:#50c878,color:#fff
    style CF fill:#ff6b6b,color:#fff
    style TB fill:#ffa500,color:#fff
    style SIM fill:#9b59b6,color:#fff
```

### 빌드 순서

```
1단계: q1_gateway_msgs  (메시지 — 반드시 먼저)
2단계: q1_gateway, q1_crazyflie, q1_turtlebot, q1_uwb_sim  (병렬 빌드 가능)
```

### 외부 의존성

| 패키지 | ROS2 의존성 | Python 의존성 |
|--------|-------------|---------------|
| `q1_gateway_msgs` | builtin_interfaces, rosidl | — |
| `q1_gateway` | rclpy, geometry_msgs, std_msgs | pyserial, paho-mqtt |
| `q1_crazyflie` | rclpy, geometry_msgs, nav_msgs, tf2_ros | cflib, numpy |
| `q1_turtlebot` | rclpy, geometry_msgs, nav_msgs, visualization_msgs, tf2_ros | numpy, pyserial |
| `q1_uwb_sim` | rclpy, geometry_msgs, nav_msgs, visualization_msgs, tf2_ros, gazebo_ros | numpy |

---

## 데이터 흐름 아키텍처

### 실제 하드웨어 데이터 흐름

```mermaid
flowchart LR
    subgraph HW["하드웨어"]
        TAG_R["로봇 UWB 태그<br/>(25A0)"]
        TAG_H["사람 UWB 태그<br/>(1E52)"]
        AN["UWB 앵커 ×4<br/>(AN0~AN3)"]
        GW_HW["Q1 Gateway"]
    end

    subgraph DRIVER["q1_gateway"]
        ST["serial_tag_node"]
        MB["mqtt_bridge_node"]
    end

    subgraph ROBOT["q1_turtlebot (로봇)"]
        FM["follow_me_node"]
        GF["geofence_node"]
        UL["uwb_listener_node"]
    end

    subgraph DRONE["q1_crazyflie (드론)"]
        CD["crazyflie_driver_node"]
        UE["uwb_extpos_node"]
    end

    TAG_R -->|USB Serial| ST
    TAG_H -->|UWB RF| AN
    AN -->|TWR| TAG_R
    GW_HW -->|MQTT| MB

    ST -->|"q1/tag/pose<br/>q1/tag/full"| FM
    ST -->|"q1/tag/pose"| GF
    ST -->|"q1/tag/pose"| UL

    ST -->|"q1/tag/pose"| UE
    MB -->|"q1/tags"| UE
    UE -->|"/poses"| CD

    FM -->|"/cmd_vel"| TB3["TurtleBot3"]
    GF -->|"/cmd_vel"| TB3
    CD -->|"Radio"| CF2["Crazyflie 2.x"]
```

### 시뮬레이션 데이터 흐름

```mermaid
flowchart LR
    subgraph GAZ["Gazebo"]
        ODOM["/odom<br/>(ground truth)"]
        WORLD["10m×8m 실내"]
    end

    subgraph SIM["q1_uwb_sim"]
        US["uwb_sim_node"]
        TTS["target_tag_sim_node"]
        FMS["follow_me_node"]
        GFS["geofence_node"]
        CS["crazyflie_sim_node"]
        UDS["uwb_drone_sim_node"]
    end

    ODOM -->|거리 계산 + 노이즈| US
    US -->|"q1/tag/pose<br/>q1/tag/full"| FMS
    US -->|"q1/tag/pose"| GFS
    TTS -->|"q1/tags (HUMAN_01)"| FMS
    FMS -->|"/cmd_vel"| GAZ
    CS -->|"/cfN/odom"| UDS
    UDS -->|"q1/tags"| CS
```

---

## 시퀀스 다이어그램

### Follow-Me 추종 시퀀스

```mermaid
sequenceDiagram
    participant Tag as UWB Tag (시리얼)
    participant Serial as serial_tag_node
    participant Follow as follow_me_node
    participant Odom as TurtleBot3 Odom
    participant Motor as /cmd_vel

    loop 10Hz
        Tag->>Serial: POS,0,25A0,x,y,z,qf
        Tag->>Serial: POS,1,1E52,x,y,z,qf
        Serial->>Follow: q1/tag/pose (로봇 위치)
        Serial->>Follow: q1/tag/pose (사람 위치)
        Odom->>Follow: /odom (heading)
        Follow->>Follow: QF 검사 (≥30?)
        Follow->>Follow: 점프 필터 (≤0.5m?)
        Follow->>Follow: 거리/각도 계산
        Follow->>Follow: P제어 (kp_lin=0.5, kp_ang=1.5)
        Follow->>Motor: /cmd_vel (linear.x, angular.z)
    end

    Note over Follow,Motor: 태그 신호 2초 끊김 → 자동 정지
    Note over Follow: QF < 30 → 데이터 무시
```

### Geofence 가상 울타리 시퀀스

```mermaid
sequenceDiagram
    participant Tag as UWB Tag
    participant Serial as serial_tag_node
    participant Geo as geofence_node
    participant Motor as /cmd_vel
    participant Viz as RViz2

    Serial->>Geo: q1/tag/pose (로봇 위치)
    Geo->>Geo: QF 검사 (≥30?)

    alt forbidden 영역 진입
        Geo->>Motor: /cmd_vel (0, 0) 즉시 정지
        Geo->>Viz: 빨간 마커 표시
    else slowdown 영역 진입
        Geo->>Motor: /cmd_vel (감속 제한)
        Geo->>Viz: 노란 마커 표시
    else warn 영역 진입
        Geo->>Geo: 경고 로그 출력
        Geo->>Viz: 주황 마커 표시
    else allowed 영역
        Geo->>Viz: 녹색 마커 표시
    end

    Geo->>Viz: geofence/zones (MarkerArray)
```

### Crazyflie UWB 비행 시퀀스

```mermaid
sequenceDiagram
    participant Tag as UWB Tag
    participant Serial as serial_tag_node
    participant Ext as uwb_extpos_node
    participant KF as Crazyflie Kalman Filter
    participant Driver as crazyflie_driver_node
    participant Drone as Crazyflie 2.x

    Serial->>Ext: q1/tag/pose (위치 + QF)
    Ext->>Ext: QF 검사 (≥30?)
    Ext->>Ext: 저역 통과 필터 (α=0.3)
    Ext->>KF: /poses (NamedPoseArray)
    KF->>Driver: 상태 추정 완료
    Driver->>Drone: Radio (cmd_pos)
    Drone->>Driver: /cfN/odom (피드백)

    Note over Ext,Drone: UWB 타임아웃 → 비상 착륙
    Note over Ext: QF < 80 → 드론 사용 금지 (위험)
```

### 시뮬레이션 UWB 측위 파이프라인

```mermaid
sequenceDiagram
    participant Gaz as Gazebo
    participant Sim as uwb_sim_node
    participant App as 응용 노드

    Gaz->>Sim: /odom (ground truth 위치)
    Sim->>Sim: 4개 앵커까지 거리 계산
    Sim->>Sim: 가우시안 노이즈 추가 (σ=0.05m)
    Sim->>Sim: 최소자승 삼변측량 (2D)
    Sim->>Sim: QF(Quality Factor) 산출
    Sim->>App: q1/tag/pose (Tag)
    Sim->>App: q1/tag/point (PointStamped)
    Sim->>App: q1/tag/full (TagFullData)

    Note over Sim,App: 실제 serial_tag_node와<br/>동일한 토픽/메시지 (drop-in)
```

---

## ROS2 토픽 맵

```
┌─ q1_gateway ─────────────────────────────────────────────────────────┐
│                                                                       │
│  serial_tag_node ──┬── q1/tag/pose    (q1_gateway_msgs/Tag)          │
│                    ├── q1/tag/point   (geometry_msgs/PointStamped)    │
│                    └── q1/tag/full    (q1_gateway_msgs/TagFullData)   │
│                                                                       │
│  mqtt_bridge_node ─┬── q1/gateway/status (q1_gateway_msgs/GatewayStatus) │
│                    ├── q1/anchors     (q1_gateway_msgs/AnchorArray)   │
│                    └── q1/tags        (q1_gateway_msgs/TagArray)      │
└───────────────────────────────────────────────────────────────────────┘

┌─ q1_turtlebot ────────────────────────────────────────────────────────┐
│                                                                       │
│  follow_me_node ────── /cmd_vel       (geometry_msgs/Twist)          │
│  geofence_node ─────── /cmd_vel       (geometry_msgs/Twist)          │
│  uwb_listener_node ─── /uwb/markers   (visualization_msgs/MarkerArray) │
│  odom_uwb_compare ──── /compare/*     (nav_msgs/Path, MarkerArray)   │
└───────────────────────────────────────────────────────────────────────┘

┌─ q1_crazyflie ────────────────────────────────────────────────────────┐
│                                                                       │
│  uwb_extpos_node ───── /poses         (NamedPoseArray)               │
│  crazyflie_driver ──┬── /cfN/odom     (nav_msgs/Odometry)           │
│                     └── TF: odom → cfN/base_link                     │
│  [구독] /cfN/cmd_pos, /cfN/takeoff, /cfN/land                       │
└───────────────────────────────────────────────────────────────────────┘
```

---

## 디렉토리 구조

```
UWB_ROS/
├── q1_gateway_msgs/                 # 커스텀 ROS2 메시지 (ament_cmake)
│   ├── msg/
│   │   ├── Tag.msg                  # id, x, y, z, quality
│   │   ├── TagArray.msg             # gateway_id, stamp, tags[]
│   │   ├── TagFullData.msg          # tag + anchor_count + anchors[]
│   │   ├── Anchor.msg               # id, pan_id, x, y, z
│   │   ├── AnchorArray.msg          # gateway_id, stamp, anchors[]
│   │   ├── AnchorDistance.msg        # id, x, y, z, distance
│   │   └── GatewayStatus.msg        # uwb_id, pan_id, ip, stamp
│   ├── CMakeLists.txt
│   └── package.xml
│
├── q1_gateway/                      # UWB 시리얼/MQTT 드라이버
│   ├── q1_gateway/
│   │   ├── serial_tag_node.py       # Developer Tag USB 시리얼
│   │   ├── mqtt_bridge_node.py      # Gateway MQTT 브릿지
│   │   └── serial_listener_node.py  # Listener 디바이스
│   ├── config/
│   │   ├── serial_tag_params.yaml   # 시리얼 설정
│   │   └── params.yaml              # MQTT 설정
│   └── launch/
│       ├── serial_tag.launch.py
│       └── q1_gateway.launch.py
│
├── q1_crazyflie/                    # Crazyflie 드론 제어
│   ├── q1_crazyflie/
│   │   ├── crazyflie_driver_node.py # 드론 하드웨어 드라이버
│   │   ├── uwb_extpos_node.py       # UWB→칼만필터 브릿지
│   │   └── scan_node.py             # Crazyflie 스캐너
│   ├── config/
│   │   ├── crazyflie_params.yaml    # 드론 제어 파라미터
│   │   └── uwb_extpos_params.yaml   # UWB 외부 위치 파라미터
│   └── launch/
│       ├── crazyflie.launch.py
│       └── uwb_flight.launch.py
│
├── q1_turtlebot/                    # TurtleBot3 UWB 제어
│   ├── q1_turtlebot/
│   │   ├── follow_me_node.py        # Follow-Me 추종 (P제어)
│   │   ├── geofence_node.py         # 가상 울타리 (사각형/다각형)
│   │   ├── uwb_listener_node.py     # UWB 시리얼 수신 + 시각화
│   │   └── odom_uwb_compare_node.py # 오도메트리-UWB 비교
│   ├── config/
│   │   ├── follow_me.yaml           # 추종 파라미터
│   │   └── geofence_zones.yaml      # 영역 설정 (5개 구역)
│   ├── launch/
│   │   ├── bringup.launch.py        # TurtleBot3 기본 시스템
│   │   ├── follow_me.launch.py
│   │   ├── geofence.launch.py
│   │   └── odom_uwb_compare.launch.py
│   └── docs/                        # 개발 문서 (docx 생성)
│
├── q1_uwb_sim/                      # Gazebo UWB 시뮬레이션
│   ├── q1_uwb_sim/                  # Python 노드 (16개)
│   │   ├── uwb_sim_node.py          # UWB 측위 시뮬레이션
│   │   ├── crazyflie_sim_node.py    # 드론 12-상태 동역학
│   │   ├── uwb_drone_sim_node.py    # 복수 드론 UWB
│   │   ├── follow_me_node.py        # 추종 시뮬레이션
│   │   ├── geofence_node.py         # 가상 울타리 시뮬레이션
│   │   ├── odom_uwb_compare_node.py # Odom-UWB 비교
│   │   ├── target_tag_sim_node.py   # 가상 사람 태그
│   │   ├── swarm_show_node.py       # 군집 비행
│   │   ├── waypoint_mission_node.py # 웨이포인트 네비게이션
│   │   └── ...
│   ├── config/                      # 파라미터 YAML (11개)
│   ├── launch/                      # 런치파일 (18개)
│   ├── models/                      # Gazebo SDF 모델
│   ├── worlds/                      # Gazebo 월드 파일
│   ├── urdf/                        # 로봇 URDF
│   └── rviz/                        # RViz2 설정
│
├── docs/                            # 통합 문서
│   ├── generate_docs.py             # 문서 자동 생성 스크립트
│   ├── 개발완료_보고서.docx
│   ├── 물품검사_검수조서.docx
│   ├── 인수인계서.docx
│   └── 프로그램_개발_작업일지.docx
│
└── README.md
```

---

## 빌드 및 설치

### 사전 요구사항

- Ubuntu 22.04 LTS
- ROS2 Humble Hawksbill
- Gazebo Classic 11 (시뮬레이션 시)

### 빌드

```bash
# 1. 워크스페이스에 클론
cd ~/ros2_ws/src
git clone https://github.com/SeongminJaden/UWB_ROS.git

# 2. 시스템 의존성 설치
sudo apt install ros-humble-turtlebot3* ros-humble-gazebo-ros-pkgs
pip3 install pyserial paho-mqtt numpy

# 3. 메시지 패키지 먼저 빌드 (필수)
cd ~/ros2_ws
colcon build --packages-select q1_gateway_msgs
source install/setup.bash

# 4. 나머지 전체 빌드
colcon build
source install/setup.bash

# 5. 환경변수 설정
echo 'export TURTLEBOT3_MODEL=burger' >> ~/.bashrc
echo 'export ROS_DOMAIN_ID=30' >> ~/.bashrc
source ~/.bashrc
```

---

## 사용법

### 1. TurtleBot3 실제 로봇 운용

```bash
# [터미널 1 - 로봇 RPi] TurtleBot3 기동
ros2 launch q1_turtlebot bringup.launch.py

# [터미널 2 - 로봇 RPi] Follow-Me 추종
ros2 launch q1_turtlebot follow_me.launch.py

# [터미널 2 - 대안] Geofence 가상 울타리
ros2 launch q1_turtlebot geofence.launch.py serial_port:=/dev/ttyUSB0

# [터미널 3 - PC] RViz2 시각화
rviz2
```

### 2. UWB 드라이버 단독 실행

```bash
# 시리얼 태그 (USB 직접 연결)
ros2 launch q1_gateway serial_tag.launch.py serial_port:=/dev/ttyUSB0

# MQTT 게이트웨이 연동
ros2 launch q1_gateway q1_gateway.launch.py mqtt_broker_ip:=192.168.1.100
```

### 3. Crazyflie 드론 비행

```bash
# UWB 위치 기반 자율 비행
ros2 launch q1_crazyflie uwb_flight.launch.py
```

### 4. Gazebo 시뮬레이션 (하드웨어 불필요)

```bash
# 기본 UWB 시뮬레이션 (로봇 + 앵커 4개)
ros2 launch q1_uwb_sim q1_uwb_world.launch.py

# Follow-Me 시뮬레이션 (로봇 + 가상 사람 태그)
ros2 launch q1_uwb_sim follow_me.launch.py

# Geofence 시뮬레이션
ros2 launch q1_uwb_sim geofence.launch.py

# 오도메트리 vs UWB 비교
ros2 launch q1_uwb_sim odom_uwb_compare.launch.py

# 드론 UWB 시뮬레이션
ros2 launch q1_uwb_sim drone_uwb_world.launch.py

# 다중 드론 군집 비행
ros2 launch q1_uwb_sim swarm_show.launch.py
```

---

## 핵심 파라미터

### q1_turtlebot (Follow-Me)

| 파라미터 | 값 | 설명 |
|----------|-----|------|
| `robot_tag_id` | `25A0` | 로봇 UWB 태그 ID |
| `target_tag_id` | `1E52` | 추종 대상 (사람) 태그 ID |
| `target_distance` | `1.0m` | 추종 유지 거리 |
| `max_speed` | `0.154 m/s` | 최대 선속도 (Burger 70%) |
| `max_angular` | `1.988 rad/s` | 최대 각속도 (Burger 70%) |
| `kp_linear` | `0.5` | 선속도 P게인 |
| `kp_angular` | `1.5` | 각속도 P게인 |
| `qf_threshold` | `30` | 최소 QF (이하 무시) |
| `timeout_sec` | `2.0` | 태그 신호 끊김 정지 대기 |

### q1_gateway (시리얼)

| 파라미터 | 값 | 설명 |
|----------|-----|------|
| `serial_port` | `/dev/ttyUSB0` | USB 시리얼 포트 |
| `baud_rate` | `115200` | 전송 속도 |
| `mode` | `lep` | lep(위치만) / lec(위치+앵커 거리) |
| `frame_id` | `uwb_link` | TF 프레임 |

### q1_crazyflie (드론)

| 파라미터 | 값 | 설명 |
|----------|-----|------|
| `uris` | `radio://0/80/2M` | Crazyflie Radio URI |
| `max_velocity_xy` | `0.5 m/s` | XY 최대 속도 |
| `max_velocity_z` | `0.3 m/s` | Z 최대 속도 |
| `hover_thrust` | `39000` | 호버링 추력 |
| `min_quality` | `30` | UWB QF 임계값 |
| `alpha` | `0.3` | 저역 통과 필터 (0~1) |
| `low_battery_voltage` | `3.3V` | 배터리 경고 임계값 |

### q1_uwb_sim (시뮬레이션)

| 파라미터 | 값 | 설명 |
|----------|-----|------|
| `range_noise_std` | `0.05m` | 거리 측정 가우시안 노이즈 |
| `publish_rate` | `10 Hz` | UWB 발행 주기 |
| `anchor0~3` | 꼭짓점 좌표 | 10m×8m 실내 앵커 배치 |

---

## QF(Quality Factor) 운용 기준

| QF 범위 | 상태 | 드론 | 터틀봇 |
|---------|------|------|--------|
| **QF ≥ 80** | 정상 (권장) | 안전 비행 가능 | 정밀 추종/측위 가능 |
| **30 ≤ QF < 80** | 주의 | **사용 금지** (충돌/추락 위험) | 오차 발생 가능 (점프/지연) |
| **QF < 30** | 위험 | **절대 사용 금지** | 사용 불가 (데이터 신뢰 불가) |

> 검수 시 로봇 태그·인적 태그 모두 QF 80 이상을 유지하는지 최소 5분간 확인합니다.

---

## 하드웨어 구성

| 구분 | 사양 | 비고 |
|------|------|------|
| 로봇 플랫폼 | TurtleBot3 Burger | max 0.22m/s, max 2.84rad/s |
| UWB 태그 | GrowSpace Q1 Tag | 로봇용 25A0, 사람용 1E52 |
| UWB 앵커 | GrowSpace Q1 Anchor ×4 | AN0(0,0) AN1(6.1,0) AN2(6.1,7.04) AN3(0,7.04) |
| 컴퓨팅 | Raspberry Pi 4 | Ubuntu 22.04, SSH 접속 |
| 시리얼 통신 | USB-UART | /dev/ttyUSB0, 115200baud |
| 드론 | Crazyflie 2.x | Crazyradio PA 제어 |
| LiDAR | LDS-01 | 선택적 활성화 |

### 앵커 배치도

```
  AN3(0, 7.04) ─────────────────── AN2(6.1, 7.04)
       │                                 │
       │          작업 공간               │
       │        (6.1m × 7.04m)           │
       │                                 │
  AN0(0, 0) ─────────────────────── AN1(6.1, 0)
```

시리얼 데이터 형식: `POS,<idx>,<tagID>,<x>,<y>,<z>,<qf>`

---

## 개발 환경

- **OS**: Ubuntu 22.04 LTS
- **ROS2**: Humble Hawksbill
- **시뮬레이션**: Gazebo Classic 11
- **언어**: Python 3.10+
- **빌드**: colcon (ament_cmake + ament_python)

---

## 문서

`docs/` 디렉토리에서 개발 문서를 자동 생성할 수 있습니다.

```bash
cd docs
pip3 install python-docx
python3 generate_docs.py
```

생성되는 문서:
- 개발완료 보고서
- 물품검사(검수) 조서
- 프로그램 개발 작업일지
- 인수인계서 (ROS2 설치, TurtleBot3 가이드, q1_uwb/q1_uwb_sim 포함)

---

## 라이선스

Apache-2.0
