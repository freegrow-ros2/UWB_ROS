# UWB 기반 Crazyflie 드론 & TurtleBot3 시뮬레이션 시스템 사용 가이드

---

## 1. 시스템 개요

### 1.1 프로젝트 구성

본 시스템은 GrowSpace UWB Creator Kit Q1을 활용한 두 가지 플랫폼의 시뮬레이션 및 실제 하드웨어 제어를 제공합니다.

| 플랫폼 | 시나리오 | 대수 |
|--------|---------|------|
| Crazyflie 2.1 (Brushless) | Waypoint Mission | 1대 |
| Crazyflie 2.1 (Brushless) | Dynamic Follow Me | 1대 |
| Crazyflie 2.1 (Brushless) | Swarm Show | 3대 |
| TurtleBot3 Burger | 위치 비교 시각화 | 1대 |
| TurtleBot3 Burger | Follow Me | 1대 |
| TurtleBot3 Burger | Geofencing | 1대 |

### 1.2 시스템 아키텍처

```
[드론 시뮬레이션]
  Q1 UWB Sim (±10cm 노이즈) → IQR 필터 → 시나리오 노드 → cmd_pos → CF2.1 Sim (Full Rigid Body)

[드론 실제]
  Q1 리스너(USB) → q1_gateway → IQR 필터 → crazyflie_bridge → Crazyradio PA → 드론

[터틀봇 시뮬레이션]
  Gazebo(TurtleBot3) + UWB Sim → 시나리오 노드 → /cmd_vel → 로봇

[터틀봇 실제]
  UWB Tag(USB Serial) → Robot SBC → ROS2 Topic → 시나리오 노드 → /cmd_vel
```

### 1.3 개발 환경

- **OS:** Ubuntu 22.04 LTS
- **ROS:** ROS2 Humble
- **Python:** 3.10+
- **시각화:** RViz2

---

## 2. 설치 및 빌드

### 2.1 의존성 설치

```bash
# ROS2 Humble 설치 (공식 가이드 참고)
sudo apt install ros-humble-desktop

# TurtleBot3 패키지
sudo apt install ros-humble-turtlebot3*

# 빌드 도구
sudo apt install python3-colcon-common-extensions
pip3 install numpy
```

### 2.2 워크스페이스 빌드

```bash
cd ~/ros2_ws
colcon build --packages-select q1_gateway_msgs q1_uwb_sim --symlink-install
source install/setup.bash
```

---

## 3. 드론 시나리오 사용법

### 3.1 하드웨어 사양

- **모터:** 4 x 0802-10000KV Brushless (30g/motor)
- **프로펠러:** 55mm, 35mm pitch
- **UWB 태그:** DWM1001 (~5g)
- **총 무게:** ~33g (드론 28g + UWB 5g)
- **T/W 비:** 3.61

### 3.2 시뮬레이션 실행

모든 드론 시나리오는 `sim:=true` (기본값)으로 시뮬레이션 모드에서 실행됩니다.
Gazebo 없이 순수 ROS2 노드로 동작하며, RViz2로 시각화합니다.

#### (1) Waypoint Mission (1대)

YAML 설정 파일에 정의된 3D 좌표를 따라 순차 자율 비행합니다.

```bash
# 시뮬레이션
ros2 launch q1_uwb_sim real_waypoint.launch.py

# 실제 드론
ros2 launch q1_uwb_sim real_waypoint.launch.py sim:=false
```

**웨이포인트 설정** (`config/waypoint_mission.yaml`):

```yaml
waypoint_mission:
  ros__parameters:
    num_drones: 1
    takeoff_height: 0.5
    hover_time: 3.0          # 각 WP에서 호버 시간
    reached_threshold: 0.5   # WP 도달 판정 거리

    cf0_waypoints_x: [-0.5, -0.5,  0.5,  0.5]
    cf0_waypoints_y: [-0.5,  0.5,  0.5, -0.5]
    cf0_waypoints_z: [ 0.5,  0.5,  0.5,  0.5]
```

**동작 순서:**
1. 이륙 → 설정 고도까지 상승
2. WP0 → WP1 → WP2 → WP3 순차 이동 (각 지점에서 3초 호버)
3. 시작 위치로 자동 복귀
4. 자동 착륙

#### (2) Dynamic Follow Me (1대)

인적 태그(HUMAN_01)를 실시간 추종합니다. 허용 오차 ±1.0m.

```bash
# 시뮬레이션 (원형 경로 인적 태그 시뮬 포함)
ros2 launch q1_uwb_sim real_follow_me.launch.py

# 실제 드론
ros2 launch q1_uwb_sim real_follow_me.launch.py sim:=false
```

**설정** (`config/drone_follow_me_params.yaml`):

```yaml
drone_follow_me:
  ros__parameters:
    follow_distance: 1.5     # 목표 추종 거리 (m)
    follow_height: 1.0       # 비행 고도 (m)
    max_speed: 0.4           # 최대 추종 속도 (m/s)
    qf_threshold: 30         # QF 임계값 (이하 시 정지)
    timeout_sec: 2.0         # 태그 유실 시 자동 호버
```

**안전 로직:**
- QF < 30 → 즉시 현재 위치에서 정지 비행
- 태그 데이터 2초 이상 미수신 → 자동 호버

#### (3) Swarm Show (3대)

3대 드론이 동기화된 대형을 순차적으로 전환합니다.

```bash
# 시뮬레이션
ros2 launch q1_uwb_sim real_swarm.launch.py

# 실제 드론
ros2 launch q1_uwb_sim real_swarm.launch.py sim:=false
```

**설정** (`config/swarm_show.yaml`):

```yaml
swarm_show:
  ros__parameters:
    num_drones: 3
    takeoff_height: 0.5
    formation_scale: 0.8     # 대형 크기 (m)
    hold_time: 5.0           # 각 대형 유지 시간
    min_separation: 0.3      # 최소 드론 간 거리
    formations: ['line', 'circle', 'v_shape', 'cross']
```

**대형 순서:** line → circle → V자 → cross → 착륙

**충돌 방지:** Potential-field 방식으로 드론 간 최소 이격 거리(0.3m) 유지

### 3.3 실제 드론 연결 설정

실제 Crazyflie 연결 시 `crazyflie_bridge` 노드가 cflib을 통해 제어합니다.

**드론 URI 설정** (launch 파라미터 또는 코드 내):

```yaml
crazyflie_bridge:
  ros__parameters:
    num_drones: 3
    uris:
      - 'radio://0/80/2M/E7E7E7E701'
      - 'radio://0/80/2M/E7E7E7E702'
      - 'radio://0/80/2M/E7E7E7E703'
    tag_ids: ['DEV_TAG_00', 'DEV_TAG_01', 'DEV_TAG_02']
    qf_threshold: 30
    timeout_sec: 2.0
    sim_mode: false
```

**실제 드론 비행 전 체크리스트:**
1. Crazyradio PA USB 연결 확인
2. Q1 리스너 USB 연결 + `q1_gateway` 노드 실행
3. 드론 배터리 충전 확인
4. 앵커 4개 위치 설정 및 좌표계 확인
5. `sim:=false`로 launch 실행

---

## 4. 터틀봇 시나리오 사용법

### 4.1 하드웨어 구성

- **로봇:** TurtleBot3 Burger
- **UWB:** Creator Kit Q1 Tag → Robot SBC(Raspberry Pi) USB Serial 연결
- **네트워크:** Robot SBC + Remote PC 동일 Wi-Fi

### 4.2 시뮬레이션 실행

터틀봇 시뮬레이션은 Gazebo + UWB 시뮬레이터를 사용합니다.

```bash
# 터미널 1: Gazebo 월드 + UWB 시뮬레이션
export TURTLEBOT3_MODEL=burger
ros2 launch q1_uwb_sim turtlebot3_uwb_world.launch.py
```

#### (1) 위치 비교 시각화

Odom(추측 항법)과 UWB 위치를 RViz2에 동시 표시합니다.

```bash
# 터미널 2: 비교 시각화 노드 + RViz2
ros2 launch q1_uwb_sim odom_uwb_compare.launch.py

# 터미널 3: 수동 조종 (키보드)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

**RViz2 표시 내용:**
- 빨간 경로: Odom 기반 위치 (시간 경과에 따라 드리프트 발생)
- 초록 경로: UWB 기반 위치 (절대 좌표, 노이즈 있음)
- 드리프트 거리: 텍스트 마커로 실시간 표시

#### (2) Follow Me

UWB 태그를 소지한 사용자를 로봇이 1.0m 거리를 유지하며 추종합니다.

```bash
# 터미널 2: Follow Me 노드
ros2 launch q1_uwb_sim follow_me.launch.py
```

**설정** (`config/follow_me_params.yaml`):

```yaml
follow_me:
  ros__parameters:
    target_tag_id: 'HUMAN_01'
    target_distance: 1.0      # 목표 거리 (m)
    distance_tolerance: 1.0   # 허용 오차 (m)
    max_speed: 0.3            # 최대 속도 (m/s)
    qf_threshold: 30          # QF 임계값
```

**Fail-safe:**
- QF 저하 → 로봇 즉시 정지 (`/cmd_vel` = 0)
- 태그 유실 → 정지 후 대기

#### (3) Geofencing

YAML로 정의된 가상 구역에 로봇이 진입/이탈 시 동작을 제어합니다.

```bash
# 터미널 2: Geofence 노드
ros2 launch q1_uwb_sim agv_geofence.launch.py

# 터미널 3: 수동 조종 (geofence 필터 거침)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_input
```

**구역 설정** (`config/agv_geofence_zones.yaml`):

```yaml
zones:
  - name: "위험 구역"
    type: forbidden          # 진입 금지 → 정지
    x_min: 3.5
    y_min: 2.5
    x_max: 4.8
    y_max: 3.8

  - name: "보행자 구역"
    type: slowdown           # 감속 → 최대 0.5m/s
    x_min: -2.0
    y_min: -1.5
    x_max: 2.0
    y_max: 1.5
    speed_limit: 0.5

  - name: "작업 구역"
    type: warn               # 경고 알림
    x_min: 2.0
    y_min: -3.5
    x_max: 4.5
    y_max: -1.0
```

**구역 타입:**
- `forbidden`: 진입 시 즉시 정지
- `slowdown`: 진입 시 속도 제한 적용
- `warn`: 진입 시 ROS2 토픽으로 경고 알림 발행
- `allowed`: 제한 없음

**데이터 흐름:**
```
teleop(/cmd_vel_input) → geofence 필터 → /cmd_vel → 로봇
```

---

## 5. 물리 시뮬레이션 상세

### 5.1 드론 동역학 모델

Full Rigid Body Dynamics (12-상태 뉴턴-오일러 방정식):

```
상태벡터: [x, y, z, vx, vy, vz, φ, θ, ψ, p, q, r]

병진: F = ma (추력벡터 + 중력 + 항력)
회전: τ = Iα + ω×(Iω) (모터 토크 + 자이로스코픽 효과)
```

**Bitcraze 공식 SDF 기반 파라미터:**

| 파라미터 | 값 | 설명 |
|---------|-----|------|
| 질량 | 0.0332 kg | 드론 + UWB 태그 |
| Ixx / Iyy / Izz | 1.95e-5 / 1.96e-5 / 3.44e-5 | 관성 모멘트 |
| 모터 상수 kf | 1.28192e-8 | N/(rad/s)² |
| 토크 상수 km | 0.005964552 | 토크/추력 비 |
| 모터 최대 RPM | 4791 rad/s | 0802-10000KV |
| 모터 시상수 | 0.02s | Brushless 응답 |
| T/W 비 | 3.61 | |

**내장 4단 캐스케이드 컨트롤러:**
```
위치 → 속도 → 자세 → 각속도/토크 → 모터 RPM
```

**500Hz 내부 sub-stepping:**
- 타이머: 50Hz (20ms)
- 물리: 500Hz (2ms × 10 sub-steps)
- 정확한 allocation matrix (np.linalg.inv로 자동 계산)

### 5.2 UWB 시뮬레이션

- **노이즈:** ±10cm Gaussian (range_noise_std: 0.10)
- **Trilateration:** 4앵커 최소자승법
- **IQR 필터:** window=20, k=1.5 (아웃라이어 제거)
- **발행 주기:** 10Hz

### 5.3 튜닝 결과

352세트 5대 병렬 자동 튜닝으로 찾은 최적값:

| 파라미터 | 값 |
|---------|-----|
| PID Kp / Ki / Kd | 1.000 / 0.095 / 0.395 |
| EKF Q_pos / Q_vel | 0.022 / 0.22 |
| EKF R_uwb / R_baro | 0.135 / 0.022 |

---

## 6. 파일 구조

```
q1_uwb_sim/
├── q1_uwb_sim/
│   ├── crazyflie_sim_node.py       # Full Rigid Body 드론 시뮬레이터
│   ├── uwb_drone_sim_node.py       # 드론용 UWB 시뮬레이터
│   ├── ekf_estimator_node.py       # EKF 위치 추정 (IQR+IMU+바로미터)
│   ├── crazyflie_bridge_node.py    # 실제 드론 제어 (cflib)
│   ├── waypoint_mission_node.py    # 드론 시나리오 1: Waypoint
│   ├── drone_follow_me_node.py     # 드론 시나리오 2: Follow Me
│   ├── swarm_show_node.py          # 드론 시나리오 3: Swarm
│   ├── drone_hover_test_node.py    # 호버 테스트 + 자동 PID 튜닝
│   ├── parallel_tune_node.py       # 5대 병렬 PID/EKF 튜닝
│   ├── uwb_sim_node.py             # 터틀봇용 UWB 시뮬레이터
│   ├── odom_uwb_compare_node.py    # 터틀봇 시나리오 1: 위치 비교
│   ├── follow_me_node.py           # 터틀봇 시나리오 2: Follow Me
│   ├── agv_geofence_node.py        # 터틀봇 시나리오 3: Geofencing
│   └── target_tag_sim_node.py      # 인적 태그 시뮬레이터
├── config/
│   ├── scenario_1drone_params.yaml # 1대 드론 시뮬 물리 파라미터
│   ├── swarm_sim_params.yaml       # 3대 군집 시뮬 파라미터
│   ├── waypoint_mission.yaml       # 웨이포인트 좌표
│   ├── drone_follow_me_params.yaml # 드론 추종 설정
│   ├── swarm_show.yaml             # 군집 대형 설정
│   ├── follow_me_params.yaml       # 터틀봇 추종 설정
│   ├── agv_geofence_zones.yaml     # 지오펜싱 구역 정의
│   └── hover_test_params.yaml      # 호버 테스트 + 튜닝 파라미터
├── launch/
│   ├── real_waypoint.launch.py     # 드론 Waypoint (sim/real 전환)
│   ├── real_follow_me.launch.py    # 드론 Follow Me (sim/real 전환)
│   ├── real_swarm.launch.py        # 드론 Swarm (sim/real 전환)
│   ├── drone_hover_test.launch.py  # 호버 테스트
│   ├── parallel_tune.launch.py     # 병렬 튜닝
│   ├── turtlebot3_uwb_world.launch.py  # Gazebo 월드
│   ├── odom_uwb_compare.launch.py  # 터틀봇 위치 비교
│   ├── follow_me.launch.py         # 터틀봇 Follow Me
│   └── agv_geofence.launch.py      # 터틀봇 Geofencing
└── docs/
    └── DEVELOPMENT_REPORT.md       # 이 문서
```

---

## 7. 실제 하드웨어 적용 가이드

### 7.1 드론 (Crazyflie 2.1 Brushless)

**시뮬 → 실제 전환:**

모든 launch 파일에서 `sim:=false`로 변경하면 `crazyflie_bridge` 노드가 활성화됩니다.
시나리오 노드는 동일한 ROS2 토픽을 사용하므로 **코드 변경 없이** 실제 드론에 적용됩니다.

```bash
# 실제 드론 Waypoint
ros2 launch q1_uwb_sim real_waypoint.launch.py sim:=false

# 실제 드론 Swarm
ros2 launch q1_uwb_sim real_swarm.launch.py sim:=false
```

**crazyflie_bridge가 자동으로 수행하는 것:**
1. Crazyradio PA로 드론 연결
2. 드론 EKF 활성화 (`stabilizer.estimator=2`)
3. UWB 위치 수신 → IQR 필터 → `cf.extpos.send_extpos()` 전송
4. 시나리오 노드의 `cmd_pos/takeoff/land` → `high_level_commander` 변환
5. QF 모니터링 + 자동 착륙 안전 로직

### 7.2 터틀봇 (TurtleBot3 Burger)

**Robot SBC 설정:**

```bash
# UWB Tag USB 연결 후
ls /dev/ttyACM*  # 포트 확인

# 시리얼 파싱 노드 실행 (q1_gateway 패키지)
ros2 run q1_gateway q1_gateway_node --ros-args -p serial_port:=/dev/ttyACM0
```

**데이터 포맷:** `POS,x,y,z,QF` (CSV, 미터 단위)

**좌표계 설정:**
```bash
# uwb_map → odom 정적 변환 (초기 오프셋)
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 uwb_map odom
```

---

## 8. 안전 로직 요약

### 드론

| 조건 | 동작 | 복구 |
|------|------|------|
| QF < 30 | 해당 드론 즉시 호버 | QF 복구 시 자동 재개 |
| 위치 데이터 2초 타임아웃 | 수직 자동 착륙 | - |
| 프로그램 종료 (Ctrl+C) | 전체 드론 비상 착륙 | - |

### 터틀봇

| 조건 | 동작 |
|------|------|
| QF 저하 | 즉시 정지 (/cmd_vel = 0) |
| 태그 유실 | 정지 후 대기 |
| forbidden 구역 진입 | 이동 차단 |
| slowdown 구역 진입 | 속도 제한 적용 |
