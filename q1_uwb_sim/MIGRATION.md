# Gazebo Classic → Harmonic 마이그레이션

`q1_uwb_sim` 패키지를 Gazebo Classic 11(`gazebo_ros`) 기반에서
Gazebo Harmonic(`gz-sim 8` + `ros_gz_*`)로 이식한 작업 기록.

작업 시점: 2026-05-06 ~ 05-07
ROS2 Humble · Gazebo Sim 8.11.0 · ros_gz_sim/bridge (humble)

---

## TL;DR

- TurtleBot 단일 / 드론 5대 군집 / 통합 — **3개 시나리오 모두 헤드리스 pytest 통과** (~48 s).
- **시뮬 좌표계가 실제 앵커 박스와 일치** (2026-05-07 추가 작업): 6.44 × 6.29 m, 코너 원점, anchors at z=0.
- 신규 런치: `swarm_gazebo.launch.py`, `integrated.launch.py`.
- 신규 노드: `gz_spawner` (스폰 + 위치 sync), `gz_pose_sync` (위치 sync 단독).
- 외부 의존성 추가 없음. `python3-gz-transport13`, `python3-gz-msgs10`, `ros-humble-ros-gz*`만 있으면 동작.

### 좌표계 (center-origin, 2026-05-07~)

| 항목 | 값 |
|---|---|
| 원점 | **박스 중앙 (0, 0)** |
| 박스 크기 | 6.44 m (X) × 6.29 m (Y) |
| 앵커 위치 (4 코너) | DC08 SW (-3.22,-3.145,0) RED, 109F SE (+3.22,-3.145,0) GREEN, 4B24 NW (-3.22,+3.145,0) YELLOW, 568C NE (+3.22,+3.145,0) BLUE |
| 룸 dimensions | 7.04 × 6.89 m, floor center (0, 0) |
| 박스 X 범위 | [-3.22, +3.22] |
| 박스 Y 범위 | [-3.145, +3.145] |
| 비행 envelope (0.3m 인셋) | x∈[-2.92, +2.92], y∈[-2.845, +2.845] |
| 드론 시작 | (-2,-2), (-1,-2), (0,-2), (1,-2), (2,-2) — 박스 안 한 줄 (y=-2) |
| TurtleBot 시작 (기본) | (0, 0) — 원점 |
| TurtleBot 시작 (integrated) | (0, +1.5) — 드론 라인 (y=-2)과 분리 |
| swarm_show formation 중심 | (0, 0) |
| follow_me circle 중심/반경 | (0, 0) / 2.5 m |

---

## 1. 동기

기존 `q1_uwb_sim`은 Gazebo Classic 11 기반:
- 월드: `<plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so"/>`
- 모델: `libgazebo_ros_diff_drive.so`
- 런치: `gazebo_ros/launch/gzserver.launch.py` 인클루드

대상 시스템에는 Classic 런타임 (`ros-humble-gazebo-ros-pkgs`, `gazebo` 바이너리)이
설치돼 있지 않고 Harmonic만 설치돼 있어, 한 줄도 실행할 수 없었음.

선택지:
- (a) Gazebo Classic 설치 — 기존 코드 그대로, 단 Classic 11은 EOL
- (b) **Harmonic으로 마이그레이션** — 미래 호환, 분량 큼

(b) 선택. 결과는 본 문서.

---

## 2. 변경 내역

### 2.1 월드 파일 (`worlds/`)

| 파일 | 핵심 변경 |
|---|---|
| `q1_uwb_room.world` | SDF 1.6 → 1.10. `model://sun`, `model://ground_plane` 인클루드 → 인라인 정의. gz-sim 시스템 플러그인 5개 추가 (Physics, UserCommands, SceneBroadcaster, Sensors, Imu). 물리 `<physics type="ode">` → `type="ignored"` (gz는 엔진을 별도로 결정). |
| `q1_uwb_drone_room.world` | 동일 변경. 추가로 `gazebo_ros_state` 플러그인 제거 (Harmonic은 UserCommands가 같은 역할). |

검증: `gz sim -s --verbose 4 <world>` 로 두 월드 모두 에러 없이 로드 확인.

### 2.2 모델 SDF (`models/`)

| 모델 | 변경 |
|---|---|
| `q1_uwb_robot.sdf` | `libgazebo_ros_diff_drive.so` → `gz-sim-diff-drive-system`. wheel_diameter → wheel_radius. `<command_topic>cmd_vel</command_topic>` 같은 Classic 전용 태그 → `<topic>cmd_vel</topic>`. `gz-sim-pose-publisher-system`, `gz-sim-joint-state-publisher-system` 추가. |
| `crazyflie.sdf` | 시각 전용으로 유지 (모터/추력 플러그인 없음). 외부 텔레포트(`/world/.../set_pose`) 대상이라 `<gravity>false</gravity>` 그대로. SDF 1.6 → 1.10. |

토픽 매핑(diff drive):
- ROS `/cmd_vel` → gz `/cmd_vel` (`Twist`, ROS_TO_GZ)
- gz `/odom` → ROS `/odom` (`Odometry`, GZ_TO_ROS)
- gz `/tf` → ROS `/tf` (`Pose_V` → `TFMessage`, GZ_TO_ROS)
- gz `/world/q1_uwb_room/model/q1_uwb_robot/joint_state` → ROS `/joint_states`

### 2.3 런치 파일 (`launch/`)

| 파일 | 상태 | 비고 |
|---|---|---|
| `q1_uwb_world.launch.py` | **재작성** | `gazebo_ros/gzserver` → `ros_gz_sim/gz_sim`. `headless:=true`로 server-only. |
| `spawn_robot.launch.py` | **재작성** | `gazebo_ros/spawn_entity.py` → `ros_gz_sim/create`. |
| `turtlebot3_uwb_world.launch.py` | **alias** | TB3 공식 SDF가 Harmonic용으로 없어 q1_uwb_world에 위임. 차후 별도 SDF 작성 시 분리. |
| `drone_gazebo_world.launch.py` | **재작성** | gz_spawner로 cf0..cf4 스폰 + 위치 동기화. crazyflie_sim, uwb_drone_sim, RViz 통합. |
| `swarm_gazebo.launch.py` | **신규** | drone_gazebo_world + swarm_show. swarm_show는 8 s 지연 (구독 셋업 후). |
| `integrated.launch.py` | **신규** | TurtleBot + 드론 5대 한 월드. |
| 기타 (`follow_me`, `geofence`, `agv_geofence`, `odom_uwb_compare`, `swarm_show`, `waypoint_mission`, `drone_follow_me`, `drone_uwb_world`, `drone_hover_test`, `parallel_tune`, `real_*`) | 변경 없음 | gazebo_ros 의존 없음 — 그대로 동작. |

### 2.4 신규 노드 (`q1_uwb_sim/`)

#### `gz_pose_sync_node.py`

ROS `/cfN/odom` → gz `/world/<world>/set_pose` 단방향 동기화.

```yaml
parameters:
  world_name: q1_uwb_drone_room
  drone_names: ['cf0', 'cf1', 'cf2', 'cf3', 'cf4']
  rate_limit_hz: 50.0
  timeout_ms: 300
```

`gz.transport13` Python 바인딩 사용 — subprocess 호출 없이 ms 단위로 동작.

#### `gz_spawner_node.py`

스폰 + 위치 sync 통합. `ros_gz_sim create` 도구의 silent fail 사례 대안.

```yaml
parameters:
  world_name: q1_uwb_drone_room
  sdf_path: <crazyflie.sdf 절대 경로>
  drone_specs: "cf0:-2.0,-2.0:0.05;cf1:-1.0,-2.0:0.05;..."
  spawn_delay_s: 3.0       # gz 서버 부팅 대기
  set_pose_after_spawn: true
  rate_limit_hz: 50.0
```

내부 동작:
1. `spawn_delay_s` 대기 (gz 서비스 광고 기다림)
2. SDF 텍스트 인라인으로 EntityFactory create 서비스 호출
3. 모든 드론 스폰 후 `/cfN/odom` 구독 시작 → set_pose 동기화 루프

### 2.5 ros_gz_bridge YAML (`config/`)

| 파일 | 용도 |
|---|---|
| `turtlebot_bridge.yaml` | TurtleBot 시나리오 (clock + cmd_vel + odom + tf + joint_states) |
| `drone_bridge.yaml` | 드론 시나리오 (clock만) |
| `integrated_bridge.yaml` | 통합 시나리오 (turtlebot 항목 + clock) |

세 파일 모두 `parameter_bridge` 노드의 `config_file` 파라미터로 로드.

### 2.6 기타

- `setup.py` — `crazyflie` 모델 install 경로 추가 (이전 누락), `gz_spawner`/`gz_pose_sync` 콘솔 entry point 등록.
- `config/swarm_show.yaml` — `num_drones: 3` → `5` (스폰되는 5대와 일치).
- `models/*/model.config` — SDF 버전 표기 1.6 → 1.10.

### 2.7 좌표계 — center-origin (2026-05-07 작업)

기존 시뮬은 임의의 9 × 7 m 박스(원점 중앙)를 사용. 두 단계로 정렬:

**1단계 (오전)** — 실제 박스 크기 + 코너 원점 정렬: 6.44×6.29 m, DC08(0,0,0).

**2단계 (오후, 현재 적용)** — center-origin: 6.44×6.29 m, 박스 중앙=(0,0), 4 코너 anchor.
사용자 요청에 따라 박스 중앙이 0,0이고 4개 anchor가 각 꼭짓점에 위치하도록 변경.
이는 UWB 시스템에서 흔한 convention이고, 사람 follow_me circle처럼 대칭 동작에 자연스러움.

**월드 SDF (`worlds/`)**:
- 앵커 4코너: DC08(-3.22,-3.145,0) SW, 109F(+3.22,-3.145,0) SE, 4B24(-3.22,+3.145,0) NW, 568C(+3.22,+3.145,0) NE
- 앵커 z=0 (실제 calibration 일치)
- 모델 이름: `anchor_DC08_red` 등 실제 라벨
- floor/walls 박스 중앙 (0, 0), 크기 7.04 × 6.89 m

**YAML (`config/`)**: 11개 파일 모두 center-origin으로:
- `uwb_sim_params.yaml`, `drone_sim_params.yaml` — anchor 4코너, drone start (-2..+2, -2)
- `swarm_show.yaml` — center (0, 0)
- `parallel_tune`, `swarm_sim`, `scenario_1drone`, `hover_test` — anchor 좌표 + start 위치
- `follow_me_params.yaml`, `drone_follow_me_params.yaml` — circle center (0, 0)
- `geofence_zones.yaml`, `agv_geofence_zones.yaml` — 4분면으로 재정의

**Launch (`launch/`)**:
- `drone_gazebo_world.launch.py` `DRONE_START` (-2..+2, -2.0)
- `integrated.launch.py` 동일 + 로봇 spawn (0, 1.5)
- `q1_uwb_world.launch.py` / `spawn_robot.launch.py` 기본 `x_pose=0.0 y_pose=0.0`

→ 결과: 박스 대칭 좌표계라서 follow_me circle, swarm formation, geofence 4분면 등이 자연스럽게 표현됨. 실제 비행 envelope 코드(`boundary_x` 등)는 실제 anchor 박스 크기와 일치하는 한 시뮬에서 그대로 동작 (단, 실제 시스템도 center-origin으로 calibrate해야 일치).

---

## 3. 마이그레이션 중 발견한 함정

### 3.1 `ros_gz_sim create`의 silent fail

`-file <SDF> -name cfN`로 호출했을 때 `Requested creation of entity. OK creation of entity.` 로그 후 즉시 종료되지만 실제 모델은 생성되지 않는 사례 발생. `gz model --list`로 확인하면 cfN이 보이지 않음. 동일 SDF를 `gz service` CLI 또는 `gz.transport` Python 바인딩으로 직접 호출하면 정상 스폰됨.

→ **해결**: `gz_spawner_node.py`로 우회. 내부적으로 SDF 파일을 읽어 `EntityFactory.sdf` 필드(인라인 문자열)에 넣어 호출.

### 3.2 모델 install 경로 누락

`setup.py`의 `data_files`에 `q1_uwb_robot` 모델만 등록되어 있고 `crazyflie`는 빠져 있어, 빌드 후 `install/q1_uwb_sim/share/q1_uwb_sim/models/` 아래에 `crazyflie/`가 없어 `gz_spawner`가 `FileNotFoundError`로 죽었음. 추가하여 해결.

### 3.3 swarm_show 타이밍 문제

`drone_gazebo_world.launch.py` 안에서 `crazyflie_sim` 노드는 `TimerAction(period=5.0)`로 5 s 후 시작. `swarm_show`가 그보다 일찍 시작하면 `/cfN/takeoff` Float32 메시지를 발행해도 구독자가 없어 메시지가 손실됨. swarm_show는 자체적으로 3 s 대기 후 takeoff를 발행하는데, 이게 crazyflie_sim 시작 전이었음.

→ **해결**: `swarm_gazebo.launch.py`에서 swarm_show를 `TimerAction(period=8.0)`로 늦춰 시작.

### 3.4 SDF의 `<physics type="ode">` 무시됨

Harmonic은 SDF의 physics 엔진 지정을 `type="ignored"`로 받는 게 정석이고, 실제 엔진은 시스템 플러그인 (DartSim 기본)이 결정함. Classic 식 `<physics type="ode">`는 동작은 하지만 경고가 나옴.

### 3.5 set_pose 서비스 응답값 의미

`gz.msgs.Pose` 요청 → `gz.msgs.Boolean` 응답에서 `data: true`가 항상 "성공"을 의미하지는 않음. 모델 이름이 없거나 잘못된 경우에도 `data: true`로 응답하면서 동시에 gz 서버 stderr에 "Unable to update the pose for entity id:[0], name[xxx]"가 출력됨. 따라서 모델 이름이 정확한지 별도 검증 필요.

---

## 4. 테스트 방법

### 4.1 자동 스모크 테스트 (pytest)

```bash
cd ~/ros2_ws
source install/setup.bash
pytest-3 -p no:anyio -xvs src/UWB_ROS/q1_uwb_sim/test/test_smoke.py
```

`-p no:anyio`는 시스템 anyio 플러그인이 pytest 6.2와 충돌해서 끄는 옵션 (Ubuntu 22.04 환경 한정).

3개 시나리오를 헤드리스로 띄우고 필수 토픽이 발행되는지 확인:

| 시나리오 | 검증 토픽 |
|---|---|
| `turtlebot` | `/odom`, `/cmd_vel`, `/joint_states`, `/q1/tag/point` |
| `drone_swarm` | `/cf0/odom`, `/cf2/odom`, `/cf4/odom`, `/q1/tags` |
| `integrated` | `/odom`, `/cf0/odom`, `/cf3/odom`, `/q1/tag/point`, `/q1/tags` |

기대 결과: `============================== 3 passed in ~48s ==============================`

`colcon test`로도 실행 가능 (단, 이 경우 anyio 플러그인 차단 옵션 못 줘서 환경에 따라 실패할 수 있음 — 직접 pytest-3 권장).

### 4.2 수동 검증

#### TurtleBot 단독

```bash
source install/setup.bash
ros2 launch q1_uwb_sim q1_uwb_world.launch.py            # GUI
# 또는
ros2 launch q1_uwb_sim q1_uwb_world.launch.py headless:=true
```

별도 터미널에서:
```bash
# 토픽 확인
ros2 topic list                                  # /odom, /cmd_vel, /q1/tag/* 보여야 함
ros2 topic echo --once /odom                     # 위치 데이터 흘러야 함

# 텔레옵 또는 직접 명령
ros2 topic pub --rate 5 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.3}}'

# 4 s 후 다시 odom 확인 — x가 ~1.2m 증가했어야 함
ros2 topic echo --once /odom | grep -A3 position
```

검증 포인트:
- 초기 odom (0, 0, 0)
- cmd_vel 발행 후 x가 양수로 이동 (linear.x=0.3 m/s × 4 s ≈ 1.2 m)
- `/q1/tag/point` 데이터 흘러나옴 (UWB 노이즈 ±5 cm 포함)

#### 드론 5대 군집

```bash
ros2 launch q1_uwb_sim swarm_gazebo.launch.py
```

자동 시퀀스:
1. 0 s: gz 서버 시작
2. 3 s: cf0..cf4 스폰 (start positions: y=-2.0, x=-2..2)
3. 5 s: crazyflie_sim, uwb_drone_sim 시작
4. 8 s: swarm_show 시작 → 5대 takeoff 0.5 m
5. 14 s ~: line/circle/v_shape/cross formation 순환

별도 터미널 검증:
```bash
# 모든 드론 z=0.5 도달 확인
for i in 0 1 2 3 4; do
  ros2 topic echo --once /cf$i/odom | grep "z:"
done

# Gazebo 측 위치 (set_pose sync 확인)
gz model --list | grep cf
gz model -m cf0 -p
```

#### 통합 (TurtleBot + 드론)

```bash
ros2 launch q1_uwb_sim integrated.launch.py
```

별도 터미널:
```bash
# 로봇 주행
ros2 topic pub --rate 5 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.3}}'

# 드론 이륙
ros2 topic pub -1 /cf0/takeoff std_msgs/Float32 'data: 1.0'

# 결과 확인 — 둘 다 동시에 동작
ros2 topic echo --once /odom | grep position    # x가 증가
ros2 topic echo --once /cf0/odom | grep "z:"     # z ≈ 1.0
```

### 4.3 디버깅 명령

```bash
# gz 측 모델 목록 (실시간)
gz model --list

# gz 모델 위치
gz model -m cf0 -p

# gz 토픽 흐름
gz topic -l                                    # 모든 gz 토픽
gz topic -e -t /world/q1_uwb_drone_room/state -n 1   # 한 샘플

# ROS ↔ gz 브리지 상태
ros2 node info /gz_bridge

# 시뮬 + 실제 스택 로그 분리
ros2 launch q1_uwb_sim integrated.launch.py 2>&1 | tee /tmp/launch.log
grep -iE "err|fail|warn" /tmp/launch.log | grep -v "PolicyKit" | head
```

---

## 5. 앞으로 해야 할 일

### 5.1 우선순위 높음

- **TurtleBot world-frame UWB 보정**
  `uwb_sim_node`가 `/odom`(spawn-relative) 대신 `/model/q1_uwb_robot/pose`(world)를 구독하도록 변경. 현재는 robot이 박스 중앙에 spawn돼 있어 우연히 맞지만, 사용자가 `x_pose:=N`으로 다른 위치에 spawn하면 UWB 좌표가 어긋남. 이상적으로는 spawn 위치 무관하게 정확해야 함.

- **TurtleBot3 정식 SDF (Harmonic용)**
  현재 `turtlebot3_uwb_world.launch.py`는 `q1_uwb_world.launch.py`로 alias돼 있어 정확한 TB3 dimensions가 아님. 별도 `models/turtlebot3_burger/model.sdf`(gz-sim DiffDrive 플러그인 사용)을 작성해 분리 복원.

- **`use_sim_time` 일관성 검증**
  현재 TurtleBot은 `true`(gz `/clock` 사용), 드론은 `false`(wall clock). 통합 시나리오에서 두 시간계가 섞이지만 따로따로 동작하는 노드들이라 충돌은 없어 보임. 그래도 RViz 등에서 TF 시간 비교 시 문제 가능성 있음 — `use_sim_time:=true`로 강제하는 시나리오 한 번 검증 필요.

- **`gz_spawner` rate_limit 튜닝**
  현재 50 Hz. 드론 수 증가 시 부하가 누적됨. 5대 정도면 OK. 10대 이상은 별도 측정 필요 — async fire-and-forget 패턴으로 바꾸는 것도 고려.

### 5.2 기능 보강

- **drone_uwb_world.launch.py를 Harmonic 친화적으로 갱신**
  현재 ROS 노드만 띄우는데, 드론들을 RViz 마커로만 보여줌. drone_gazebo_world와 비교해 매번 필요 없으면 굳이 분리 유지할 필요는 없음 — 통합 검토.

- **`drone_follow_me_node.py`에 self_tag_id 사용 코드 검증**
  파라미터로 노출은 했지만 실제 노드 내부에서 어디 쓰이는지 확인. 미사용이면 자기 위치를 `/cfN/odom` 대신 UWB world 좌표로 직접 받는 경로 추가.

- **클릭 → goto / takeoff 통합 도구**
  `q1_gateway/click_to_cmdpos_bridge_node`로 RViz 클릭→`/cf1/cmd_pos` 변환은 됨. 통합 시나리오에서 한 RViz 안에 TurtleBot/드론 둘 다 보이는 RViz 프리셋이 있으면 더 편리.

- **`q1_uwb_sim` README에 검증된 launch 매트릭스 추가**
  어느 launch가 Harmonic에서 검증됐고 어느 게 안 됐는지 표 형태로.

### 5.3 테스트 보강

- **`test_smoke.py`에 데이터 검증 추가**
  현재는 토픽이 존재하기만 하면 PASS. 실제로 cmd_vel→odom 변화, takeoff→z 변화 등 동작 검증을 추가.

- **`launch_testing` 정식 도입**
  현재 subprocess 기반. ROS2 정식 launch_testing 프레임워크로 옮기면 colcon test와 더 잘 통합됨.

- **CI 통합 검토**
  GitHub Actions나 GitLab CI에서 헤드리스 Gazebo + 스모크 테스트 자동 실행.

### 5.4 실기 검증 (별도 작업)

마이그레이션과 직접 관계 없지만 작업 흐름상 다음 단계:

- **드론 cf1 단일 호버/팔로우미 실비행 검증**
  `enable_extpos: true`에서 EKF 발산 여부.

- **TurtleBot UWB-heading 실차 검증**
  `goto_node` / `follow_me_node`에 추가된 UWB-Δposition 기반 heading 추정이 실제로 `/odom` yaw보다 정확한지.

- **`/follow_me/manual_target` 토픽 활용 도구**
  Click-to-go 또는 음성 인식 등.

---

## 6. 참고 명령 모음

```bash
# 클린 빌드
cd ~/ros2_ws
rm -rf build install log
colcon build --symlink-install --packages-select \
  q1_gateway_msgs q1_gateway q1_uwb_sim q1_crazyflie q1_turtlebot
source install/setup.bash

# 단일 패키지 재빌드
colcon build --symlink-install --packages-select q1_uwb_sim

# 스모크 테스트
pytest-3 -p no:anyio -xvs src/UWB_ROS/q1_uwb_sim/test/test_smoke.py

# 잔여 프로세스 정리 (테스트 실패 후)
pkill -f 'gz sim'
pkill -f 'parameter_bridge'
pkill -f 'crazyflie_sim'
pkill -f 'gz_spawner'

# Python gz 바인딩 import 확인
python3 -c "
import sys; sys.path.insert(0, '/usr/lib/python3/dist-packages')
from gz.transport13 import Node
from gz.msgs10.entity_factory_pb2 import EntityFactory
print('gz Python OK')"
```
