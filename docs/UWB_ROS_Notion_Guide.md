# UWB_ROS — 설치 & 실행 가이드 (전체)

> GrowSpace Q1 UWB Creator Kit 기반 ROS2 Humble 실내 측위 통합 시스템
> TurtleBot3 · Crazyflie 군집 · Gazebo Harmonic · NVIDIA Isaac Sim 4.5 강화학습
>
> **노션 사용법**: 이 파일을 Notion에서 `Import → Markdown & CSV`로 끌어다 놓으면
> 제목/표/코드블록이 그대로 페이지로 들어갑니다.

---

## 0. 한눈에 보기

| 구분 | 내용 |
|---|---|
| OS / 미들웨어 | Ubuntu 22.04 + ROS2 Humble |
| 워크스페이스 | `~/ros2_ws` (소스: `~/ros2_ws/src/UWB_ROS`) |
| 패키지 | `q1_gateway_msgs`, `q1_gateway`, `q1_crazyflie`, `q1_turtlebot`, `q1_uwb_sim`, `q1_isaac_sim` |
| 시뮬레이터 | Gazebo Harmonic (gz sim), NVIDIA Isaac Sim 4.5 (conda) |
| 실기 | Crazyflie 2.x (+Crazyradio), TurtleBot3, UWB 앵커/태그(시리얼) |
| 좌표계 | center-origin (앵커 박스 중앙 = 원점), 박스 6.44×6.29 m, 룸 7.04×6.89 m, 천장 4 m |

빌드 순서(의존성): **1) `q1_gateway_msgs`** → **2) 나머지 패키지(병렬 가능)**.

---

## 1. ROS2 Humble 설치 (처음부터)

> 이미 ROS2 Humble이 있으면 1장을 건너뛰고 2장으로.

### 1.1 로캘

```bash
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
```

### 1.2 APT 저장소 등록

```bash
sudo apt install -y software-properties-common curl
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
```

### 1.3 ROS2 + 개발도구 설치

```bash
sudo apt install -y ros-humble-desktop          # RViz/데모 포함 풀버전
sudo apt install -y ros-dev-tools python3-colcon-common-extensions python3-rosdep
# rosdep 초기화 (최초 1회)
sudo rosdep init 2>/dev/null; rosdep update
```

### 1.4 환경 소싱 (셸 시작마다)

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source /opt/ros/humble/setup.bash
```

---

## 2. 워크스페이스 & 소스 준비

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
# 저장소 배치 (이미 있으면 생략)
# git clone <UWB_ROS repo> UWB_ROS
ls UWB_ROS    # q1_* 패키지들이 보여야 함
```

---

## 3. 의존성 설치

### 3.1 rosdep으로 ROS 의존성 자동 설치

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
```

이 명령이 각 `package.xml`의 의존성을 설치한다. 주요 항목:

| 패키지 | 핵심 ROS 의존성 |
|---|---|
| q1_gateway_msgs | `builtin_interfaces`, `rosidl_default_runtime` |
| q1_gateway | `rclpy`, `geometry_msgs`, `std_msgs`, `python3-serial` |
| q1_crazyflie | `rclpy`, `geometry_msgs`, `nav_msgs`, `tf2_ros`, `python3-numpy`, `motion_capture_tracking_interfaces` |
| q1_turtlebot | `rclpy`, `geometry_msgs`, `nav_msgs`, `tf2_ros`, `visualization_msgs` |
| q1_uwb_sim | `rclpy`, `gazebo_ros_pkgs`, `robot_state_publisher`, `turtlebot3_description`, `tf2_ros`, `visualization_msgs` |
| q1_isaac_sim | `rclpy`, `sensor_msgs`, `geometry_msgs`, `tf2_ros` |

> `motion_capture_tracking_interfaces`가 rosdep으로 안 잡히면 Crazyswarm2에서 소스로 받거나,
> 해당 의존을 쓰지 않는 노드만 빌드한다.

### 3.2 pip(파이썬) 의존성

```bash
# 실기 Crazyflie / UWB 시리얼 / 게이트웨이
pip3 install --user cflib pyserial numpy
# MQTT 브리지(q1_gateway/mqtt_bridge)를 쓸 때만
pip3 install --user paho-mqtt
# Isaac 정책 ONNX 추론 노드(q1_isaac_sim/rl_inference)를 쓸 때만
pip3 install --user onnxruntime
```

### 3.3 Gazebo Harmonic (드론/AGV 시뮬을 쓸 때)

```bash
sudo apt install -y ros-humble-ros-gz        # ros_gz 브리지 (Harmonic 연동)
# gz sim 본체가 없으면:
sudo apt install -y gz-harmonic || sudo apt install -y ignition-gazebo6
```

### 3.4 TurtleBot3 (실기/시뮬 turtlebot 모델을 쓸 때)

```bash
sudo apt install -y ros-humble-turtlebot3 ros-humble-turtlebot3-description
echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc
```

---

## 4. 빌드

```bash
cd ~/ros2_ws
# 1) 메시지 패키지 먼저
colcon build --packages-select q1_gateway_msgs
source install/setup.bash
# 2) 나머지 전체
colcon build --symlink-install
source install/setup.bash
```

특정 패키지만:

```bash
colcon build --packages-select q1_uwb_sim --symlink-install
```

> `--symlink-install`은 파이썬 파일 수정 시 재빌드 없이 반영된다(런치/노드 추가는 재빌드 필요).

---

## 5. 실행법 — 시뮬레이션 (q1_uwb_sim)

> 모든 실행 전 `source ~/ros2_ws/install/setup.bash`.

### 5.1 Gazebo 월드

```bash
ros2 launch q1_uwb_sim q1_uwb_world.launch.py          # TurtleBot UWB 월드
ros2 launch q1_uwb_sim drone_uwb_world.launch.py       # 드론 룸 + UWB 앵커
ros2 launch q1_uwb_sim turtlebot3_uwb_world.launch.py  # TurtleBot3 모델 월드
```

### 5.2 추종 / 미션 / 군집

```bash
ros2 launch q1_uwb_sim follow_me.launch.py        # UWB 태그 추종 (지상)
ros2 launch q1_uwb_sim drone_follow_me.launch.py  # 드론 follow-me
ros2 launch q1_uwb_sim waypoint_mission.launch.py # 웨이포인트 미션
ros2 launch q1_uwb_sim swarm_show.launch.py       # 군집 비행 쇼
ros2 launch q1_uwb_sim drone_hover_test.launch.py # 드론 hover 테스트
ros2 launch q1_uwb_sim geofence.launch.py         # 안전영역(geofence)
ros2 launch q1_uwb_sim parallel_tune.launch.py    # 게인 병렬 튜닝
```

### 5.3 개별 노드 직접 실행 (예시)

```bash
ros2 run q1_uwb_sim uwb_sim          # UWB 측위 시뮬
ros2 run q1_uwb_sim ekf_estimator    # EKF 추정기
ros2 run q1_uwb_sim crazyflie_sim    # 드론 12-state 동역학
ros2 run q1_uwb_sim gz_spawner       # gz 모델 스폰
```

---

## 6. 실행법 — 실기 Crazyflie (q1_crazyflie)

> 전제: Crazyradio PA 연결, `pip3 install cflib`, URI 확인(`radio://0/80/2M/E7E7E7E7E7`).

```bash
ros2 launch q1_crazyflie crazyflie.launch.py          # 드라이버 단독
ros2 launch q1_crazyflie hover.launch.py              # 단일 드론 hover
ros2 launch q1_crazyflie uwb_flight.launch.py         # UWB extpos 비행
ros2 launch q1_crazyflie tag_extpos.launch.py         # 태그 기반 외부위치
ros2 launch q1_crazyflie drone_follow_me.launch.py    # follow-me
ros2 launch q1_crazyflie swarm.launch.py              # 군집 비행
ros2 launch q1_crazyflie swarm_hover_demo.launch.py   # 4기 동기 hover 데모
ros2 launch q1_crazyflie scan.launch.py               # 라디오 스캔
```

명령 토픽(고수준 위치 제어):

```bash
ros2 topic pub /cf1/cmd_pos geometry_msgs/msg/Point '{x: 1.0, y: 0.0, z: 1.0}'
ros2 topic pub /cf1/takeoff std_msgs/msg/Float32 '{data: 1.0}'
ros2 topic pub /cf1/land std_msgs/msg/Empty '{}'
```

드론 ↔ UWB 태그 페어링: cf1=GR2F99, cf2=GR008C, cf3=GR33A7, cf4=GR2572.

---

## 7. 실행법 — 실기 TurtleBot3 (q1_turtlebot)

```bash
ros2 launch q1_turtlebot bringup.launch.py          # 로봇 브링업
ros2 launch q1_turtlebot follow_me.launch.py        # UWB 사람 추종
ros2 launch q1_turtlebot goto.launch.py             # UWB 좌표 goto
ros2 launch q1_turtlebot geofence.launch.py         # 안전영역
ros2 launch q1_turtlebot odom_uwb_compare.launch.py # odom vs UWB 비교
```

---

## 8. 실행법 — 게이트웨이 (q1_gateway)

UWB 시리얼 리더 / MQTT 브리지 / RViz 클릭→이동.

```bash
ros2 launch q1_gateway q1_gateway.launch.py     # 게이트웨이 일괄
ros2 launch q1_gateway serial_tag.launch.py     # 시리얼 태그 리더
ros2 launch q1_gateway click_to_go.launch.py    # RViz 클릭 → cmd_pos 브리지

# 개별 노드
ros2 run q1_gateway serial_listener --ros-args -p serial_port:=/dev/ttyUSB0
ros2 run q1_gateway mqtt_bridge        # paho-mqtt 필요
```

> 시리얼 권한: `sudo usermod -aG dialout $USER` 후 재로그인.

---

## 9. 실행법 — Isaac Sim 4.5 + 강화학습 (q1_isaac_sim)

### 9.1 Isaac Sim / Isaac Lab 설치 (별도 conda 환경)

```bash
# Miniforge3 설치 후
mamba create -n isaaclab python=3.10 && conda activate isaaclab
pip install 'isaacsim[all,extscache]==4.5.0'
git clone https://github.com/isaac-sim/IsaacLab ~/IsaacLab
cd ~/IsaacLab && ./isaaclab.sh -i
```

> ⚠️ conda `isaaclab` 활성화 시 `PYTHONPATH`가 unset 되므로 **ROS2와 같은 셸에 섞지 말 것**.
> Isaac 실행은 항상 `run_isaac_with_ros2.sh` 래퍼를 경유한다(RMW/FastDDS/PYTHONPATH 정렬).

### 9.2 패키지 빌드 (ROS2 셸)

```bash
cd ~/ros2_ws
colcon build --packages-select q1_isaac_sim --symlink-install
source install/setup.bash
pip3 install --user onnxruntime numpy    # 추론 노드용 (ROS2 측 파이썬)
```

### 9.3 USD 자산 (재)생성 + 검증

```bash
# 독립 usd-core 휠로 저작 (시뮬 기동 불필요)
pip3 install --target=/tmp/usdlib usd-core
cd ~/ros2_ws/src/UWB_ROS/q1_isaac_sim
PYTHONPATH=/tmp/usdlib python3 scripts/build_usd_assets.py
PYTHONPATH=/tmp/usdlib python3 scripts/validate_usd_assets.py
```

### 9.4 씬 로드 (검증)

```bash
W=~/ros2_ws/src/UWB_ROS/q1_isaac_sim/scripts/run_isaac_with_ros2.sh
$W -m q1_isaac_sim.demos.load_scene --headless --duration 15           # 헤드리스 물리
$W -m q1_isaac_sim.demos.load_scene --gui --screenshot /tmp/scene.png  # GUI + 캡처
```

### 9.5 강화학습 (hover / follow / swarm)

> ⚠️ 장기 학습은 **반드시 `setsid`로 분리**한다. 일반 백그라운드(`nohup &`)는
> PhysX 초기화(~12 s) 직후 조용히 종료된다. 포그라운드는 셸 타임아웃 제한이 있다.

```bash
W=~/ros2_ws/src/UWB_ROS/q1_isaac_sim/scripts/run_isaac_with_ros2.sh
# hover (예: 1024 env, 300 iter)
setsid bash -c "$W -m q1_isaac_sim.rl.train --task GrowSpace-CF-Hover-v0 \
  --headless --num_envs 1024 --max_iterations 300 > /tmp/train.log 2>&1" < /dev/null &
# follow / swarm
$W -m q1_isaac_sim.rl.train --task GrowSpace-CF-Follow-v0 --headless --num_envs 1024 --max_iterations 400
$W -m q1_isaac_sim.rl.train --task GrowSpace-CF-Swarm-v0  --headless --num_envs 256  --max_iterations 500
```

로그/체크포인트: `~/IsaacLab/logs/rsl_rl/{gs_cf_hover,gs_cf_follow,gs_cf_swarm}/<timestamp>/`.

### 9.6 재생 + ONNX export

```bash
W=~/ros2_ws/src/UWB_ROS/q1_isaac_sim/scripts/run_isaac_with_ros2.sh
$W -m q1_isaac_sim.rl.play --task GrowSpace-CF-Hover-v0 --headless --num_envs 16
# → <run>/exported/policy.onnx (입력 obs[12] → 출력 actions[4]), policy.pt
```

### 9.7 ONNX 추론 노드 (ROS2 셸)

```bash
ros2 run q1_isaac_sim rl_inference \
  --ros-args -p onnx_path:=/abs/path/policy.onnx -p prefix:=cf1
# 입력: /cf1/odom (Odometry) + /cf1/rl_goal (Point)
# 출력: /cf1/rl_action (Float32MultiArray = [thrust_norm, mx, my, mz])
```

> 주의: 정책은 **저수준** 추력+모멘트 출력이라 고수준 `/cf*/cmd_pos`에 직접 못 꽂는다.
> 실배포는 cflib 저수준 commander(attitude-rate+thrust) + Phase 3 sys-ID 필요.

### 9.8 Phase 3 System Identification

```bash
# 프레임워크 검증(하드웨어 없이)
python3 -m q1_isaac_sim.sysid.fit_params --selftest
# 실기 로그 수집(Crazyradio 필요) → fit → DR 범위 제안
python3 -m q1_isaac_sim.sysid.collect_log --uri radio://0/80/2M/E7E7E7E7E7 --out flight.csv --duration 30
python3 -m q1_isaac_sim.sysid.fit_params --log flight.csv
```

---

## 10. 자주 겪는 문제 (트러블슈팅)

| 증상 | 원인 / 해결 |
|---|---|
| `ros2 run` 패키지 못 찾음 | `source install/setup.bash` 누락, 또는 메시지 패키지 먼저 빌드 안 함 |
| 시리얼 권한 거부 | `sudo usermod -aG dialout $USER` 후 재로그인 |
| Isaac 학습이 백그라운드에서 즉시 종료 | `setsid`로 새 세션 분리 필요(nofile SIGHUP만으로 부족) |
| `KeyError: 'class_name'` (학습) | rsl-rl 3.x 스키마 — train/play가 `handle_deprecated_rsl_rl_cfg` 호출(이미 반영) |
| Isaac ROS2 토픽이 안 보임 | RMW/FastDDS/PYTHONPATH 정렬 + 매 step `app.update()` (래퍼/ros2_env가 처리) |
| `pkill -f` 가 자기 자신 종료(exit 144) | 패턴이 자기 명령줄과 매치됨 — `ps`+PID로 종료 |
| Gazebo 모델 안 뜸 | `ros-humble-ros-gz` 및 gz-harmonic 설치 확인, `GZ_SIM_RESOURCE_PATH` |

---

## 11. 참고

- 전체 개발 보고서(Phase 0~3, 학습 지표, 변경 내역): `docs/UWB_ROS_Report.pdf`
- Isaac 강화학습 코드: `q1_isaac_sim/q1_isaac_sim/rl/`
- sys-ID 워크플로 상세: `q1_isaac_sim/q1_isaac_sim/sysid/README.md`

_본 가이드는 저장소의 `package.xml`/`setup.py`/launch 실측을 기반으로 작성됨._
