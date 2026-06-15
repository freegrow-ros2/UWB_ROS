# Q1 Mission Control GUI (`q1_gui`)

UWB 드론/군집 스택을 위한 cfclient 풍 통합 운용 GUI입니다. 모드 선택·수동 조종·실시간
기체 정보·설정 편집·앵커 편집·실기 연결·환경(실기/Gazebo/Isaac) 실행을 한 창에서
수행하고, 3D 뷰는 GUI가 관리하는 RViz로 봅니다.

## 빌드

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select q1_gateway_msgs q1_crazyflie q1_uwb_sim q1_gui --symlink-install
```

## 실행

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch q1_gui mission_control.launch.py
```

런치 인자:

| 인자 | 기본값 | 설명 |
|---|---|---|
| `cf_names` | `['cf1','cf2','cf3','cf4']` | 제어 대상 드론 네임스페이스 |
| `publish_world_odom_tf` | `true` | `world→odom` identity static TF (단일 뷰 정렬용) |
| `click_bridge` | `false` | RViz 클릭-투-고 브리지 동시 실행 |

RViz는 런치가 아니라 **GUI가 직접 관리**합니다(환경별 자동 표시/숨김).

## 더블클릭 아이콘 실행

GUI를 한 번 띄운 뒤 **환경 탭 → "🖥 데스크톱 아이콘 설치"** 클릭. 이후 앱 메뉴에서
"Q1 Mission Control" 검색 또는 바탕화면 아이콘으로 실행합니다. 터미널만으로 설치하려면:

```bash
bash $(ros2 pkg prefix q1_gui)/share/q1_gui/scripts/install_launcher.sh
```

## 탭 구성

### 환경
실기 / Gazebo / Isaac Sim 중 선택해 **환경 시작/중지**. 실기는 `crazyflie.launch.py`를
`auto_connect:=false`로 띄워 연결 탭의 연결 버튼을 기다립니다. Gazebo는
`drone_gazebo_world.launch.py`, Isaac은 `run_isaac_with_ros2.sh`(conda `isaaclab` 필요).
**RViz 열기/닫기** 토글과 "시뮬에서 RViz 자동 숨김" 옵션 제공(시뮬은 자체 3D 뷰 보유).

### 연결 (실기)
드론별 **채널 / 데이터레이트 / 주소(hex)** 표 → `radio://0/<채널>/<레이트>/<주소>` URI 구성.
- **현재값 불러오기**: 드라이버의 `uris` 파라미터 읽기
- **라디오 설정 적용**: `uris` 쓰기 (연결 해제 상태에서만 허용)
- **🔌 연결 / 연결 해제**: `/crazyflie_driver/connect`·`/disconnect` (std_srvs/Trigger)
- 상태 열에 `● 준비 / ○ 미연결` 표시

### 모드
호버 / 팔로우 / 군집 선택. 모드별 세부 파라미터(팔로우: 거리·고도·태그ID / 군집:
move_distance·settle·cycles·auto_land)를 `-p` 오버라이드로 전달. 드라이버는 외부(환경 탭)
실행, 모드 컨트롤러 노드만 `ros2 run`으로 실행/중지.

### 테스트/상태
- 드론별 상태 테이블 + **기체 정보 패널**(자이로/배터리/라디오/자세/가속도/위치/속도)
- 이륙·착륙, Jog 패드(`cmd_rel`), 절대 goto(`cmd_pos`)
- **키보드 조종**: `W/S`=±X, `A/D`=±Y, `R/F`=±Z, `T`=이륙, `Space`=착륙, `Esc`=비상정지
- 큰 빨강 **비상정지**(`/emergency_stop`)

### 설정
`crazyflie_params(_swarm)` / `drone_follow_me_params` yaml 편집.
- **저장(yaml)**: 주석 보존 라인 편집(설치본 share, symlink-install이면 소스도 갱신)
- **런타임 적용**: 실행 중 노드에 `SetParameters`로 즉시 반영(구조적 항목 제외)

### 앵커
앵커 좌표(center-origin) 편집 → **발행**(`q1/anchors` + `/q1/anchors/markers`)으로
RViz에 앵커·비행 박스 표시. 저장/불러오기/라이브 채우기 지원.

### 터틀봇
좌표를 선택하면 그 좌표로 이동(`q1_turtlebot/goto_node`).
- **GoTo 노드**: 시리얼 포트 지정 후 실행/중지(`goto.launch.py`). 외부에서 이미 띄웠다면 생략.
- **목표 좌표 이동**: X/Y 입력 → **이동**(`/goal_pos` 발행) / **정지**(현재 위치를 목표로 발행).
- **RViz 클릭으로 좌표 선택**: 토글하면 click_bridge가 떠서 RViz "Publish Point"로 바닥을
  클릭한 좌표가 `/goal_pos`로 전달됨.
- 위치(`/odom`)·상태(`/goto/status`) 실시간 표시.

## 알림
상단 토스트 배너 + 비프음으로 환경 시작/중지, 연결/해제, 드론 ready 전이, 비상정지를 알립니다.

## 드라이버 기체 정보 토픽 (실기)
`crazyflie_driver`가 발행:
- `/cfN/imu` (sensor_msgs/Imu) — 자이로/가속도/자세
- `/cfN/battery_state` (sensor_msgs/BatteryState) — 전압·%·충전상태
- `/cfN/radio` (std_msgs/Float32MultiArray `[링크품질%, RSSI]`)

> 펌웨어 로그 변수명(`gyro.*`, `acc.*`, `pm.state`, `radio.rssi`)·`link_quality_updated`
> 콜백은 실기에서 검증 필요. 변수명이 다르면 해당 로그 블록만 경고 후 계속 동작.
