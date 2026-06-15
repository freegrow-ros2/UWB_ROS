"""
Crazyflie 2.1 + Flow deck 하드웨어 드라이버 노드.

Crazyradio PA로 실제 Crazyflie를 제어합니다.
펌웨어 EKF가 Flow deck(optical flow + ToF height)을 융합해
온보드 위치 추정을 수행하고, 본 노드는 high-level commander로
이착륙/이동을 제어합니다.

비행 제어 방식:
  - 펌웨어 EKF (estimator=Kalman) + Flow deck v2
  - high_level_commander.takeoff/land/go_to
  - 외부 위치 주입(UWB 등): /cfN/external_position (PointStamped) 구독 →
    cf.extpos.send_extpos()로 EKF에 forward (드리프트 보정용)

토픽 인터페이스:
  Sub:
    /cfN/cmd_pos             (geometry_msgs/Point)         절대 좌표 이동
    /cfN/cmd_rel             (geometry_msgs/Point)         현재 위치 기준 상대 이동 [m]
    /cfN/takeoff             (std_msgs/Float32)            이륙 고도 [m]
    /cfN/land                (std_msgs/Empty)              착륙
    /cfN/external_position   (geometry_msgs/PointStamped)  EKF 외부 위치
    /emergency_stop          (std_msgs/Empty)              비상 정지
  Pub:
    /cfN/odom                (nav_msgs/Odometry)           EKF 추정값
    /cfN/battery             (std_msgs/Float32)            배터리 전압
  TF:
    odom -> cfN/base_link
"""

import math
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PointStamped, TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.qos import QoSProfile, QoSDurabilityPolicy
from sensor_msgs.msg import BatteryState, Imu
from std_msgs.msg import Bool, Empty, Float32, Float32MultiArray
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

GRAVITY = 9.80665  # m/s² — Crazyflie acc 로그는 g 단위 → m/s² 변환용

# 늦게 구독해도 마지막 ready 상태를 받도록 latched QoS
LATCHED_QOS = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

LANDED = 0
TAKING_OFF = 1
HOVERING = 2
MOVING = 3
LANDING = 4

STATE_NAMES = {
    LANDED: 'LANDED',
    TAKING_OFF: 'TAKING_OFF',
    HOVERING: 'HOVERING',
    MOVING: 'MOVING',
    LANDING: 'LANDING',
}


class DroneHandle:
    """단일 Crazyflie 연결 + Flow deck 기반 비행 제어."""

    def __init__(self, index: int, uri: str, name: str, node: 'CrazyflieDriverNode'):
        self.index = index
        self.uri = uri
        self.node = node
        self.prefix = name

        self.state = LANDED
        self.position = np.zeros(3)        # EKF 추정 (m)
        self.velocity = np.zeros(3)        # EKF 추정 (m/s)
        self.yaw = 0.0                     # rad
        self.attitude = np.zeros(3)        # roll, pitch, yaw (rad)
        self.gyro = np.zeros(3)            # 자이로 각속도 (rad/s)
        self.accel = np.zeros(3)           # 가속도 (m/s²)
        self.battery_voltage = 0.0
        self.charge_state = 0              # pm.state (0=방전,1=충전,2=완충,3=저전압,4=차단)
        self.link_quality = 0.0            # 라디오 링크 품질 (0~100 %)
        self.rssi = 0.0                    # 라디오 RSSI (dBm 근사)
        self.flow_deck_present = False
        self.connected = False
        self.ready = False

        self.cf = Crazyflie(rw_cache=f'./cf_cache/{self.prefix}')
        self.scf: SyncCrazyflie | None = None

        # ROS2 인터페이스
        self.odom_pub = node.create_publisher(Odometry, f'/{self.prefix}/odom', 10)
        self.battery_pub = node.create_publisher(Float32, f'/{self.prefix}/battery', 10)
        # 기체 정보(cfclient 풍): IMU(자이로/가속도/자세), 배터리 상세, 라디오.
        self.imu_pub = node.create_publisher(Imu, f'/{self.prefix}/imu', 10)
        self.battery_state_pub = node.create_publisher(
            BatteryState, f'/{self.prefix}/battery_state', 10)
        # radio: [link_quality(%), rssi]
        self.radio_pub = node.create_publisher(
            Float32MultiArray, f'/{self.prefix}/radio', 10)
        # 비행 준비(연결+무장) 완료 신호. latched라 늦게 구독해도 받음.
        self.ready_pub = node.create_publisher(Bool, f'/{self.prefix}/ready', LATCHED_QOS)

        node.create_subscription(
            Point, f'/{self.prefix}/cmd_pos', self._cmd_pos_cb, 10)
        node.create_subscription(
            Point, f'/{self.prefix}/cmd_rel', self._cmd_rel_cb, 10)
        node.create_subscription(
            Float32, f'/{self.prefix}/takeoff', self._takeoff_cb, 10)
        node.create_subscription(
            Empty, f'/{self.prefix}/land', self._land_cb, 10)
        node.create_subscription(
            PointStamped, f'/{self.prefix}/external_position',
            self._extpos_cb, 10)

    # ------------------------------------------------------------------
    # 연결 / 초기화
    # ------------------------------------------------------------------

    def connect(self):
        self.node.get_logger().info(f'[{self.prefix}] 연결 시도: {self.uri}')
        try:
            self.scf = SyncCrazyflie(self.uri, cf=self.cf)
            self.scf.open_link()
            self.connected = True
            self.node.get_logger().info(f'[{self.prefix}] 연결 성공')

            # 라디오 링크 품질(0~100%) 콜백. 신/구 cflib API 모두 대응.
            try:
                self.cf.link_statistics.link_quality_updated.add_callback(
                    self._on_link_quality)
            except Exception:
                try:
                    self.cf.link_quality_updated.add_callback(self._on_link_quality)
                except Exception:
                    pass

            # 초기화는 로그 데이터를 많이 주고받아(특히 Kalman 수렴) 라디오
            # 대역폭을 점유한다. 동글 1개를 여러 대가 공유하는 군집에서 이를
            # 병렬로 돌리면 대역폭 경쟁 + 로그 패킷 혼선(no LogEntry to handle)
            # 으로 수렴이 실패한다. 따라서 연결(open_link)은 병렬로 두되,
            # 초기화 블록은 락으로 한 대씩 직렬화해 라디오를 독점하게 한다.
            with self.node.init_lock:
                self.node.get_logger().info(f'[{self.prefix}] 초기화 시작')
                self._check_decks()
                self._configure_firmware()
                self._reset_estimator()
                self._start_logging()

            # 무장은 여기서 하지 않는다. 군집에서는 다른 기체 초기화를 기다리는
            # 동안(수십 초) 무장 상태가 idle로 유지되다 펌웨어가 자동 disarm 하고,
            # 그 래치가 남아 이륙 직전 재무장만으로는 안 풀리는 경우가 있다.
            # → 무장은 이륙 직전(_takeoff_cb)에만 수행한다.
            self.ready = True
            self.ready_pub.publish(Bool(data=True))
            self.node.get_logger().info(
                f'[{self.prefix}] 비행 준비 완료 (배터리: {self.battery_voltage:.2f}V)')
        except Exception as e:
            self.node.get_logger().error(f'[{self.prefix}] 연결 실패: {e}')
            self.connected = False

    def _check_decks(self):
        """Flow deck v2 장착 여부를 확인합니다."""
        try:
            flow2 = int(self.cf.param.get_value('deck.bcFlow2'))
            self.flow_deck_present = (flow2 == 1)
        except Exception:
            self.flow_deck_present = False

        if self.flow_deck_present:
            self.node.get_logger().info(f'[{self.prefix}] Flow deck v2 감지됨')
        else:
            self.node.get_logger().error(
                f'[{self.prefix}] Flow deck v2가 감지되지 않았습니다! '
                '비행 시 위치 추정이 불가능합니다.')
            if self.node.require_flow_deck:
                raise RuntimeError('Flow deck required but not detected')

    def _configure_firmware(self):
        """EKF + 컨트롤러 + high-level commander를 활성화합니다."""
        params = {
            'stabilizer.estimator': '2',     # Kalman EKF
            'stabilizer.controller': '1',    # PID (Flow deck에는 PID가 안정적)
            'commander.enHighLevel': '1',    # high_level_commander 활성화
        }
        for k, v in params.items():
            try:
                self.cf.param.set_value(k, v)
            except Exception as e:
                self.node.get_logger().warn(
                    f'[{self.prefix}] 파라미터 {k}={v} 설정 실패: {e}')
        time.sleep(0.1)

    def _reset_estimator(self):
        """Kalman 필터를 리셋하고 분산이 수렴할 때까지 대기합니다."""
        self.node.get_logger().info(f'[{self.prefix}] Kalman 리셋 + 수렴 대기...')
        self.cf.param.set_value('kalman.resetEstimation', '1')
        time.sleep(0.1)
        self.cf.param.set_value('kalman.resetEstimation', '0')

        var_log = LogConfig(name='KalmanVar', period_in_ms=100)
        var_log.add_variable('kalman.varPX', 'float')
        var_log.add_variable('kalman.varPY', 'float')
        var_log.add_variable('kalman.varPZ', 'float')

        history = {'x': [1000.0] * 10, 'y': [1000.0] * 10, 'z': [1000.0] * 10}
        threshold = 0.001
        converged = threading.Event()

        def on_var(timestamp, data, logconf):
            history['x'].append(data['kalman.varPX']); history['x'].pop(0)
            history['y'].append(data['kalman.varPY']); history['y'].pop(0)
            history['z'].append(data['kalman.varPZ']); history['z'].pop(0)
            if (max(history['x']) - min(history['x']) < threshold and
                max(history['y']) - min(history['y']) < threshold and
                max(history['z']) - min(history['z']) < threshold):
                converged.set()

        self.cf.log.add_config(var_log)
        var_log.data_received_cb.add_callback(on_var)
        var_log.start()

        # 수렴 대기. Flow deck 없으면 영원히 안 잡히므로 타임아웃 둠.
        # 라디오 1개를 여러 대가 나눠 쓰면 로그가 느려져 샘플 모으는 데
        # 오래 걸리므로, 군집에선 이 값을 넉넉히(파라미터) 둔다.
        ok = converged.wait(timeout=self.node.kalman_convergence_timeout)
        var_log.stop()

        if ok:
            self.node.get_logger().info(f'[{self.prefix}] Kalman 수렴 완료')
        else:
            self.node.get_logger().warn(
                f'[{self.prefix}] Kalman 수렴 타임아웃 (Flow deck/지면 텍스처 확인)')

    def _start_logging(self):
        """EKF 추정값 + 배터리 + IMU 로깅. _add_log 로 재연결/변수부재에 견고."""
        # State(50Hz) — 위치/속도. odom 의 핵심.
        self._add_log('State', 20, [
            ('stateEstimate.x', 'float'), ('stateEstimate.y', 'float'),
            ('stateEstimate.z', 'float'), ('stateEstimate.vx', 'float'),
            ('stateEstimate.vy', 'float'), ('stateEstimate.vz', 'float'),
        ], self._on_state, critical=True)

        # Aux(5Hz) — 자세 yaw + 배터리 전압. **핵심 경로**(yaw·저전압 자동착륙)이므로
        # 모든 펌웨어에 존재하는 변수만 둬서 절대 깨지지 않게 한다.
        self._add_log('Aux', 200, [
            ('stateEstimate.yaw', 'float'), ('pm.vbat', 'float'),
        ], self._on_aux, critical=True)

        # IMU(20Hz, 선택) — 자이로(deg/s) + 가속도(g). 한 패킷 6 float = 24B.
        self._add_log('Imu', 50, [
            ('gyro.x', 'float'), ('gyro.y', 'float'), ('gyro.z', 'float'),
            ('acc.x', 'float'), ('acc.y', 'float'), ('acc.z', 'float'),
        ], self._on_imu)

        # Extra(5Hz, 선택) — 자세 roll/pitch + 충전상태 + RSSI. 펌웨어에 따라
        # 일부 변수(pm.state/radio.rssi)가 없을 수 있어 실패해도 위 핵심 로그는 무사.
        self._add_log('Extra', 200, [
            ('stabilizer.roll', 'float'), ('stabilizer.pitch', 'float'),
            ('pm.state', 'uint8_t'), ('radio.rssi', 'uint8_t'),
        ], self._on_extra)

    def _add_log(self, name, period_ms, variables, callback, critical=False):
        """LogConfig 생성·등록·시작을 한 번에. 실패해도(재연결 시 중복/변수 부재)
        예외를 삼켜 connect 스레드가 죽지 않게 한다. critical=True 면 error 로깅."""
        cfg = LogConfig(name=name, period_in_ms=period_ms)
        for var, vtype in variables:
            cfg.add_variable(var, vtype)
        try:
            self.cf.log.add_config(cfg)
            cfg.data_received_cb.add_callback(callback)
            cfg.start()
        except Exception as e:
            log = self.node.get_logger()
            (log.error if critical else log.warn)(
                f'[{self.prefix}] {name} 로그 실패: {e}')

    def _on_state(self, timestamp, data, logconf):
        self.position[0] = data['stateEstimate.x']
        self.position[1] = data['stateEstimate.y']
        self.position[2] = data['stateEstimate.z']
        self.velocity[0] = data['stateEstimate.vx']
        self.velocity[1] = data['stateEstimate.vy']
        self.velocity[2] = data['stateEstimate.vz']

    def _on_imu(self, timestamp, data, logconf):
        # deg/s → rad/s, g → m/s²
        self.gyro[0] = math.radians(data['gyro.x'])
        self.gyro[1] = math.radians(data['gyro.y'])
        self.gyro[2] = math.radians(data['gyro.z'])
        self.accel[0] = data['acc.x'] * GRAVITY
        self.accel[1] = data['acc.y'] * GRAVITY
        self.accel[2] = data['acc.z'] * GRAVITY

    def _on_extra(self, timestamp, data, logconf):
        self.attitude[0] = math.radians(data['stabilizer.roll'])
        self.attitude[1] = math.radians(data['stabilizer.pitch'])
        self.charge_state = int(data.get('pm.state', 0))
        # radio.rssi 는 양수 코드(예: 40~100) → -dBm 근사로 부호 반전 표기
        self.rssi = -float(data.get('radio.rssi', 0))

    def _on_link_quality(self, percentage):
        try:
            self.link_quality = float(percentage)
        except (TypeError, ValueError):
            pass

    def _on_aux(self, timestamp, data, logconf):
        self.attitude[2] = math.radians(data['stateEstimate.yaw'])
        self.yaw = self.attitude[2]
        self.battery_voltage = data['pm.vbat']
        if (self.battery_voltage > 0.1 and
                self.battery_voltage < self.node.low_battery_voltage and
                self.state in (HOVERING, MOVING, TAKING_OFF)):
            self.node.get_logger().warn(
                f'[{self.prefix}] 저전압 ({self.battery_voltage:.2f}V) → 자동 착륙')
            self._do_land_async()

    # ------------------------------------------------------------------
    # 종료
    # ------------------------------------------------------------------

    def disconnect(self):
        if self.connected:
            try:
                if self.state in (HOVERING, MOVING, TAKING_OFF):
                    self.cf.high_level_commander.land(0.0, 2.0)
                    time.sleep(2.0)
                self.cf.high_level_commander.stop()
                self.cf.commander.send_stop_setpoint()
            except Exception:
                pass
            try:
                self.scf.close_link()
            except Exception:
                pass
        self.connected = False
        self.ready = False
        self.state = LANDED
        # 연결 해제를 GUI 가 즉시 반영하도록 ready=false 게시(latched)
        try:
            self.ready_pub.publish(Bool(data=False))
        except Exception:
            pass

    # ------------------------------------------------------------------
    # ROS2 콜백
    # ------------------------------------------------------------------

    def _takeoff_cb(self, msg: Float32):
        if not self.ready:
            self.node.get_logger().warn(f'[{self.prefix}] 준비 안됨')
            return
        if self.state != LANDED:
            self.node.get_logger().warn(
                f'[{self.prefix}] 이미 비행 중 (state={STATE_NAMES[self.state]})')
            return

        height = float(msg.data) if msg.data > 0.0 else self.node.default_takeoff_height
        height = min(max(height, 0.1), self.node.boundary_z_max)
        duration = max(2.0, height / max(self.node.max_velocity_z, 0.1))

        self.node.get_logger().info(
            f'[{self.prefix}] 이륙 → {height:.2f}m (소요 {duration:.1f}s)')
        self.state = TAKING_OFF
        try:
            # 무장은 이륙 직전 한 번만 한다(init에서는 무장 안 함). idle 무장
            # 구간이 없어 자동 disarm 래치 문제를 피한다. 무장이 펌웨어에
            # 반영될 여유를 준 뒤 takeoff.
            self.cf.platform.send_arming_request(True)
            time.sleep(0.4)
            self.cf.high_level_commander.takeoff(height, duration)
            threading.Timer(duration, self._mark_hovering).start()
        except Exception as e:
            self.node.get_logger().error(f'[{self.prefix}] 이륙 실패: {e}')
            self.state = LANDED

    def _mark_hovering(self):
        if self.state == TAKING_OFF:
            self.state = HOVERING
            self.node.get_logger().info(f'[{self.prefix}] HOVERING')

    def _land_cb(self, msg: Empty):
        if self.state in (LANDED, LANDING):
            return
        self._do_land_async()

    def _do_land_async(self):
        if self.state == LANDING:
            return
        self.state = LANDING
        height = 0.0
        duration = max(2.0, self.position[2] / max(self.node.max_velocity_z, 0.1))
        self.node.get_logger().info(f'[{self.prefix}] 착륙 (소요 {duration:.1f}s)')
        try:
            self.cf.high_level_commander.land(height, duration)
            threading.Timer(duration + 0.5, self._mark_landed).start()
        except Exception as e:
            self.node.get_logger().error(f'[{self.prefix}] 착륙 실패: {e}')
            self.state = LANDED

    def _mark_landed(self):
        try:
            self.cf.high_level_commander.stop()
        except Exception:
            pass
        self.state = LANDED
        self.node.get_logger().info(f'[{self.prefix}] LANDED')

    def _cmd_pos_cb(self, msg: Point):
        if self.state not in (HOVERING, MOVING):
            self.node.get_logger().warn(
                f'[{self.prefix}] cmd_pos 무시 (state={STATE_NAMES[self.state]})')
            return

        # 안전 경계 — UWB 월드 절대 좌표 [min, max]
        x = float(np.clip(msg.x, self.node.boundary_x[0], self.node.boundary_x[1]))
        y = float(np.clip(msg.y, self.node.boundary_y[0], self.node.boundary_y[1]))
        z = float(np.clip(msg.z, 0.1, self.node.boundary_z_max))

        # 이동 시간: 수평/수직 거리 중 큰 쪽 기준
        dx = x - self.position[0]
        dy = y - self.position[1]
        dz = z - self.position[2]
        horiz = math.hypot(dx, dy)
        t_xy = horiz / max(self.node.max_velocity_xy, 0.05)
        t_z = abs(dz) / max(self.node.max_velocity_z, 0.05)
        duration = max(0.5, t_xy, t_z)

        self.state = MOVING
        try:
            self.cf.high_level_commander.go_to(x, y, z, 0.0, duration, relative=False)
            threading.Timer(duration, self._mark_hover_after_move).start()
        except Exception as e:
            self.node.get_logger().error(f'[{self.prefix}] go_to 실패: {e}')
            self.state = HOVERING

    def _mark_hover_after_move(self):
        if self.state == MOVING:
            self.state = HOVERING

    def _cmd_rel_cb(self, msg: Point):
        """현재 위치 기준 상대 이동 (UWB 없이 전진/후진 등 군집 이동용).

        cmd_pos와 달리 절대 좌표가 아니라 dx/dy/dz 변위를 받아
        go_to(relative=True)로 처리한다. 절대 boundary 클립은 적용하지
        않으므로(로컬 좌표 기준), z는 현재 고도 + dz가 최대 고도를 넘지
        않게만 제한한다.
        """
        if self.state not in (HOVERING, MOVING):
            self.node.get_logger().warn(
                f'[{self.prefix}] cmd_rel 무시 (state={STATE_NAMES[self.state]})')
            return

        dx = float(msg.x)
        dy = float(msg.y)
        # 목표 고도가 [0.1, boundary_z_max] 안에 들도록 dz를 보정
        target_z = self.position[2] + float(msg.z)
        target_z = min(max(target_z, 0.1), self.node.boundary_z_max)
        dz = target_z - self.position[2]

        horiz = math.hypot(dx, dy)
        t_xy = horiz / max(self.node.max_velocity_xy, 0.05)
        t_z = abs(dz) / max(self.node.max_velocity_z, 0.05)
        duration = max(0.5, t_xy, t_z)

        self.state = MOVING
        try:
            self.cf.high_level_commander.go_to(dx, dy, dz, 0.0, duration, relative=True)
            threading.Timer(duration, self._mark_hover_after_move).start()
        except Exception as e:
            self.node.get_logger().error(f'[{self.prefix}] cmd_rel go_to 실패: {e}')
            self.state = HOVERING

    def _extpos_cb(self, msg: PointStamped):
        """외부 위치(예: UWB)를 EKF에 주입합니다."""
        if not self.connected or not self.node.enable_extpos:
            return
        try:
            self.cf.extpos.send_extpos(
                float(msg.point.x), float(msg.point.y), float(msg.point.z))
        except Exception as e:
            self._extpos_err_count = getattr(self, '_extpos_err_count', 0) + 1
            if self._extpos_err_count % 50 == 1:
                self.node.get_logger().warn(
                    f'[{self.prefix}] extpos 전송 실패: {e}')

    # ------------------------------------------------------------------
    # 퍼블리시
    # ------------------------------------------------------------------

    def publish_odom(self, tf_broadcaster: TransformBroadcaster):
        now = self.node.get_clock().now().to_msg()

        # quaternion (yaw만)
        cy = math.cos(self.yaw * 0.5)
        sy = math.sin(self.yaw * 0.5)

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = f'{self.prefix}/base_link'
        odom.pose.pose.position.x = float(self.position[0])
        odom.pose.pose.position.y = float(self.position[1])
        odom.pose.pose.position.z = float(self.position[2])
        odom.pose.pose.orientation.z = sy
        odom.pose.pose.orientation.w = cy
        odom.twist.twist.linear.x = float(self.velocity[0])
        odom.twist.twist.linear.y = float(self.velocity[1])
        odom.twist.twist.linear.z = float(self.velocity[2])
        self.odom_pub.publish(odom)

        bat = Float32()
        bat.data = float(self.battery_voltage)
        self.battery_pub.publish(bat)

        self._publish_telemetry(now)

        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'odom'
        t.child_frame_id = f'{self.prefix}/base_link'
        t.transform.translation.x = float(self.position[0])
        t.transform.translation.y = float(self.position[1])
        t.transform.translation.z = float(self.position[2])
        t.transform.rotation.z = sy
        t.transform.rotation.w = cy
        tf_broadcaster.sendTransform(t)

    # pm.state(uint8) → BatteryState.power_supply_status
    _CHARGE_MAP = {
        0: BatteryState.POWER_SUPPLY_STATUS_DISCHARGING,   # battery
        1: BatteryState.POWER_SUPPLY_STATUS_CHARGING,      # charging
        2: BatteryState.POWER_SUPPLY_STATUS_FULL,          # charged
        3: BatteryState.POWER_SUPPLY_STATUS_DISCHARGING,   # low power
        4: BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING,  # shutdown
    }

    def _publish_telemetry(self, now):
        # IMU — 자이로/가속도 + 자세 quaternion(roll,pitch,yaw)
        r, p, y = self.attitude
        cr, sr = math.cos(r * 0.5), math.sin(r * 0.5)
        cp, sp = math.cos(p * 0.5), math.sin(p * 0.5)
        cyq, syq = math.cos(y * 0.5), math.sin(y * 0.5)
        imu = Imu()
        imu.header.stamp = now
        imu.header.frame_id = f'{self.prefix}/base_link'
        imu.orientation.w = cr * cp * cyq + sr * sp * syq
        imu.orientation.x = sr * cp * cyq - cr * sp * syq
        imu.orientation.y = cr * sp * cyq + sr * cp * syq
        imu.orientation.z = cr * cp * syq - sr * sp * cyq
        imu.angular_velocity.x = float(self.gyro[0])
        imu.angular_velocity.y = float(self.gyro[1])
        imu.angular_velocity.z = float(self.gyro[2])
        imu.linear_acceleration.x = float(self.accel[0])
        imu.linear_acceleration.y = float(self.accel[1])
        imu.linear_acceleration.z = float(self.accel[2])
        self.imu_pub.publish(imu)

        # 배터리 상세 — 전압 + 충전상태 + % (3.0V=0%, 4.2V=100% 선형 근사)
        bs = BatteryState()
        bs.header.stamp = now
        bs.voltage = float(self.battery_voltage)
        bs.percentage = float(min(max((self.battery_voltage - 3.0) / 1.2, 0.0), 1.0))
        bs.power_supply_status = self._CHARGE_MAP.get(
            self.charge_state, BatteryState.POWER_SUPPLY_STATUS_UNKNOWN)
        bs.present = self.battery_voltage > 0.1
        self.battery_state_pub.publish(bs)

        # 라디오 — [링크품질%, rssi]
        self.radio_pub.publish(Float32MultiArray(
            data=[float(self.link_quality), float(self.rssi)]))


class CrazyflieDriverNode(Node):

    def __init__(self):
        super().__init__('crazyflie_driver')

        self.declare_parameter('uris', ['radio://0/80/2M/E7E7E7E701'])
        # cf_names: uris와 동일 길이의 ROS 네임스페이스 이름. 비우면 cf0..cfN-1 자동 부여.
        self.declare_parameter('cf_names', [''])
        self.declare_parameter('require_flow_deck', True)
        self.declare_parameter('default_takeoff_height', 0.4)
        self.declare_parameter('max_velocity_xy', 0.3)
        self.declare_parameter('max_velocity_z', 0.2)
        # 비행 가능 박스(UWB 월드 좌표계, m). [min, max] 2원소.
        # 앵커가 정의하는 방 크기(현 환경 X 0~6.44, Y 0~6.29) 안쪽에 0.3m 여유 두고 설정.
        self.declare_parameter('boundary_x', [0.3, 6.1])
        self.declare_parameter('boundary_y', [0.3, 6.0])
        self.declare_parameter('boundary_z_max', 1.5)
        self.declare_parameter('emergency_stop_enabled', True)
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('low_battery_voltage', 3.3)
        # Kalman 수렴 대기 한계 [s]. 라디오 1개를 여러 대가 공유하면 로그가
        # 느려져 단일기보다 오래 걸린다. 군집은 넉넉히(예: 15) 둘 것.
        self.declare_parameter('kalman_convergence_timeout', 15.0)
        # UWB 외부 위치를 EKF에 주입할지 여부.
        # false면 Flow deck만으로 호버 — 안정적, 단 절대 UWB 좌표 추적 불가.
        # true면 UWB 융합 — 절대 좌표 추적 가능, 단 UWB 노이즈로 발산 가능.
        self.declare_parameter('enable_extpos', False)
        # auto_connect=false면 기동 시 자동 연결하지 않고 connect 서비스를 기다린다.
        # GUI 연결 탭의 "연결" 버튼으로 연결을 트리거하기 위함.
        self.declare_parameter('auto_connect', True)

        uris = list(self.get_parameter('uris').get_parameter_value().string_array_value)
        cf_names_param = list(
            self.get_parameter('cf_names').get_parameter_value().string_array_value)
        cf_names_param = [n for n in cf_names_param if n.strip()]
        if cf_names_param:
            if len(cf_names_param) != len(uris):
                raise ValueError(
                    f'cf_names({len(cf_names_param)})와 uris({len(uris)}) 길이 불일치')
            cf_names = cf_names_param
        else:
            cf_names = [f'cf{i}' for i in range(len(uris))]
        self.require_flow_deck = self.get_parameter('require_flow_deck').value
        self.default_takeoff_height = self.get_parameter('default_takeoff_height').value
        self.max_velocity_xy = self.get_parameter('max_velocity_xy').value
        self.max_velocity_z = self.get_parameter('max_velocity_z').value
        bx = list(self.get_parameter('boundary_x').get_parameter_value().double_array_value)
        by = list(self.get_parameter('boundary_y').get_parameter_value().double_array_value)
        if len(bx) != 2 or len(by) != 2:
            raise ValueError(
                f'boundary_x/boundary_y는 [min, max] 2원소여야 함 (현재 bx={bx}, by={by})')
        if bx[0] >= bx[1] or by[0] >= by[1]:
            raise ValueError(
                f'boundary_x/boundary_y는 min<max이어야 함 (현재 bx={bx}, by={by})')
        self.boundary_x = bx
        self.boundary_y = by
        self.boundary_z_max = self.get_parameter('boundary_z_max').value
        control_rate = self.get_parameter('control_rate').value
        self.low_battery_voltage = self.get_parameter('low_battery_voltage').value
        self.enable_extpos = self.get_parameter('enable_extpos').value
        self.kalman_convergence_timeout = self.get_parameter(
            'kalman_convergence_timeout').value

        # 런타임 파라미터 변경 콜백 — GUI(Settings 탭) / ros2 param set 으로
        # 비행 중에도 속도·경계·고도 등을 즉시 반영한다. DroneHandle 은 매번
        # self.node.<attr> 를 live 로 읽으므로 attr 갱신만으로 충분하다.
        self.add_on_set_parameters_callback(self._on_set_params)

        self.get_logger().info('Crazyradio PA 드라이버 초기화...')
        cflib.crtp.init_drivers()

        # 라디오 집약 초기화(Kalman 수렴 등)를 드론 간 직렬화하는 락.
        # 동글 공유 시 동시 수렴이 대역폭 경쟁/로그 혼선을 일으키므로,
        # 한 번에 한 대만 초기화하도록 보호한다.
        self.init_lock = threading.Lock()

        self.tf_broadcaster = TransformBroadcaster(self)

        self.drones: list[DroneHandle] = []
        for i, (uri, name) in enumerate(zip(uris, cf_names)):
            self.drones.append(DroneHandle(i, uri, name, self))
        self.get_logger().info(
            f'{len(self.drones)}대 드론 설정 완료: '
            + ', '.join(f'{d.prefix}={d.uri}' for d in self.drones))

        if self.get_parameter('emergency_stop_enabled').value:
            self.create_subscription(
                Empty, '/emergency_stop', self._emergency_stop_cb, 1)

        self.create_timer(1.0 / control_rate, self._publish_loop)

        # 연결/해제 서비스 (GUI 연결 탭에서 호출). 노드 네임스페이스 상대 →
        # /crazyflie_driver/connect, /crazyflie_driver/disconnect
        self._connecting = False
        self.create_service(Trigger, '~/connect', self._srv_connect)
        self.create_service(Trigger, '~/disconnect', self._srv_disconnect)

        self.auto_connect = self.get_parameter('auto_connect').value
        if self.auto_connect:
            threading.Thread(target=self._connect_all, daemon=True).start()
        else:
            self.get_logger().info(
                'auto_connect=false → 연결 대기. connect 서비스(연결 버튼)를 호출하세요.')

    # ------------------------------------------------------------------
    # 연결/해제 서비스
    # ------------------------------------------------------------------

    def _srv_connect(self, request, response):
        if self._connecting:
            response.success = False
            response.message = '이미 연결 시도 중입니다.'
            return response
        pending = [d.prefix for d in self.drones if not d.connected]
        if not pending:
            response.success = True
            response.message = '모든 드론이 이미 연결되어 있습니다.'
            return response
        threading.Thread(target=self._connect_all, daemon=True).start()
        response.success = True
        response.message = f'연결 시작: {pending}'
        return response

    def _srv_disconnect(self, request, response):
        def _do():
            for d in self.drones:
                d.disconnect()
        threading.Thread(target=_do, daemon=True).start()
        response.success = True
        response.message = '연결 해제 시작'
        return response

    # 런타임 변경 가능한 스칼라 파라미터 (이름 → 캐스팅 함수)
    _DYNAMIC_SCALARS = {
        'default_takeoff_height': float,
        'max_velocity_xy': float,
        'max_velocity_z': float,
        'boundary_z_max': float,
        'low_battery_voltage': float,
        'kalman_convergence_timeout': float,
        'enable_extpos': bool,
        'require_flow_deck': bool,
    }
    # 재기동이 필요한 구조적 파라미터 (런타임 변경 거부). uris 는 별도 처리(연결 해제 시 허용).
    _STRUCTURAL = ('cf_names', 'control_rate', 'emergency_stop_enabled')

    def _on_set_params(self, params):
        for p in params:
            n = p.name
            try:
                if n == 'uris':
                    # 라디오 URI 변경은 연결 해제 상태에서만(드론 수는 고정).
                    new_uris = [str(v) for v in p.value]
                    if any(d.connected for d in self.drones):
                        return SetParametersResult(
                            successful=False,
                            reason='연결된 드론이 있어 uris 변경 불가 — 먼저 연결 해제')
                    if len(new_uris) != len(self.drones):
                        return SetParametersResult(
                            successful=False,
                            reason=f'uris 개수({len(new_uris)})가 드론 수'
                                   f'({len(self.drones)})와 달라 변경 불가')
                    for d, u in zip(self.drones, new_uris):
                        d.uri = u
                    continue
                if n in self._STRUCTURAL:
                    return SetParametersResult(
                        successful=False,
                        reason=f'{n} 은 재기동이 필요합니다 (런타임 변경 불가)')
                if n in self._DYNAMIC_SCALARS:
                    setattr(self, n, self._DYNAMIC_SCALARS[n](p.value))
                elif n in ('boundary_x', 'boundary_y'):
                    b = [float(v) for v in p.value]
                    if len(b) != 2 or b[0] >= b[1]:
                        return SetParametersResult(
                            successful=False,
                            reason=f'{n} 은 [min, max] (min<max) 이어야 함')
                    setattr(self, n, b)
                # 그 밖의 알 수 없는 파라미터는 조용히 수락
            except Exception as e:
                return SetParametersResult(successful=False, reason=str(e))
        self.get_logger().info(
            '런타임 파라미터 갱신: ' + ', '.join(p.name for p in params))
        return SetParametersResult(successful=True)

    def _connect_all(self):
        # 각 드론을 별도 스레드로 연결한다. 순차 연결은 드론당 Kalman 수렴
        # 대기(최대 5s)·무장이 직렬로 쌓여 4대면 수십 초가 걸리고, 그 사이
        # 먼저 붙은 드론만 명령을 받는 문제가 있었다. 스레드 시작만 0.5s씩
        # 어긋내(라디오 동시 접속 폭주 방지) 이후 대기는 병렬로 겹치게 한다.
        # 이미 연결된 드론은 건너뛴다(재연결 시).
        self._connecting = True
        try:
            threads = []
            for drone in self.drones:
                if drone.connected:
                    continue
                t = threading.Thread(target=drone.connect, daemon=True)
                t.start()
                threads.append(t)
                time.sleep(0.5)
            for t in threads:
                t.join()
            ready = [d.prefix for d in self.drones if d.ready]
            self.get_logger().info(
                f'연결 시퀀스 종료 — 준비된 드론 {len(ready)}/{len(self.drones)}: {ready}')
        finally:
            self._connecting = False

    def _publish_loop(self):
        for drone in self.drones:
            if drone.connected:
                drone.publish_odom(self.tf_broadcaster)

    def _emergency_stop_cb(self, msg: Empty):
        self.get_logger().error('비상 정지!')
        for drone in self.drones:
            if not drone.connected:
                continue
            try:
                drone.cf.high_level_commander.stop()
            except Exception:
                pass
            try:
                drone.cf.commander.send_stop_setpoint()
            except Exception:
                pass
            drone.state = LANDED

    def destroy_node(self):
        self.get_logger().info('종료 - 드론 착륙 중...')
        for drone in self.drones:
            drone.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CrazyflieDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
