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
from std_msgs.msg import Empty, Float32
from tf2_ros import TransformBroadcaster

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
        self.battery_voltage = 0.0
        self.flow_deck_present = False
        self.connected = False
        self.ready = False

        self.cf = Crazyflie(rw_cache=f'./cf_cache/{self.prefix}')
        self.scf: SyncCrazyflie | None = None

        # ROS2 인터페이스
        self.odom_pub = node.create_publisher(Odometry, f'/{self.prefix}/odom', 10)
        self.battery_pub = node.create_publisher(Float32, f'/{self.prefix}/battery', 10)

        node.create_subscription(
            Point, f'/{self.prefix}/cmd_pos', self._cmd_pos_cb, 10)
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

            self._check_decks()
            self._configure_firmware()
            self._reset_estimator()
            self._start_logging()

            # Arming (최신 펌웨어 필수)
            self.cf.platform.send_arming_request(True)
            time.sleep(0.5)

            self.ready = True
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

        # 최대 5초까지 수렴 대기 (Flow deck 없으면 영원히 안 잡히므로 타임아웃 둠)
        ok = converged.wait(timeout=5.0)
        var_log.stop()

        if ok:
            self.node.get_logger().info(f'[{self.prefix}] Kalman 수렴 완료')
        else:
            self.node.get_logger().warn(
                f'[{self.prefix}] Kalman 수렴 타임아웃 (Flow deck/지면 텍스처 확인)')

    def _start_logging(self):
        """EKF 추정값 + 배터리 로깅 (50Hz)."""
        log_state = LogConfig(name='State', period_in_ms=20)
        log_state.add_variable('stateEstimate.x', 'float')
        log_state.add_variable('stateEstimate.y', 'float')
        log_state.add_variable('stateEstimate.z', 'float')
        log_state.add_variable('stateEstimate.vx', 'float')
        log_state.add_variable('stateEstimate.vy', 'float')
        log_state.add_variable('stateEstimate.vz', 'float')
        self.cf.log.add_config(log_state)
        log_state.data_received_cb.add_callback(self._on_state)
        log_state.start()

        log_aux = LogConfig(name='Aux', period_in_ms=200)  # 5Hz
        log_aux.add_variable('stateEstimate.yaw', 'float')
        log_aux.add_variable('pm.vbat', 'float')
        self.cf.log.add_config(log_aux)
        log_aux.data_received_cb.add_callback(self._on_aux)
        log_aux.start()

    def _on_state(self, timestamp, data, logconf):
        self.position[0] = data['stateEstimate.x']
        self.position[1] = data['stateEstimate.y']
        self.position[2] = data['stateEstimate.z']
        self.velocity[0] = data['stateEstimate.vx']
        self.velocity[1] = data['stateEstimate.vy']
        self.velocity[2] = data['stateEstimate.vz']

    def _on_aux(self, timestamp, data, logconf):
        self.yaw = math.radians(data['stateEstimate.yaw'])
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
        # UWB 외부 위치를 EKF에 주입할지 여부.
        # false면 Flow deck만으로 호버 — 안정적, 단 절대 UWB 좌표 추적 불가.
        # true면 UWB 융합 — 절대 좌표 추적 가능, 단 UWB 노이즈로 발산 가능.
        self.declare_parameter('enable_extpos', False)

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

        self.get_logger().info('Crazyradio PA 드라이버 초기화...')
        cflib.crtp.init_drivers()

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

        threading.Thread(target=self._connect_all, daemon=True).start()

    def _connect_all(self):
        for drone in self.drones:
            drone.connect()
            time.sleep(0.5)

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
