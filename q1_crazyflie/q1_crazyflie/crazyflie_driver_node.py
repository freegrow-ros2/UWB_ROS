"""
Crazyflie 하드웨어 드라이버 노드.

Crazyradio PA를 통해 실제 Crazyflie 2.x 드론을 제어합니다.
시뮬레이션(crazyflie_sim_node)과 동일한 토픽 인터페이스를 제공합니다.

비행 제어 방식:
  - UWB 위치를 cf.extpos.send_extpos()로 Kalman 필터에 피드
  - high_level_commander로 takeoff/land/goto 제어
  - 외부 위치 없이는 raw thrust 모드 (모터 테스트용)

토픽 인터페이스:
  Sub: /cfN/cmd_pos (Point), /cfN/takeoff (Float32), /cfN/land (Empty)
  Pub: /cfN/odom (Odometry)
  TF:  odom -> cfN/base_link
"""

import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Empty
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


class DroneHandle:
    """단일 Crazyflie 드론 연결 및 상태를 관리합니다."""

    def __init__(self, index: int, uri: str, node: 'CrazyflieDriverNode'):
        self.index = index
        self.uri = uri
        self.node = node
        self.prefix = f'cf{index}'

        self.state = LANDED
        self.position = np.zeros(3)
        self.velocity = np.zeros(3)
        self.altitude = 0.0         # 상대 고도 (바로미터 기준)
        self.altitude_base = None   # 시작 시 바로미터 기준값
        self.battery_voltage = 0.0
        self.connected = False
        self.ready = False

        self.cf = Crazyflie(rw_cache=f'./cf_cache/{self.prefix}')
        self.scf = None

        # ROS2 인터페이스
        self.odom_pub = node.create_publisher(Odometry, f'/{self.prefix}/odom', 10)
        node.create_subscription(
            Point, f'/{self.prefix}/cmd_pos', self._cmd_pos_cb, 10)
        node.create_subscription(
            Float32, f'/{self.prefix}/takeoff', self._takeoff_cb, 10)
        node.create_subscription(
            Empty, f'/{self.prefix}/land', self._land_cb, 10)

    def connect(self):
        """SyncCrazyflie로 연결 + arming."""
        self.node.get_logger().info(f'[{self.prefix}] 연결 시도: {self.uri}')
        try:
            self.scf = SyncCrazyflie(self.uri, cf=self.cf)
            self.scf.open_link()
            self.connected = True
            self.node.get_logger().info(f'[{self.prefix}] 연결 성공')

            # Arming (최신 펌웨어 필수)
            self.node.get_logger().info(f'[{self.prefix}] Arming...')
            self.cf.platform.send_arming_request(True)
            time.sleep(1.0)

            # Kalman 필터 리셋
            self.node.get_logger().info(f'[{self.prefix}] Kalman 리셋...')
            self.cf.param.set_value('kalman.resetEstimation', '1')
            time.sleep(0.1)
            self.cf.param.set_value('kalman.resetEstimation', '0')
            time.sleep(1.5)

            # Commander 언락
            self.cf.commander.send_setpoint(0, 0, 0, 0)

            self._start_logging()
            time.sleep(0.5)

            self.ready = True
            self.node.get_logger().info(
                f'[{self.prefix}] 비행 준비 완료 (배터리: {self.battery_voltage:.2f}V)')
        except Exception as e:
            self.node.get_logger().error(f'[{self.prefix}] 연결 실패: {e}')
            self.connected = False

    def disconnect(self):
        if self.connected:
            try:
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

    def _start_logging(self):
        # 고도 로그 (바로미터 기반 posEstAlt)
        log_alt = LogConfig(name='Altitude', period_in_ms=20)  # 50Hz
        log_alt.add_variable('posEstAlt.estimatedZ', 'float')
        log_alt.add_variable('pm.vbat', 'float')
        self.cf.log.add_config(log_alt)
        log_alt.data_received_cb.add_callback(self._on_alt_data)
        log_alt.start()

    def _on_alt_data(self, timestamp, data, logconf):
        raw_z = data['posEstAlt.estimatedZ']

        # 첫 수신 시 기준 고도 설정
        if self.altitude_base is None:
            self.altitude_base = raw_z
            self.node.get_logger().info(
                f'[{self.prefix}] 고도 기준값: {self.altitude_base:.2f}m (해발)')

        # 상대 고도 계산
        self.altitude = raw_z - self.altitude_base
        self.position[2] = self.altitude

        # 배터리
        self.battery_voltage = data['pm.vbat']

    # --- ROS2 콜백 ---

    def _takeoff_cb(self, msg: Float32):
        if not self.ready:
            self.node.get_logger().warn(f'[{self.prefix}] 준비 안됨')
            return
        if self.state != LANDED:
            return

        alt = min(max(msg.data, 0.2), self.node.boundary_z_max)
        self.state = TAKING_OFF
        self.node.get_logger().info(f'[{self.prefix}] 이륙 -> {alt:.1f}m')

        # 이륙: thrust ramp → hover
        threading.Thread(target=self._do_takeoff, args=(alt,), daemon=True).start()

    def _do_takeoff(self, target_alt):
        """바로미터 PID-제어로 목표 고도까지 이륙 후 유지."""
        try:
            base_thrust = self.node.hover_thrust
            kp = 6000.0    # P 게인
            ki = 1000.0    # I 게인 (정상상태 오차 제거)
            kd = 8000.0    # D 게인 (진동 억제)
            max_thrust = self.node.max_thrust
            min_thrust = 20000
            dt = 0.02

            prev_z = 0.0
            integral = 0.0
            integral_max = 3.0  # I항 wind-up 방지
            alpha = 0.7    # 저역통과 필터 계수 (0~1, 높을수록 스무딩)
            filtered_z = 0.0
            first = True

            # 단계 1: thrust ramp (모터 시동)
            self.node.get_logger().info(f'[{self.prefix}] 이륙 시작 -> {target_alt:.1f}m')
            for thrust in range(0, base_thrust, self.node.thrust_ramp_step):
                if self.state == LANDED:
                    return
                self.cf.commander.send_setpoint(0, 0, 0, thrust)
                time.sleep(dt)

            # 단계 2: PID 고도 제어
            self.state = HOVERING
            self.node.get_logger().info(f'[{self.prefix}] 고도 PID-제어 시작 (목표: {target_alt:.1f}m)')

            log_count = 0
            while self.state in (HOVERING, MOVING):
                raw_z = self.altitude

                # 저역통과 필터
                if first:
                    filtered_z = raw_z
                    prev_z = raw_z
                    first = False
                else:
                    filtered_z = alpha * filtered_z + (1.0 - alpha) * raw_z

                error = target_alt - filtered_z
                derivative = -(filtered_z - prev_z) / dt  # 고도 변화율 (미분)
                integral += error * dt
                integral = max(-integral_max, min(integral_max, integral))
                prev_z = filtered_z

                thrust = int(base_thrust + kp * error + ki * integral + kd * derivative)
                thrust = max(min_thrust, min(thrust, max_thrust))
                self.cf.commander.send_setpoint(0, 0, 0, thrust)

                log_count += 1
                if log_count % 50 == 0:
                    self.node.get_logger().info(
                        f'[{self.prefix}] z={filtered_z:.2f}m  목표={target_alt:.1f}m  thrust={thrust}')

                time.sleep(dt)

        except Exception as e:
            self.node.get_logger().error(f'[{self.prefix}] 비행 오류: {e}')
            self.cf.commander.send_stop_setpoint()
            self.state = LANDED

    def _land_cb(self, msg: Empty):
        if self.state in (LANDED, LANDING):
            return
        self.node.get_logger().info(f'[{self.prefix}] 착륙 시작')
        self.state = LANDING
        threading.Thread(target=self._do_land, daemon=True).start()

    def _do_land(self):
        """thrust 점진 감소로 착륙."""
        try:
            for thrust in range(self.node.hover_thrust, 0, -1000):
                self.cf.commander.send_setpoint(0, 0, 0, thrust)
                time.sleep(0.03)
            self.cf.commander.send_stop_setpoint()
            self.state = LANDED
            self.node.get_logger().info(f'[{self.prefix}] 착륙 완료')
        except Exception as e:
            self.node.get_logger().error(f'[{self.prefix}] 착륙 오류: {e}')
            try:
                self.cf.commander.send_stop_setpoint()
            except Exception:
                pass
            self.state = LANDED

    def _cmd_pos_cb(self, msg: Point):
        # raw thrust 모드에서는 위치 제어 불가 (추후 UWB 연동 시 활성화)
        pass

    def publish_odom(self, tf_broadcaster: TransformBroadcaster):
        now = self.node.get_clock().now().to_msg()

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = f'{self.prefix}/base_link'
        odom.pose.pose.position.x = float(self.position[0])
        odom.pose.pose.position.y = float(self.position[1])
        odom.pose.pose.position.z = float(self.position[2])
        odom.pose.pose.orientation.w = 1.0
        self.odom_pub.publish(odom)

        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'odom'
        t.child_frame_id = f'{self.prefix}/base_link'
        t.transform.translation.x = float(self.position[0])
        t.transform.translation.y = float(self.position[1])
        t.transform.translation.z = float(self.position[2])
        t.transform.rotation.w = 1.0
        tf_broadcaster.sendTransform(t)


class CrazyflieDriverNode(Node):

    def __init__(self):
        super().__init__('crazyflie_driver')

        self.declare_parameter('uris', ['radio://0/80/2M'])
        self.declare_parameter('max_velocity_xy', 0.3)
        self.declare_parameter('max_velocity_z', 0.2)
        self.declare_parameter('boundary_x', 2.0)
        self.declare_parameter('boundary_y', 2.0)
        self.declare_parameter('boundary_z_max', 1.5)
        self.declare_parameter('emergency_stop_enabled', True)
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('low_battery_voltage', 3.3)
        self.declare_parameter('hover_thrust', 32000)
        self.declare_parameter('max_thrust', 40000)
        self.declare_parameter('thrust_ramp_step', 1500)

        uris = self.get_parameter('uris').get_parameter_value().string_array_value
        self.max_velocity_xy = self.get_parameter('max_velocity_xy').value
        self.max_velocity_z = self.get_parameter('max_velocity_z').value
        self.boundary_x = self.get_parameter('boundary_x').value
        self.boundary_y = self.get_parameter('boundary_y').value
        self.boundary_z_max = self.get_parameter('boundary_z_max').value
        control_rate = self.get_parameter('control_rate').value
        self.low_battery_voltage = self.get_parameter('low_battery_voltage').value
        self.hover_thrust = self.get_parameter('hover_thrust').value
        self.max_thrust = self.get_parameter('max_thrust').value
        self.thrust_ramp_step = self.get_parameter('thrust_ramp_step').value

        self.get_logger().info('Crazyradio PA 드라이버 초기화...')
        cflib.crtp.init_drivers()

        self.tf_broadcaster = TransformBroadcaster(self)

        self.drones: list[DroneHandle] = []
        for i, uri in enumerate(uris):
            self.drones.append(DroneHandle(i, uri, self))
        self.get_logger().info(f'{len(self.drones)}대 드론 설정 완료')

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
            if drone.connected:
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
