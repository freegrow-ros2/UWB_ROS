"""
4기 호버 → 전진 → 후진 군집 이동 자동 시퀀스 데모 (UWB 미사용).

crazyflie_driver의 토픽 인터페이스만으로 동작한다. 절대 좌표(cmd_pos) 대신
상대 이동(cmd_rel)을 쓰므로 UWB/절대 좌표계가 필요 없다. 모든 드론에 같은
변위를 동시에 발행해 편대 모양을 유지한 채 함께 움직인다.

시퀀스:
  1. 모든 드론의 /cfN/ready=true 대기 (드라이버 연결+무장 완료 확인)
  2. settle_before_takeoff 만큼 추가 대기 (안정 여유)
  3. 전 드론 이륙 (takeoff_height)
  4. 전 드론이 목표 고도에 실제 도달할 때까지 대기 (odom z 기준)
     도달 후 settle_time 만큼 추가 안정화
  5. 전진 (+X, move_distance) → move_settle 대기
  6. 후진 (-X, move_distance) → move_settle 대기
  7. (cycles 만큼 5~6 반복)
  8. auto_land=true면 전 드론 착륙

토픽:
  Pub: /cfN/takeoff (std_msgs/Float32)
       /cfN/cmd_rel (geometry_msgs/Point)   — 상대 변위 [m]
       /cfN/land    (std_msgs/Empty)
  Sub: /cfN/ready   (std_msgs/Bool, latched) — 연결+준비 완료 확인
       /cfN/odom    (nav_msgs/Odometry)       — 실제 고도 도달 확인

전진/후진 한 구간의 "약 1초" 이동은 move_distance ÷ max_velocity_xy로 결정된다.
드라이버 기본 max_velocity_xy=0.3 m/s 기준 move_distance=0.3이면 ≈1초.
실제 다음 명령까지의 간격은 move_settle로 둔다(이동 완료 + 안정 여유).

사용:
  ros2 launch q1_crazyflie swarm_hover_demo.launch.py
  ros2 launch q1_crazyflie swarm_hover_demo.launch.py auto_land:=true cycles:=3
"""

import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Empty, Float32

# 드라이버의 latched ready 토픽과 맞춘 QoS
LATCHED_QOS = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class SwarmHoverDemoNode(Node):

    def __init__(self):
        super().__init__('swarm_hover_demo')

        self.declare_parameter('cf_names', ['cf1', 'cf2', 'cf3', 'cf4'])
        self.declare_parameter('takeoff_height', 1.0)      # m
        self.declare_parameter('settle_before_takeoff', 2.0)  # ready 후 추가 대기 (s)
        self.declare_parameter('settle_time', 2.0)         # 목표 고도 도달 후 안정 (s)
        self.declare_parameter('altitude_tolerance', 0.1)  # 도달 판정 허용 오차 (m)
        self.declare_parameter('altitude_wait_timeout', 15.0)  # 고도 도달 대기 최대 (s)
        self.declare_parameter('move_distance', 0.3)       # 전진/후진 변위 (m)
        self.declare_parameter('move_settle', 2.5)         # 각 이동 후 대기 (s)
        self.declare_parameter('cycles', 1)                # 전진+후진 반복 횟수
        self.declare_parameter('auto_land', False)         # 끝나면 자동 착륙
        self.declare_parameter('ready_wait_timeout', 90.0)  # 전 드론 ready 대기 최대 (s)

        self.cf_names = list(
            self.get_parameter('cf_names').get_parameter_value().string_array_value)
        self.takeoff_height = self.get_parameter('takeoff_height').value
        self.settle_before_takeoff = self.get_parameter('settle_before_takeoff').value
        self.settle_time = self.get_parameter('settle_time').value
        self.altitude_tolerance = self.get_parameter('altitude_tolerance').value
        self.altitude_wait_timeout = self.get_parameter('altitude_wait_timeout').value
        self.move_distance = self.get_parameter('move_distance').value
        self.move_settle = self.get_parameter('move_settle').value
        self.cycles = int(self.get_parameter('cycles').value)
        self.auto_land = self.get_parameter('auto_land').value
        self.ready_wait_timeout = self.get_parameter('ready_wait_timeout').value

        # 드론별 퍼블리셔
        self.takeoff_pubs = {}
        self.rel_pubs = {}
        self.land_pubs = {}
        for name in self.cf_names:
            self.takeoff_pubs[name] = self.create_publisher(Float32, f'/{name}/takeoff', 10)
            self.rel_pubs[name] = self.create_publisher(Point, f'/{name}/cmd_rel', 10)
            self.land_pubs[name] = self.create_publisher(Empty, f'/{name}/land', 10)
            self.create_subscription(
                Bool, f'/{name}/ready',
                lambda msg, n=name: self._ready_cb(msg, n), LATCHED_QOS)
            self.create_subscription(
                Odometry, f'/{name}/odom',
                lambda msg, n=name: self._odom_cb(msg, n), 10)

        self._ready_seen = set()
        self._ready_lock = threading.Lock()
        self._alt = {}                      # name -> 최신 고도 z (m)
        self._alt_lock = threading.Lock()

        self.get_logger().info(
            f'데모 시작: {self.cf_names} | 이륙 {self.takeoff_height}m, '
            f'전후진 {self.move_distance}m × {self.cycles}회'
            + (' → 자동 착륙' if self.auto_land else ''))

        threading.Thread(target=self._run_sequence, daemon=True).start()

    def _ready_cb(self, msg: Bool, name: str):
        if not msg.data:
            return
        with self._ready_lock:
            if name not in self._ready_seen:
                self._ready_seen.add(name)
                self.get_logger().info(
                    f'[{name}] 준비 완료 ({len(self._ready_seen)}/{len(self.cf_names)})')

    def _odom_cb(self, msg: Odometry, name: str):
        with self._alt_lock:
            self._alt[name] = msg.pose.pose.position.z

    # ------------------------------------------------------------------
    # 발행 헬퍼 (전 드론 동시)
    # ------------------------------------------------------------------

    def _all_takeoff(self):
        msg = Float32(data=float(self.takeoff_height))
        for pub in self.takeoff_pubs.values():
            pub.publish(msg)

    def _all_move(self, dx: float, dy: float = 0.0, dz: float = 0.0):
        msg = Point(x=float(dx), y=float(dy), z=float(dz))
        for pub in self.rel_pubs.values():
            pub.publish(msg)

    def _all_land(self):
        msg = Empty()
        for pub in self.land_pubs.values():
            pub.publish(msg)

    # ------------------------------------------------------------------
    # 시퀀스
    # ------------------------------------------------------------------

    def _wait_for_ready(self) -> bool:
        """모든 드론이 ready=true 될 때까지 대기. 타임아웃 시 False."""
        self.get_logger().info(
            f'전 드론 준비 대기 (최대 {self.ready_wait_timeout:.0f}s)...')
        deadline = time.time() + self.ready_wait_timeout
        while time.time() < deadline:
            with self._ready_lock:
                if len(self._ready_seen) >= len(self.cf_names):
                    self.get_logger().info('전 드론 준비 완료 → 시퀀스 시작')
                    return True
            time.sleep(0.2)
        with self._ready_lock:
            self.get_logger().warn(
                f'준비 타임아웃: {len(self._ready_seen)}/{len(self.cf_names)} 만 준비됨. '
                '준비 안 된 드론은 명령을 무시합니다.')
        return False

    def _wait_for_altitude(self) -> bool:
        """전 드론이 목표 고도(±tolerance)에 도달할 때까지 대기. 타임아웃 시 False."""
        target = self.takeoff_height - self.altitude_tolerance
        self.get_logger().info(
            f'전 드론 목표 고도 도달 대기 (z ≥ {target:.2f}m, 최대 '
            f'{self.altitude_wait_timeout:.0f}s)...')
        deadline = time.time() + self.altitude_wait_timeout
        while time.time() < deadline:
            with self._alt_lock:
                reached = [n for n in self.cf_names
                           if self._alt.get(n, 0.0) >= target]
            if len(reached) >= len(self.cf_names):
                self.get_logger().info('전 드론 목표 고도 도달 → 이동 시작')
                return True
            time.sleep(0.1)
        with self._alt_lock:
            cur = {n: round(self._alt.get(n, 0.0), 2) for n in self.cf_names}
        self.get_logger().warn(
            f'고도 도달 타임아웃: 현재 고도 {cur} (목표 {target:.2f}m). 그대로 진행.')
        return False

    def _run_sequence(self):
        self._wait_for_ready()
        time.sleep(self.settle_before_takeoff)

        self.get_logger().info(f'▶ 이륙 → {self.takeoff_height}m')
        self._all_takeoff()
        # 4대 모두 목표 고도에 실제 도달한 뒤 이동 (시간 대기가 아니라 odom z 기준)
        self._wait_for_altitude()
        time.sleep(self.settle_time)

        for i in range(self.cycles):
            self.get_logger().info(f'▶ [{i+1}/{self.cycles}] 전진 +{self.move_distance}m')
            self._all_move(dx=+self.move_distance)
            time.sleep(self.move_settle)

            self.get_logger().info(f'▶ [{i+1}/{self.cycles}] 후진 -{self.move_distance}m')
            self._all_move(dx=-self.move_distance)
            time.sleep(self.move_settle)

        if self.auto_land:
            self.get_logger().info('▶ 착륙')
            self._all_land()
        else:
            self.get_logger().info(
                '시퀀스 완료 (호버 유지). 착륙: '
                'for n in 1 2 3 4; do ros2 topic pub --once /cf$n/land std_msgs/Empty {}; done')


def main(args=None):
    rclpy.init(args=args)
    node = SwarmHoverDemoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
