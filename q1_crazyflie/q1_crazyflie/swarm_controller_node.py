"""
다중 Crazyflie 군집 제어 노드.

- 시퀀스 이륙/착륙 (드론별 시간차로 RF/전류 분산)
- 편대 비행: line / triangle / square / circle 중 선택
- 편대 중심: 고정점 또는 UWB 태그 (예: 사람) 추종
- 안전 거리: 인접 드론 간 최소 거리 (편대 spacing으로 강제)

토픽:
  Sub: q1/tags (q1_gateway_msgs/TagArray)        — 타겟 태그 (옵션)
       /cfN/odom (nav_msgs/Odometry)              — 드론 자기 위치
       /swarm/takeoff (std_msgs/Empty)            — 전 드론 이륙
       /swarm/land    (std_msgs/Empty)            — 전 드론 착륙
       /swarm/center  (geometry_msgs/Point)        — 편대 중심 수동 지정
  Pub: /cfN/cmd_pos (geometry_msgs/Point)
       /cfN/takeoff  (std_msgs/Float32)
       /cfN/land     (std_msgs/Empty)
       /swarm/status (std_msgs/String)
"""

import math
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import Empty, Float32, String

from q1_gateway_msgs.msg import TagArray


def line_offsets(n: int, spacing: float):
    """X축 일렬 — 중심 기준 양옆 분산."""
    if n == 0:
        return []
    start = -(n - 1) / 2.0 * spacing
    return [(start + i * spacing, 0.0) for i in range(n)]


def square_offsets(n: int, spacing: float):
    """정사각형 둘레에 균등 배치 (4의 배수가 깔끔)."""
    if n == 0:
        return []
    if n <= 4:
        half = spacing / 2.0
        corners = [(-half, -half), (half, -half), (half, half), (-half, half)]
        return corners[:n]
    # n>4면 둘레를 균등 분할
    perimeter = 4.0 * spacing
    step = perimeter / n
    out = []
    for i in range(n):
        s = i * step
        side = int(s // spacing)
        t = (s % spacing) / spacing - 0.5
        if side == 0:
            out.append((spacing * (t), -spacing / 2.0))
        elif side == 1:
            out.append((spacing / 2.0, spacing * (t)))
        elif side == 2:
            out.append((-spacing * (t), spacing / 2.0))
        else:
            out.append((-spacing / 2.0, -spacing * (t)))
    return out


def triangle_offsets(n: int, spacing: float):
    """정삼각형 꼭짓점 (n=3 권장)."""
    if n == 0:
        return []
    out = []
    r = spacing / math.sqrt(3.0)
    for i in range(n):
        ang = 2.0 * math.pi * i / max(3, n) - math.pi / 2.0
        out.append((r * math.cos(ang), r * math.sin(ang)))
    return out


def circle_offsets(n: int, spacing: float):
    """원형 — spacing이 인접 호 길이가 되도록 반경 자동 계산."""
    if n == 0:
        return []
    if n == 1:
        return [(0.0, 0.0)]
    radius = spacing / (2.0 * math.sin(math.pi / n))
    return [(radius * math.cos(2 * math.pi * i / n),
             radius * math.sin(2 * math.pi * i / n)) for i in range(n)]


FORMATIONS = {
    'line': line_offsets,
    'square': square_offsets,
    'triangle': triangle_offsets,
    'circle': circle_offsets,
}


class SwarmControllerNode(Node):

    def __init__(self):
        super().__init__('swarm_controller')

        self.declare_parameter('drones', ['cf0', 'cf1'])
        self.declare_parameter('formation', 'line')
        self.declare_parameter('formation_spacing', 0.8)
        self.declare_parameter('hover_altitude', 0.6)
        self.declare_parameter('safe_distance', 0.5)
        self.declare_parameter('update_rate', 5.0)
        self.declare_parameter('takeoff_stagger_sec', 1.0)
        self.declare_parameter('command_dead_band', 0.1)
        # 중심: 고정점 또는 태그
        self.declare_parameter('target_tag_id', '')   # 빈 문자열이면 fixed center 사용
        self.declare_parameter('fixed_center', [3.0, 3.5])
        self.declare_parameter('min_quality', 30)
        self.declare_parameter('max_jump_m', 0.5)
        self.declare_parameter('target_timeout_sec', 2.0)
        self.declare_parameter('safe_zone_x', [0.3, 5.8])
        self.declare_parameter('safe_zone_y', [0.3, 6.7])
        self.declare_parameter('auto_arm', True)

        self.drones: list[str] = list(self.get_parameter('drones').get_parameter_value().string_array_value)
        self.formation = self.get_parameter('formation').value
        self.spacing = self.get_parameter('formation_spacing').value
        self.altitude = self.get_parameter('hover_altitude').value
        self.safe_distance = self.get_parameter('safe_distance').value
        rate = self.get_parameter('update_rate').value
        self.stagger = self.get_parameter('takeoff_stagger_sec').value
        self.dead_band = self.get_parameter('command_dead_band').value
        self.target_tag = self.get_parameter('target_tag_id').value
        fc = self.get_parameter('fixed_center').get_parameter_value().double_array_value
        self.fixed_center = (float(fc[0]), float(fc[1])) if len(fc) >= 2 else (0.0, 0.0)
        self.min_quality = self.get_parameter('min_quality').value
        self.max_jump = self.get_parameter('max_jump_m').value
        self.target_timeout = self.get_parameter('target_timeout_sec').value
        self.safe_x = self.get_parameter('safe_zone_x').get_parameter_value().double_array_value
        self.safe_y = self.get_parameter('safe_zone_y').get_parameter_value().double_array_value
        self.auto_arm = self.get_parameter('auto_arm').value

        if self.formation not in FORMATIONS:
            raise ValueError(
                f'알 수 없는 formation: {self.formation} (가능: {list(FORMATIONS)})')
        if self.spacing < self.safe_distance:
            self.get_logger().warn(
                f'formation_spacing({self.spacing}) < safe_distance({self.safe_distance}) — '
                f'spacing을 safe_distance로 강제 상향')
            self.spacing = self.safe_distance

        # 드론별 상태
        self.cmd_pubs = {}
        self.takeoff_pubs = {}
        self.land_pubs = {}
        self.drone_pos = {}            # cf -> (x,y,z)
        self.last_cmd = {}              # cf -> (x,y,z) for dead-band

        for cf in self.drones:
            self.cmd_pubs[cf] = self.create_publisher(Point, f'/{cf}/cmd_pos', 10)
            self.takeoff_pubs[cf] = self.create_publisher(Float32, f'/{cf}/takeoff', 10)
            self.land_pubs[cf] = self.create_publisher(Empty, f'/{cf}/land', 10)
            self.create_subscription(
                Odometry, f'/{cf}/odom',
                lambda msg, name=cf: self._odom_cb(name, msg), 10)

        # 타겟
        self.target_xy = None
        self._prev_target = None
        self.last_target_t = 0.0
        self.create_subscription(TagArray, 'q1/tags', self._tags_cb, 50)
        self.create_subscription(Point, '/swarm/center', self._center_cb, 10)

        # 명령
        self.create_subscription(Empty, '/swarm/takeoff', self._takeoff_cb, 1)
        self.create_subscription(Empty, '/swarm/land', self._land_cb, 1)

        self.status_pub = self.create_publisher(String, '/swarm/status', 10)

        # 편대 오프셋 미리 계산
        self.offsets = FORMATIONS[self.formation](len(self.drones), self.spacing)
        self.get_logger().info(
            f'편대={self.formation}  spacing={self.spacing:.2f}m  drones={self.drones}')
        for cf, off in zip(self.drones, self.offsets):
            self.get_logger().info(f'  {cf} offset=({off[0]:+.2f}, {off[1]:+.2f})')

        self.create_timer(1.0 / rate, self._control_loop)

    # --- 콜백 ---

    def _odom_cb(self, cf: str, msg: Odometry):
        p = msg.pose.pose.position
        self.drone_pos[cf] = (float(p.x), float(p.y), float(p.z))

    def _tags_cb(self, msg: TagArray):
        if not self.target_tag:
            return
        for tag in msg.tags:
            if tag.id != self.target_tag:
                continue
            if tag.quality < self.min_quality:
                return
            x, y = float(tag.x), float(tag.y)
            if self._prev_target is not None:
                if math.hypot(x - self._prev_target[0], y - self._prev_target[1]) > self.max_jump:
                    return
            self._prev_target = (x, y)
            self.target_xy = (x, y)
            self.last_target_t = time.time()
            return

    def _center_cb(self, msg: Point):
        # 수동 중심 지정 (태그 사용 안 할 때)
        self.fixed_center = (float(msg.x), float(msg.y))
        self.target_tag = ''
        self.target_xy = None

    def _takeoff_cb(self, msg: Empty):
        self.get_logger().info('전 드론 이륙 시퀀스 시작')
        threading.Thread(target=self._do_takeoff_sequence, daemon=True).start()

    def _do_takeoff_sequence(self):
        for cf in self.drones:
            self.get_logger().info(f'  → {cf} 이륙 ({self.altitude:.2f}m)')
            self.takeoff_pubs[cf].publish(Float32(data=float(self.altitude)))
            time.sleep(self.stagger)

    def _land_cb(self, msg: Empty):
        self.get_logger().info('전 드론 착륙 시퀀스 시작')
        threading.Thread(target=self._do_land_sequence, daemon=True).start()

    def _do_land_sequence(self):
        # 충돌 방지: 역순 착륙
        for cf in reversed(self.drones):
            self.get_logger().info(f'  → {cf} 착륙')
            self.land_pubs[cf].publish(Empty())
            time.sleep(self.stagger)

    # --- 제어 루프 ---

    def _current_center(self):
        if self.target_tag:
            if self.target_xy is None:
                return None
            if time.time() - self.last_target_t > self.target_timeout:
                return None
            return self.target_xy
        return self.fixed_center

    def _control_loop(self):
        center = self._current_center()
        if center is None:
            self.status_pub.publish(String(data='WAIT_CENTER (no target/timeout)'))
            return

        # 모든 드론이 충분한 고도에 도달했는지 (이륙 완료 가정)
        not_ready = [cf for cf in self.drones
                     if cf not in self.drone_pos
                     or self.drone_pos[cf][2] < 0.15]
        if not_ready:
            self.status_pub.publish(String(
                data=f'WAIT_TAKEOFF: {not_ready}'))
            return

        # 각 드론의 목표 위치 = 중심 + 오프셋
        goals = []
        for cf, off in zip(self.drones, self.offsets):
            gx = center[0] + off[0]
            gy = center[1] + off[1]
            gx = max(self.safe_x[0], min(self.safe_x[1], gx))
            gy = max(self.safe_y[0], min(self.safe_y[1], gy))
            goals.append((cf, gx, gy))

        # 안전 거리 검증 (편대 자체가 안전하지만 클램프 후 깨질 수 있음)
        violated = False
        for i in range(len(goals)):
            for j in range(i + 1, len(goals)):
                d = math.hypot(goals[i][1] - goals[j][1],
                               goals[i][2] - goals[j][2])
                if d < self.safe_distance:
                    violated = True
                    self.get_logger().warn(
                        f'안전거리 위반: {goals[i][0]}↔{goals[j][0]} = {d:.2f}m '
                        f'(min {self.safe_distance})')
        if violated:
            self.status_pub.publish(String(data='ABORT_FORMATION (safe_distance)'))
            return

        # 발행 (dead-band 적용)
        sent = 0
        for cf, gx, gy in goals:
            last = self.last_cmd.get(cf)
            if last is not None:
                if (abs(last[0] - gx) < self.dead_band
                        and abs(last[1] - gy) < self.dead_band
                        and abs(last[2] - self.altitude) < self.dead_band):
                    continue
            self.cmd_pubs[cf].publish(Point(x=gx, y=gy, z=self.altitude))
            self.last_cmd[cf] = (gx, gy, self.altitude)
            sent += 1

        self.status_pub.publish(String(
            data=f'FORMATION {self.formation} center=({center[0]:.2f},{center[1]:.2f}) sent={sent}'))


def main(args=None):
    rclpy.init(args=args)
    node = SwarmControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
