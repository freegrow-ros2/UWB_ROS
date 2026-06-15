"""
드론 사람 추종(Follow-Me) 노드.

q1/tags에서 사람 태그 위치를, /cfN/odom에서 드론 자기 위치를 받아
사람으로부터 follow_distance만큼 떨어진 지점으로 /cfN/cmd_pos를 발행합니다.
드론과 사람의 위치는 모두 같은 Q1 월드 프레임에 있어야 합니다
(드론은 UWB 태그 + Flow deck 융합 → Q1 월드).

동작:
  - 사람 태그가 신선하고 QF≥min_quality이면 추종 명령 발행
  - 그 외에는 명령 미발행 → 드론은 마지막 cmd_pos에서 호버
  - 사람이 follow_distance에서 hold_band 이내면 cmd 미발행 (불필요한 흔들림 방지)

토픽:
  Sub: q1/tags (q1_gateway_msgs/TagArray)        — 사람 태그 위치
       /cfN/odom (nav_msgs/Odometry)              — 드론 자기 위치
  Pub: /cfN/cmd_pos (geometry_msgs/Point)         — 절대 좌표 이동 명령
       /cfN/follow_status (std_msgs/String)
       /follow_me/markers (visualization_msgs/MarkerArray)
"""

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import String, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from q1_gateway_msgs.msg import TagArray


class DroneFollowMeNode(Node):

    def __init__(self):
        super().__init__('drone_follow_me')

        self.declare_parameter('drone_name', 'cf0')
        self.declare_parameter('target_tag_id', '1E52')
        self.declare_parameter('follow_distance', 1.5)   # m, 사람으로부터 유지 거리
        self.declare_parameter('hold_band', 0.15)         # m, 이 이내면 cmd 발행 안 함
        self.declare_parameter('follow_altitude', 0.7)    # m, 비행 고도
        self.declare_parameter('update_rate', 5.0)         # Hz
        self.declare_parameter('min_quality', 30)
        self.declare_parameter('max_jump_m', 0.5)
        self.declare_parameter('timeout_sec', 2.0)
        self.declare_parameter('safe_zone_x', [0.3, 5.8])
        self.declare_parameter('safe_zone_y', [0.3, 6.7])
        self.declare_parameter('min_takeoff_altitude', 0.15)  # 이보다 낮으면 추종 보류
        # 드론 자기 태그 ID (UWB world에서 자기 위치 참조용)
        # crazyflie_params.yaml의 enable_extpos=false일 때 필요.
        self.declare_parameter('self_tag_id', '2F99')
        # UWB Δposition 으로 드론 본체 yaw_offset 추정 (시동 시 +X 정렬 보완용).
        # min_move 이상 변위가 있을 때만 갱신 → max_age 안 지났으면 사용.
        # min_move 작을수록 UWB 노이즈가 그대로 yaw 추정에 들어옴(부정확) →
        # 너무 작게 잡지 말 것. 0.10~0.15 m 권장.
        self.declare_parameter('uwb_heading_min_move', 0.15)
        self.declare_parameter('uwb_heading_max_age', 5.0)

        self.drone_name = self.get_parameter('drone_name').value
        self.target_tag = self.get_parameter('target_tag_id').value
        self.follow_dist = self.get_parameter('follow_distance').value
        self.hold_band = self.get_parameter('hold_band').value
        self.altitude = self.get_parameter('follow_altitude').value
        rate = self.get_parameter('update_rate').value
        self.min_quality = self.get_parameter('min_quality').value
        self.max_jump = self.get_parameter('max_jump_m').value
        self.timeout = self.get_parameter('timeout_sec').value
        self.safe_x = self.get_parameter('safe_zone_x').get_parameter_value().double_array_value
        self.safe_y = self.get_parameter('safe_zone_y').get_parameter_value().double_array_value
        self.min_takeoff_alt = self.get_parameter('min_takeoff_altitude').value
        self.self_tag = self.get_parameter('self_tag_id').value
        self.uwb_heading_min_move = self.get_parameter('uwb_heading_min_move').value
        self.uwb_heading_max_age = self.get_parameter('uwb_heading_max_age').value

        self.target_pos = None       # 사람 (x, y) UWB world
        self.target_qf = 0
        self.last_target_t = 0.0
        self._prev_target = None

        self.drone_pos = None        # 드론 로컬 odom (x, y, z) — cmd_pos 발행용
        self.drone_odom_yaw = 0.0    # 드론 로컬 odom yaw (라디안)
        self.drone_uwb = None        # 드론 UWB world (x, y) — 사람과 거리 계산용
        self._prev_drone_uwb = None  # 직전 UWB 위치 (heading 추정용)
        self._prev_drone_odom_xy = None  # 직전 로컬 odom xy (heading 추정용)
        # UWB world에서 본 드론 이동 방향 = world yaw.
        # 같은 시점 로컬 odom 이동 방향 = local yaw.
        # yaw_offset = uwb_heading - odom_heading
        # → world delta를 local 프레임으로 회전할 때 사용.
        self.yaw_offset = None
        self.yaw_offset_t = 0.0

        # 토픽
        self.create_subscription(TagArray, 'q1/tags', self._tags_cb, 50)
        self.create_subscription(
            Odometry, f'/{self.drone_name}/odom', self._odom_cb, 10)

        self.cmd_pub = self.create_publisher(
            Point, f'/{self.drone_name}/cmd_pos', 10)
        self.status_pub = self.create_publisher(
            String, f'/{self.drone_name}/follow_status', 10)
        self.marker_pub = self.create_publisher(
            MarkerArray, '/follow_me/markers', 10)

        self.create_timer(1.0 / rate, self._control_loop)
        self.create_timer(0.2, self._publish_viz)

        # 런타임 파라미터 변경 콜백 — GUI(Settings 탭)에서 추종 거리·고도 등을
        # 비행 중 즉시 튜닝. 제어 루프가 매번 self.<attr> 를 읽으므로 attr 갱신만으로 반영.
        self.add_on_set_parameters_callback(self._on_set_params)

        self.get_logger().info(
            f'drone_follow_me 시작 — 드론={self.drone_name} 타겟={self.target_tag} '
            f'거리={self.follow_dist}m 고도={self.altitude}m '
            f'안전영역 X{list(self.safe_x)} Y{list(self.safe_y)}')

    # --- 런타임 파라미터 ---

    # 파라미터 이름 → (인스턴스 속성, 캐스팅). 제어 루프가 live 로 읽는 값만.
    _DYNAMIC = {
        'follow_distance': ('follow_dist', float),
        'hold_band': ('hold_band', float),
        'follow_altitude': ('altitude', float),
        'min_quality': ('min_quality', int),
        'max_jump_m': ('max_jump', float),
        'timeout_sec': ('timeout', float),
        'target_tag_id': ('target_tag', str),
        'self_tag_id': ('self_tag', str),
        'min_takeoff_altitude': ('min_takeoff_alt', float),
        'uwb_heading_min_move': ('uwb_heading_min_move', float),
        'uwb_heading_max_age': ('uwb_heading_max_age', float),
    }

    def _on_set_params(self, params):
        for p in params:
            n = p.name
            try:
                if n in ('drone_name', 'update_rate'):
                    return SetParametersResult(
                        successful=False, reason=f'{n} 은 재기동이 필요합니다')
                if n in self._DYNAMIC:
                    attr, cast = self._DYNAMIC[n]
                    setattr(self, attr, cast(p.value))
                elif n == 'safe_zone_x':
                    self.safe_x = [float(v) for v in p.value]
                elif n == 'safe_zone_y':
                    self.safe_y = [float(v) for v in p.value]
            except Exception as e:
                return SetParametersResult(successful=False, reason=str(e))
        self.get_logger().info(
            '런타임 파라미터 갱신: ' + ', '.join(p.name for p in params))
        return SetParametersResult(successful=True)

    # --- 콜백 ---

    def _tags_cb(self, msg: TagArray):
        for tag in msg.tags:
            # 사람 태그
            if tag.id == self.target_tag:
                if tag.quality < self.min_quality:
                    continue
                x, y = float(tag.x), float(tag.y)
                if self._prev_target is not None:
                    if math.hypot(x - self._prev_target[0], y - self._prev_target[1]) > self.max_jump:
                        continue
                self._prev_target = (x, y)
                self.target_pos = (x, y)
                self.target_qf = tag.quality
                self.last_target_t = time.time()
            # 드론 자기 태그 (UWB world에서 드론 위치)
            elif tag.id == self.self_tag:
                if tag.quality < self.min_quality:
                    continue
                new_uwb = (float(tag.x), float(tag.y))
                self._update_yaw_offset(new_uwb)
                self.drone_uwb = new_uwb

    def _update_yaw_offset(self, new_uwb):
        """UWB 위치 변화와 같은 구간 로컬 odom 변화로 yaw_offset 추정.

        두 프레임에서의 이동 벡터 방향 차이가 yaw_offset.
        """
        if self.drone_pos is None:
            return
        prev_uwb = self._prev_drone_uwb
        prev_odom = self._prev_drone_odom_xy
        if prev_uwb is None or prev_odom is None:
            self._prev_drone_uwb = new_uwb
            self._prev_drone_odom_xy = (self.drone_pos[0], self.drone_pos[1])
            return

        d_uwb = math.hypot(new_uwb[0] - prev_uwb[0], new_uwb[1] - prev_uwb[1])
        d_odom = math.hypot(self.drone_pos[0] - prev_odom[0],
                            self.drone_pos[1] - prev_odom[1])
        # 둘 다 충분히 움직였을 때만 yaw_offset 갱신.
        if d_uwb < self.uwb_heading_min_move or d_odom < self.uwb_heading_min_move:
            return

        uwb_yaw = math.atan2(new_uwb[1] - prev_uwb[1],
                             new_uwb[0] - prev_uwb[0])
        odom_yaw = math.atan2(self.drone_pos[1] - prev_odom[1],
                              self.drone_pos[0] - prev_odom[0])
        # 두 방향의 차이를 -pi..pi 범위로 정규화
        diff = uwb_yaw - odom_yaw
        diff = math.atan2(math.sin(diff), math.cos(diff))
        self.yaw_offset = diff
        self.yaw_offset_t = time.time()
        # 다음 추정용으로 prev 갱신
        self._prev_drone_uwb = new_uwb
        self._prev_drone_odom_xy = (self.drone_pos[0], self.drone_pos[1])

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        self.drone_pos = (float(p.x), float(p.y), float(p.z))
        # quaternion → yaw (Z-axis rotation only)
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.drone_odom_yaw = math.atan2(siny_cosp, cosy_cosp)

    # --- 제어 ---

    def _publish_status(self, text: str):
        self.status_pub.publish(String(data=text))

    def _control_loop(self):
        if self.drone_pos is None:
            self._publish_status('WAIT_DRONE_ODOM')
            return
        if self.drone_pos[2] < self.min_takeoff_alt:
            self._publish_status(f'WAIT_TAKEOFF (z={self.drone_pos[2]:.2f}m)')
            return
        if self.drone_uwb is None:
            self._publish_status(f'WAIT_DRONE_UWB ({self.self_tag})')
            return
        if self.target_pos is None:
            self._publish_status('WAIT_TARGET')
            return
        if time.time() - self.last_target_t > self.timeout:
            self._publish_status('TARGET_TIMEOUT (hover)')
            return

        # UWB world 프레임에서 거리/방향 계산
        tx, ty = self.target_pos
        dux, duy = self.drone_uwb
        dx_in = dux - tx
        dy_in = duy - ty
        dist = math.hypot(dx_in, dy_in)

        if dist < 1e-3:
            self._publish_status('OVER_TARGET (hover)')
            return

        # 사람 → 드론 방향으로 follow_dist 만큼 떨어진 지점 (UWB world)
        ux = dx_in / dist
        uy = dy_in / dist
        goal_uwb_x = tx + ux * self.follow_dist
        goal_uwb_y = ty + uy * self.follow_dist

        # 안전 영역 클램프 (UWB world)
        goal_uwb_x = max(self.safe_x[0], min(self.safe_x[1], goal_uwb_x))
        goal_uwb_y = max(self.safe_y[0], min(self.safe_y[1], goal_uwb_y))

        # 데드밴드 (UWB world 기준)
        err = abs(dist - self.follow_dist)
        if err < self.hold_band:
            self._publish_status(f'HOLD d={dist:.2f}m err={err:.2f}m')
            return

        # UWB world 목표 → 드론 로컬 프레임 변환
        # delta_world = goal_uwb - drone_uwb
        # yaw_offset = uwb world frame yaw - drone local odom yaw
        # delta_local = R(-yaw_offset) @ delta_world
        # (yaw_offset 모르면 0으로 가정 = A 시동 정렬에만 의존)
        delta_x_world = goal_uwb_x - dux
        delta_y_world = goal_uwb_y - duy

        now = time.time()
        if (self.yaw_offset is not None
                and (now - self.yaw_offset_t) < self.uwb_heading_max_age):
            yo = self.yaw_offset
            heading_src = f'UWB(yaw_off={math.degrees(yo):+.1f}°)'
        else:
            yo = 0.0
            heading_src = 'A_only'
        cos_o, sin_o = math.cos(-yo), math.sin(-yo)
        delta_x_local = cos_o * delta_x_world - sin_o * delta_y_world
        delta_y_local = sin_o * delta_x_world + cos_o * delta_y_world

        cmd_x = self.drone_pos[0] + delta_x_local
        cmd_y = self.drone_pos[1] + delta_y_local

        cmd = Point()
        cmd.x = cmd_x
        cmd.y = cmd_y
        cmd.z = self.altitude
        self.cmd_pub.publish(cmd)
        self._publish_status(
            f'FOLLOW[{heading_src}] d={dist:.2f}m '
            f'UWB→({goal_uwb_x:.2f},{goal_uwb_y:.2f}) '
            f'local→({cmd_x:.2f},{cmd_y:.2f},{self.altitude:.2f})')

    # --- 시각화 ---

    def _publish_viz(self):
        if self.drone_pos is None or self.target_pos is None:
            return
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()
        mid = 0

        def add(ns, mtype, x, y, z, color, scale=0.2, text=None):
            nonlocal mid
            m = Marker()
            m.header.frame_id = 'world'
            m.header.stamp = now
            m.ns = ns
            m.id = mid; mid += 1
            m.type = mtype
            m.action = Marker.ADD
            m.pose.position.x = x
            m.pose.position.y = y
            m.pose.position.z = z
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = scale
            m.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=0.9)
            if text is not None:
                m.text = text
            m.lifetime.sec = 1
            ma.markers.append(m)

        add(f'{self.drone_name}_drone', Marker.SPHERE,
            self.drone_pos[0], self.drone_pos[1], self.drone_pos[2],
            (0.2, 0.2, 1.0))
        add(f'{self.drone_name}_target', Marker.CYLINDER,
            self.target_pos[0], self.target_pos[1], 0.0,
            (1.0, 0.2, 0.2), scale=0.25)

        # 연결선
        line = Marker()
        line.header.frame_id = 'world'
        line.header.stamp = now
        line.ns = f'{self.drone_name}_line'
        line.id = mid; mid += 1
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.pose.orientation.w = 1.0
        line.scale.x = 0.03
        line.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.7)
        line.points.append(Point(x=self.drone_pos[0], y=self.drone_pos[1], z=self.drone_pos[2]))
        line.points.append(Point(x=self.target_pos[0], y=self.target_pos[1], z=0.0))
        line.lifetime.sec = 1
        ma.markers.append(line)

        self.marker_pub.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = DroneFollowMeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
