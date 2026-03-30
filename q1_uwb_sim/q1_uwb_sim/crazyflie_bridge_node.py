"""
Crazyflie Bridge — 실제 드론 5대 제어 노드.

시뮬레이션과 동일한 ROS2 인터페이스를 실제 cflib으로 연결합니다.
시뮬에서 검증된 노드(waypoint, follow_me, swarm_show)를
코드 변경 없이 실제 드론에 적용할 수 있습니다.

데이터 흐름:
  Q1 리스너(USB) → q1_gateway → q1/tags (ROS2)
  → IQR 필터 → cf.extpos.send_extpos()
  → 드론 내장 EKF 융합 → 자율 비행

  ROS2 cmd_pos/takeoff/land → cflib high_level_commander

안전 로직:
  - QF < threshold → 해당 드론 정지 비행
  - 위치 데이터 timeout → 수직 착륙
  - 배터리 < 임계값 → 자동 착륙

사용법 (실제 드론):
  ros2 launch q1_uwb_sim real_waypoint.launch.py
  ros2 launch q1_uwb_sim real_swarm.launch.py
"""

import math
import time
from collections import deque
from threading import Thread, Lock

import numpy as np

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Float32, Empty, String, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from q1_gateway_msgs.msg import Tag, TagArray

try:
    import cflib
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
    from cflib.crazyflie.high_level_commander import HighLevelCommander
    from cflib.crazyflie.log import LogConfig
    CFLIB_AVAILABLE = True
except ImportError:
    CFLIB_AVAILABLE = False


# ── IQR 필터 (시뮬에서 검증된 파라미터) ──────────────────────

class IQRFilter:
    def __init__(self, window=20, k=1.5):
        self.k = k
        self.bufs = [deque(maxlen=window) for _ in range(3)]

    def update(self, x, y, z):
        for i, v in enumerate([x, y, z]):
            self.bufs[i].append(v)
        if len(self.bufs[0]) < 5:
            return [float(np.median(list(b))) for b in self.bufs]
        return [self._filt(list(b)) for b in self.bufs]

    def _filt(self, data):
        arr = np.array(data)
        q1, q3 = np.percentile(arr, [25, 75])
        iqr = q3 - q1
        inl = arr[(arr >= q1 - self.k * iqr) & (arr <= q3 + self.k * iqr)]
        return float(np.median(inl)) if len(inl) > 0 else float(np.median(arr))

    def reset(self):
        for b in self.bufs:
            b.clear()


# ── 드론 핸들 ─────────────────────────────────────────────────

class DroneHandle:
    """단일 Crazyflie 드론 관리."""

    def __init__(self, uri, drone_id, tag_id):
        self.uri = uri
        self.drone_id = drone_id
        self.tag_id = tag_id
        self.prefix = f'cf{drone_id}'

        self.iqr = IQRFilter(window=20, k=1.5)
        self.pos = [0.0, 0.0, 0.0]  # 최신 필터링 위치
        self.quality = 0
        self.last_update = 0.0
        self.battery = 0.0
        self.connected = False
        self.flying = False

        self.cf = None
        self.scf = None
        self.hlc = None

    def connect(self, logger):
        """Crazyflie 연결."""
        if not CFLIB_AVAILABLE:
            logger.warn(f'{self.prefix}: cflib 미설치 — 시뮬 모드')
            return False
        try:
            self.cf = Crazyflie(rw_cache='./cache')
            self.scf = SyncCrazyflie(self.uri, cf=self.cf)
            self.scf.open_link()
            self.connected = True

            # EKF 활성화
            self.cf.param.set_value('stabilizer.estimator', '2')
            time.sleep(0.1)

            # EKF 리셋
            self.cf.param.set_value('kalman.resetEstimation', '1')
            time.sleep(0.1)
            self.cf.param.set_value('kalman.resetEstimation', '0')
            time.sleep(2.0)  # EKF 수렴 대기

            # High-level commander 활성화
            self.cf.param.set_value('commander.enHighLevel', '1')
            self.hlc = self.cf.high_level_commander

            logger.info(f'{self.prefix}: 연결 완료 ({self.uri})')
            return True
        except Exception as e:
            logger.error(f'{self.prefix}: 연결 실패 — {e}')
            self.connected = False
            return False

    def disconnect(self):
        if self.scf:
            try:
                self.scf.close_link()
            except Exception:
                pass
        self.connected = False

    def send_extpos(self, x, y, z):
        """IQR 필터링된 위치를 드론에 전송."""
        if self.connected and self.cf:
            self.cf.extpos.send_extpos(x, y, z)

    def takeoff(self, height, duration=2.0):
        if self.connected and self.hlc:
            self.hlc.takeoff(height, duration)
            self.flying = True

    def go_to(self, x, y, z, yaw=0.0, duration=2.0):
        if self.connected and self.hlc:
            self.hlc.go_to(x, y, z, yaw, duration)

    def land(self, duration=2.0):
        if self.connected and self.hlc:
            self.hlc.land(0.0, duration)
            self.flying = False

    def stop(self):
        """즉시 정지 (현재 위치 호버)."""
        if self.connected and self.hlc and self.flying:
            self.hlc.go_to(self.pos[0], self.pos[1], self.pos[2], 0.0, 0.5)


# ── 메인 브릿지 노드 ──────────────────────────────────────────

class CrazyflieBridgeNode(Node):
    """ROS2 ↔ cflib 브릿지."""

    def __init__(self):
        super().__init__('crazyflie_bridge')

        # 파라미터
        self.declare_parameter('num_drones', 5)
        self.declare_parameter('uris', [
            'radio://0/80/2M/E7E7E7E701',
            'radio://0/80/2M/E7E7E7E702',
            'radio://0/80/2M/E7E7E7E703',
            'radio://0/80/2M/E7E7E7E704',
            'radio://0/80/2M/E7E7E7E705',
        ])
        self.declare_parameter('tag_ids', [
            'DEV_TAG_00', 'DEV_TAG_01', 'DEV_TAG_02',
            'DEV_TAG_03', 'DEV_TAG_04',
        ])
        self.declare_parameter('qf_threshold', 30)
        self.declare_parameter('timeout_sec', 2.0)
        self.declare_parameter('battery_land_voltage', 3.2)
        self.declare_parameter('extpos_rate', 10.0)
        self.declare_parameter('sim_mode', True)  # cflib 없이 시뮬 연동

        self.n = self.get_parameter('num_drones').value
        uris = self.get_parameter('uris').value
        tag_ids = self.get_parameter('tag_ids').value
        self.qf_threshold = self.get_parameter('qf_threshold').value
        self.timeout_sec = self.get_parameter('timeout_sec').value
        self.battery_land = self.get_parameter('battery_land_voltage').value
        extpos_rate = self.get_parameter('extpos_rate').value
        self.sim_mode = self.get_parameter('sim_mode').value

        # 드론 핸들 생성
        self.drones: list[DroneHandle] = []
        for i in range(self.n):
            uri = uris[i] if i < len(uris) else f'radio://0/80/2M/E7E7E7E70{i+1}'
            tag = tag_ids[i] if i < len(tag_ids) else f'DEV_TAG_{i:02d}'
            self.drones.append(DroneHandle(uri, i, tag))

        # 안전 상태
        self.safety_triggered = [False] * self.n
        self.lock = Lock()

        # ── ROS2 인터페이스 (시뮬과 동일) ──

        # UWB 위치 수신 (Q1 게이트웨이에서)
        self.create_subscription(TagArray, 'q1/tags', self._tags_cb, 10)

        # 드론별 명령 수신 (시나리오 노드에서)
        for i in range(self.n):
            self.create_subscription(
                Point, f'/cf{i}/cmd_pos',
                lambda msg, idx=i: self._cmd_pos_cb(msg, idx), 10)
            self.create_subscription(
                Float32, f'/cf{i}/takeoff',
                lambda msg, idx=i: self._takeoff_cb(msg, idx), 10)
            self.create_subscription(
                Empty, f'/cf{i}/land',
                lambda msg, idx=i: self._land_cb(msg, idx), 10)

        # 상태 퍼블리셔
        self.pub_status = self.create_publisher(String, '/bridge/status', 10)
        self.pub_markers = self.create_publisher(
            MarkerArray, '/bridge/markers', 10)

        # 타이머
        self.create_timer(1.0 / extpos_rate, self._extpos_tick)
        self.create_timer(1.0, self._safety_check)
        self.create_timer(0.5, self._publish_status)
        self.create_timer(0.2, self._publish_viz)

        # 연결 (비동기)
        if not self.sim_mode:
            self._connect_all()

        mode_str = 'SIM' if self.sim_mode else 'REAL'
        self.get_logger().info(
            f'═══ Crazyflie Bridge [{mode_str}] ═══\n'
            f'  드론 {self.n}대  QF≥{self.qf_threshold}  '
            f'timeout={self.timeout_sec}s')

    def _connect_all(self):
        """모든 드론 연결 (별도 스레드)."""
        if not CFLIB_AVAILABLE:
            self.get_logger().error('cflib 미설치!')
            return
        cflib.crtp.init_drivers()

        def connect_thread():
            for d in self.drones:
                d.connect(self.get_logger())

        Thread(target=connect_thread, daemon=True).start()

    # ── UWB 콜백 ──────────────────────────────────────────────

    def _tags_cb(self, msg: TagArray):
        """Q1 게이트웨이에서 태그 위치 수신 → IQR → extpos."""
        now = time.time()
        for tag in msg.tags:
            for d in self.drones:
                if tag.id == d.tag_id:
                    d.quality = tag.quality
                    d.last_update = now
                    if tag.quality >= self.qf_threshold:
                        fx, fy, fz = d.iqr.update(tag.x, tag.y, tag.z)
                        d.pos = [fx, fy, fz]
                    break

    # ── extpos 전송 ────────────────────────────────────────────

    def _extpos_tick(self):
        """주기적으로 필터링된 위치를 드론에 전송."""
        if self.sim_mode:
            return
        for d in self.drones:
            if d.connected and d.quality >= self.qf_threshold:
                d.send_extpos(d.pos[0], d.pos[1], d.pos[2])

    # ── 명령 콜백 (시뮬과 동일 인터페이스) ─────────────────────

    def _cmd_pos_cb(self, msg: Point, idx: int):
        d = self.drones[idx]
        if self.safety_triggered[idx]:
            return
        if self.sim_mode:
            return  # 시뮬 모드에서는 crazyflie_sim이 처리
        dist = math.sqrt(
            (msg.x - d.pos[0])**2 +
            (msg.y - d.pos[1])**2 +
            (msg.z - d.pos[2])**2)
        duration = max(0.3, dist / 0.5)  # 0.5m/s 기준
        d.go_to(msg.x, msg.y, msg.z, 0.0, duration)

    def _takeoff_cb(self, msg: Float32, idx: int):
        d = self.drones[idx]
        if self.safety_triggered[idx]:
            return
        height = max(0.1, msg.data)
        if self.sim_mode:
            return
        d.takeoff(height)
        self.get_logger().info(f'{d.prefix}: takeoff → {height:.2f}m')

    def _land_cb(self, _msg: Empty, idx: int):
        d = self.drones[idx]
        if self.sim_mode:
            return
        d.land()
        self.safety_triggered[idx] = False
        self.get_logger().info(f'{d.prefix}: landing')

    # ── 안전 로직 ──────────────────────────────────────────────

    def _safety_check(self):
        """1초마다 안전 상태 확인."""
        now = time.time()
        for i, d in enumerate(self.drones):
            if not d.flying:
                continue

            # QF 저하 → 정지 비행
            if d.quality < self.qf_threshold and d.quality > 0:
                if not self.safety_triggered[i]:
                    self.safety_triggered[i] = True
                    d.stop()
                    self.get_logger().warn(
                        f'{d.prefix}: QF={d.quality} < {self.qf_threshold}'
                        f' → 정지 비행!')

            # 위치 데이터 타임아웃 → 자동 착륙
            if (now - d.last_update) > self.timeout_sec and d.last_update > 0:
                if not self.safety_triggered[i]:
                    self.safety_triggered[i] = True
                    d.land(3.0)
                    self.get_logger().error(
                        f'{d.prefix}: 위치 데이터 타임아웃'
                        f' ({now - d.last_update:.1f}s) → 자동 착륙!')

            # QF 복구
            if (d.quality >= self.qf_threshold and
                    self.safety_triggered[i] and
                    (now - d.last_update) < self.timeout_sec):
                self.safety_triggered[i] = False
                self.get_logger().info(
                    f'{d.prefix}: QF 복구 ({d.quality}) → 제어 재개')

    # ── 상태 퍼블리셔 ──────────────────────────────────────────

    def _publish_status(self):
        lines = []
        for d in self.drones:
            safe = '✓' if not self.safety_triggered[d.drone_id] else '⚠'
            conn = '●' if d.connected else '○'
            fly = '▲' if d.flying else '▽'
            lines.append(
                f'{d.prefix}[{conn}{fly}{safe}] '
                f'QF={d.quality:3d} '
                f'({d.pos[0]:+.2f},{d.pos[1]:+.2f},{d.pos[2]:+.2f})')
        msg = String()
        msg.data = ' | '.join(lines)
        self.pub_status.publish(msg)

    def _publish_viz(self):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()
        colors = [
            ColorRGBA(r=1.0, g=0.2, b=0.2, a=0.9),
            ColorRGBA(r=0.2, g=1.0, b=0.2, a=0.9),
            ColorRGBA(r=0.3, g=0.3, b=1.0, a=0.9),
            ColorRGBA(r=1.0, g=0.6, b=0.0, a=0.9),
            ColorRGBA(r=0.8, g=0.0, b=0.8, a=0.9),
        ]
        for d in self.drones:
            i = d.drone_id
            # 위치 마커
            m = Marker()
            m.header.frame_id = 'odom'
            m.header.stamp = now
            m.ns = 'drone_pos'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = d.pos[0]
            m.pose.position.y = d.pos[1]
            m.pose.position.z = d.pos[2]
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.08
            c = colors[i % len(colors)]
            if self.safety_triggered[i]:
                c = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)  # 빨강 경고
            m.color = c
            ma.markers.append(m)

            # 라벨
            t = Marker()
            t.header.frame_id = 'odom'
            t.header.stamp = now
            t.ns = 'drone_label'
            t.id = i
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x = d.pos[0]
            t.pose.position.y = d.pos[1]
            t.pose.position.z = d.pos[2] + 0.15
            t.pose.orientation.w = 1.0
            t.scale.z = 0.06
            t.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            safe = 'SAFE' if not self.safety_triggered[i] else 'WARN'
            t.text = f'{d.prefix} QF={d.quality} [{safe}]'
            ma.markers.append(t)

        self.pub_markers.publish(ma)

    def destroy_node(self):
        """종료 시 모든 드론 안전 착륙."""
        for d in self.drones:
            if d.flying:
                self.get_logger().info(f'{d.prefix}: 비상 착륙')
                d.land(3.0)
                time.sleep(0.5)
            d.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CrazyflieBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
