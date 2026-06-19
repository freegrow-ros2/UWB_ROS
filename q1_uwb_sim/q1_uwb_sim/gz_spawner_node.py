"""Gazebo Harmonic 모델 스폰 + (이후) 위치 동기화.

ros_gz_sim create 도구가 silent fail하는 사례 대안. 시작 시 SDF 파일을
읽어 gz EntityFactory create 서비스로 N 인스턴스 스폰하고, 이후엔
/cfN/odom → /world/<world>/set_pose 동기화를 함께 수행.

(gz_pose_sync_node와 통합 가능했으나 분리 유지: 책임 분리.
 spawn 단독으로 쓰고 싶을 때를 위해.)

파라미터:
    world_name (str)   q1_uwb_drone_room
    sdf_path   (str)   /...crazyflie.sdf
    drone_specs (str)  "cf0:-2,-2:0.05;cf1:-1,-2:0.05;..."
    spawn_delay_s (float) 2.0  (gz 서버 부팅 대기)
    set_pose_after_spawn (bool) true (스폰 후 odom 구독 + 동기화)
    rate_limit_hz (float) 50.0
"""

import sys
import threading
import time

if '/usr/lib/python3/dist-packages' not in sys.path:
    sys.path.insert(0, '/usr/lib/python3/dist-packages')

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

try:
    from gz.transport13 import Node as GzNode
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.msgs10.boolean_pb2 import Boolean as GzBoolean
    from gz.msgs10.pose_pb2 import Pose as GzPose
    GZ_OK = True
    GZ_ERR = None
except Exception as e:
    GZ_OK = False
    GZ_ERR = e


def _parse_specs(spec_str):
    """'cf0:-2,-2:0.05;cf1:-1,-2:0.05' → [(name, x, y, z), ...]"""
    out = []
    for piece in (s for s in spec_str.split(';') if s.strip()):
        try:
            name, xy, z = piece.split(':')
            x, y = xy.split(',')
            out.append((name.strip(), float(x), float(y), float(z)))
        except ValueError:
            raise ValueError(f'잘못된 spec 항목: "{piece}"')
    return out


class GzSpawnerNode(Node):
    def __init__(self):
        super().__init__('gz_spawner')

        if not GZ_OK:
            self.get_logger().error(f'gz 바인딩 import 실패: {GZ_ERR}')
            raise RuntimeError('gz import failed')

        self.declare_parameter('world_name', 'q1_uwb_drone_room')
        self.declare_parameter('sdf_path', '')
        self.declare_parameter(
            'drone_specs',
            'cf0:-2.0,-2.0:0.05;cf1:-1.0,-2.0:0.05;'
            'cf2:0.0,-2.0:0.05;cf3:1.0,-2.0:0.05;cf4:2.0,-2.0:0.05')
        self.declare_parameter('spawn_delay_s', 2.0)
        self.declare_parameter('set_pose_after_spawn', True)
        self.declare_parameter('rate_limit_hz', 50.0)
        self.declare_parameter('timeout_ms', 1500)

        self.world = self.get_parameter('world_name').value
        self.sdf_path = self.get_parameter('sdf_path').value
        spec_str = self.get_parameter('drone_specs').value
        self.spawn_delay = float(self.get_parameter('spawn_delay_s').value)
        self.do_sync = bool(self.get_parameter('set_pose_after_spawn').value)
        self.rate_hz = float(self.get_parameter('rate_limit_hz').value)
        self.timeout_ms = int(self.get_parameter('timeout_ms').value)

        self.specs = _parse_specs(spec_str)
        self.create_svc = f'/world/{self.world}/create'
        self.set_pose_svc = f'/world/{self.world}/set_pose'

        self.gz = GzNode()
        self._sdf_text = self._read_sdf()
        self._last_call = {n: 0.0 for (n, _, _, _) in self.specs}
        self._min_period = 1.0 / self.rate_hz if self.rate_hz > 0 else 0.0
        self._lock = threading.Lock()
        self._spawned = False

        # spawn은 별도 스레드에서 (rclpy.spin과 분리)
        threading.Thread(target=self._spawn_then_subscribe, daemon=True).start()

        self.get_logger().info(
            f'gz_spawner 시작 — world={self.world} '
            f'drones={[n for (n,_,_,_) in self.specs]} '
            f'sdf={self.sdf_path}'
        )

    def _read_sdf(self):
        if not self.sdf_path:
            raise RuntimeError('sdf_path 파라미터 비어 있음')
        with open(self.sdf_path, 'r') as f:
            return f.read()

    def _spawn_one(self, name, x, y, z):
        req = EntityFactory()
        req.name = name
        # sdf 인라인 (sdf_filename 대신 sdf 필드)
        req.sdf = self._sdf_text
        req.pose.position.x = x
        req.pose.position.y = y
        req.pose.position.z = z
        req.pose.orientation.w = 1.0

        rep = GzBoolean()
        ok, result = self.gz.request(
            self.create_svc, req, EntityFactory, GzBoolean, self.timeout_ms)
        if not ok:
            self.get_logger().warn(f'spawn timeout: {name}')
            return False
        if not result.data:
            self.get_logger().warn(f'spawn 거부: {name}')
            return False
        self.get_logger().info(
            f'  spawned {name} @ ({x:.2f}, {y:.2f}, {z:.2f})')
        return True

    def _spawn_then_subscribe(self):
        # gz 서버가 완전히 뜰 때까지 대기
        time.sleep(self.spawn_delay)

        ok_count = 0
        for (name, x, y, z) in self.specs:
            if self._spawn_one(name, x, y, z):
                ok_count += 1
            time.sleep(0.05)  # 서비스 부담 줄이기

        self.get_logger().info(
            f'스폰 완료: {ok_count}/{len(self.specs)} 성공')
        self._spawned = True

        if self.do_sync:
            for (name, _, _, _) in self.specs:
                topic = f'/{name}/odom'
                self.create_subscription(
                    Odometry, topic,
                    lambda msg, n=name: self._on_odom(n, msg), 10)
            self.get_logger().info('Pose 동기화 구독 시작')

    def _on_odom(self, name: str, msg: Odometry):
        if not self._spawned:
            return
        now = time.monotonic()
        with self._lock:
            if (now - self._last_call[name]) < self._min_period:
                return
            self._last_call[name] = now

        req = GzPose()
        req.name = name
        req.position.x = msg.pose.pose.position.x
        req.position.y = msg.pose.pose.position.y
        req.position.z = msg.pose.pose.position.z
        req.orientation.x = msg.pose.pose.orientation.x
        req.orientation.y = msg.pose.pose.orientation.y
        req.orientation.z = msg.pose.pose.orientation.z
        req.orientation.w = (
            msg.pose.pose.orientation.w
            if msg.pose.pose.orientation.w != 0.0 else 1.0)

        rep = GzBoolean()
        ok, result = self.gz.request(
            self.set_pose_svc, req, GzPose, GzBoolean, 200)
        if not ok or not result.data:
            self.get_logger().warn(
                f'set_pose 실패 name={name} ok={ok} data={result.data}',
                throttle_duration_sec=2.0)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = GzSpawnerNode()
    except (RuntimeError, ValueError) as e:
        print(f'gz_spawner init 실패: {e}', file=sys.stderr)
        rclpy.shutdown()
        return
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
