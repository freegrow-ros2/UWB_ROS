"""ROS2 /cfN/odom → Gazebo Harmonic /world/<world>/set_pose.

Crazyflie Python 시뮬(`crazyflie_sim_node`)이 자체 동역학으로 발행하는
/cfN/odom을 받아서 Gazebo SDF 모델 위치/자세를 텔레포트시킵니다.

* 모델은 사전에 spawn돼 있어야 함 (이름은 `cf{i}` 형식).
* 위치 동기화는 odom 콜백마다(또는 `rate_limit_hz`로 제한) 호출.
* Gazebo Transport Python 바인딩 사용 (서브프로세스 X → 빠름).

파라미터:
    world_name (str)      'q1_uwb_drone_room'
    drone_names (str[])   ['cf0', 'cf1', 'cf2', 'cf3', 'cf4']
    rate_limit_hz (float) 50.0  (drone당 set_pose 호출 상한)
    timeout_ms (int)      300   (서비스 호출 타임아웃)
"""

import os
import sys
import time
import threading

# Gazebo Python 바인딩이 dist-packages에 있을 수 있어 명시적 경로 추가.
if '/usr/lib/python3/dist-packages' not in sys.path:
    sys.path.insert(0, '/usr/lib/python3/dist-packages')

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

try:
    from gz.transport13 import Node as GzNode
    from gz.msgs10.pose_pb2 import Pose as GzPose
    from gz.msgs10.boolean_pb2 import Boolean as GzBoolean
    GZ_OK = True
    GZ_ERR = None
except Exception as e:  # pragma: no cover
    GZ_OK = False
    GZ_ERR = e


class GzPoseSyncNode(Node):
    def __init__(self):
        super().__init__('gz_pose_sync')

        if not GZ_OK:
            self.get_logger().error(
                f'gz Python 바인딩 import 실패: {GZ_ERR}. '
                'apt install python3-gz-transport13 python3-gz-msgs10 확인하세요.')
            raise RuntimeError('gz import failed')

        self.declare_parameter('world_name', 'q1_uwb_drone_room')
        self.declare_parameter(
            'drone_names', ['cf0', 'cf1', 'cf2', 'cf3', 'cf4'])
        self.declare_parameter('rate_limit_hz', 50.0)
        self.declare_parameter('timeout_ms', 300)

        self.world = self.get_parameter('world_name').value
        self.drones = list(self.get_parameter('drone_names').value)
        self.rate_limit_hz = float(self.get_parameter('rate_limit_hz').value)
        self.timeout_ms = int(self.get_parameter('timeout_ms').value)

        self.service = f'/world/{self.world}/set_pose'
        self.gz_node = GzNode()

        self._last_call = {name: 0.0 for name in self.drones}
        self._min_period = (
            1.0 / self.rate_limit_hz if self.rate_limit_hz > 0 else 0.0)
        self._lock = threading.Lock()

        for name in self.drones:
            topic = f'/{name}/odom'
            self.create_subscription(
                Odometry, topic,
                lambda msg, n=name: self._on_odom(n, msg), 10)

        self.get_logger().info(
            f'gz_pose_sync 시작 — world={self.world} '
            f'drones={self.drones} rate≤{self.rate_limit_hz}Hz '
            f'service={self.service}'
        )

    def _on_odom(self, name: str, msg: Odometry):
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

        # gz.transport는 동기 호출이 다소 느릴 수 있으니 fire-and-forget로.
        # request() 동기인 상태로도 Python 바인딩에서 ~수 ms이면 충분.
        rep = GzBoolean()
        ok, result = self.gz_node.request(
            self.service, req, GzPose, GzBoolean, self.timeout_ms)
        if not ok:
            self.get_logger().warn(
                f'set_pose 실패 (timeout) name={name}',
                throttle_duration_sec=2.0)
            return
        if not result.data:
            self.get_logger().warn(
                f'set_pose 거부됨 name={name} (모델 없음?)',
                throttle_duration_sec=2.0)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = GzPoseSyncNode()
    except RuntimeError:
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
