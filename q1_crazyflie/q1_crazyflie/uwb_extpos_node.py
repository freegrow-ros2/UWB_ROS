"""
UWB → Crazyflie 외부 위치 브릿지 노드.

UWB 태그 위치(q1/tag/pose)를 받아서 crazyswarm2의 /poses 토픽
(NamedPoseArray)으로 변환하여 Crazyflie Kalman 필터에 피드합니다.

이 노드가 동작하면 crazyswarm2의 high-level commander
(takeoff/land/go_to)가 정상 작동합니다.

사용법:
  1. UWB 앵커 설치 + 태그를 드론에 부착
  2. serial_tag_node 실행 (q1/tag/pose 발행)
  3. 이 노드 실행 (q1/tag/pose → /poses 변환)
  4. crazyswarm2 서버 실행 (cflib backend)
  5. takeoff/land/go_to 명령
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.duration import Duration

from q1_gateway_msgs.msg import Tag, TagArray
from motion_capture_tracking_interfaces.msg import NamedPoseArray, NamedPose
from crazyflie_interfaces.srv import Land
from geometry_msgs.msg import Pose

from math import nan
import time as _time


class UwbExtposNode(Node):

    def __init__(self):
        super().__init__('uwb_extpos')

        # 파라미터
        self.declare_parameter('drone_name', 'cf0')
        self.declare_parameter('tag_id', '')  # 빈 문자열이면 첫 번째 태그 사용
        self.declare_parameter('min_quality', 30)  # QF 최소값 (이하 무시)
        self.declare_parameter('use_gateway', False)  # True면 q1/tags(TagArray) 사용

        self.declare_parameter('alpha', 0.3)  # 저역통과 필터 (0~1, 낮을수록 스무딩 강함)
        # Flow deck v2가 ToF로 z를 측정하므로 기본값은 False (UWB z 무시).
        # UWB 앵커 z 측량이 정확하고 천장 근처까지 비행해야 한다면 True로.
        self.declare_parameter('use_uwb_z', False)
        self.declare_parameter('uwb_timeout', 1.0)  # UWB 데이터 타임아웃 (초)

        self.drone_name = self.get_parameter('drone_name').value
        self.tag_id = self.get_parameter('tag_id').value
        self.min_quality = self.get_parameter('min_quality').value
        self.use_gateway = self.get_parameter('use_gateway').value
        self.alpha = self.get_parameter('alpha').value
        self.use_uwb_z = self.get_parameter('use_uwb_z').value
        self.uwb_timeout = self.get_parameter('uwb_timeout').value

        # 저역통과 필터 상태
        self.filtered_x = None
        self.filtered_y = None
        self.filtered_z = None

        # UWB 타임아웃 감지
        self.last_uwb_time = _time.time()
        self.landing_triggered = False
        self.land_client = self.create_client(Land, f'/{self.drone_name}/land')

        # /poses 퍼블리셔 (crazyswarm2 QoS와 일치시켜야 함)
        poses_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            deadline=Duration(seconds=0, nanoseconds=int(1e9 / 100.0)))
        self.poses_pub = self.create_publisher(NamedPoseArray, '/poses', poses_qos)

        # UWB 구독
        if self.use_gateway:
            self.create_subscription(TagArray, 'q1/tags', self._tags_cb, 10)
            self.get_logger().info(
                f'게이트웨이 모드: q1/tags -> /poses (드론: {self.drone_name})')
        else:
            self.create_subscription(Tag, 'q1/tag/pose', self._tag_cb, 10)
            self.get_logger().info(
                f'시리얼 모드: q1/tag/pose -> /poses (드론: {self.drone_name})')

        self.count = 0

        # 타임아웃 체크 타이머 (1Hz)
        self.create_timer(0.5, self._check_timeout)

    def _check_timeout(self):
        """UWB 데이터 타임아웃 → 비상 착륙."""
        if self.landing_triggered:
            return
        elapsed = _time.time() - self.last_uwb_time
        if self.count > 50 and elapsed > self.uwb_timeout:
            self.get_logger().error(
                f'[{self.drone_name}] UWB 데이터 끊김 ({elapsed:.1f}초) → 비상 착륙!')
            self.landing_triggered = True
            self._emergency_land()

    def _emergency_land(self):
        """비상 착륙 서비스 호출."""
        if not self.land_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('Land 서비스 없음!')
            return
        req = Land.Request()
        req.height = 0.0
        req.duration.sec = 2
        req.duration.nanosec = 0
        self.land_client.call_async(req)
        self.get_logger().warn(f'[{self.drone_name}] 비상 착륙 명령 전송')

    def _tag_cb(self, msg: Tag):
        """단일 태그 (serial_tag_node)."""
        if self.tag_id and msg.id != self.tag_id:
            return
        if msg.quality < self.min_quality:
            return
        self.last_uwb_time = _time.time()
        self.landing_triggered = False
        self._publish_pose(msg.x, msg.y, msg.z)

    def _tags_cb(self, msg: TagArray):
        """다중 태그 (mqtt_bridge_node)."""
        for tag in msg.tags:
            if self.tag_id and tag.id != self.tag_id:
                continue
            if tag.quality < self.min_quality:
                continue
            self._publish_pose(tag.x, tag.y, tag.z)
            break  # 첫 매칭 태그만

    def _publish_pose(self, x: float, y: float, z: float):
        """저역통과 필터 적용 후 /poses에 발행."""
        # z축: UWB 사용 안 하면 0 고정 (Flow deck ToF가 고도 담당).
        # crazyswarm2의 extPosStdDev로 가중되며, z=0이라도 EKF는
        # Flow deck 측정값을 우선 신뢰합니다.
        if not self.use_uwb_z:
            z = 0.0

        a = self.alpha
        if self.filtered_x is None:
            self.filtered_x = x
            self.filtered_y = y
            self.filtered_z = z
        else:
            self.filtered_x = a * x + (1.0 - a) * self.filtered_x
            self.filtered_y = a * y + (1.0 - a) * self.filtered_y
            self.filtered_z = a * z + (1.0 - a) * self.filtered_z

        msg = NamedPoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'

        pose = NamedPose()
        pose.name = self.drone_name
        pose.pose.position.x = self.filtered_x
        pose.pose.position.y = self.filtered_y
        pose.pose.position.z = self.filtered_z
        # orientation은 NaN으로 → crazyswarm2가 extpos(위치만) 사용
        pose.pose.orientation.x = nan
        pose.pose.orientation.y = nan
        pose.pose.orientation.z = nan
        pose.pose.orientation.w = nan

        msg.poses.append(pose)
        self.poses_pub.publish(msg)

        self.count += 1
        if self.count % 100 == 0:
            self.get_logger().info(
                f'[{self.drone_name}] extpos: ({x:.2f}, {y:.2f}, {z:.2f}) '
                f'[{self.count}회 전송]')


def main(args=None):
    rclpy.init(args=args)
    node = UwbExtposNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
