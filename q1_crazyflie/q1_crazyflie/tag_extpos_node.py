"""
UWB 태그 위치 → Crazyflie EKF 외부 위치 브릿지 노드.

리스너에서 들어오는 q1/tags(TagArray)를 받아, 설정된 드론 태그만
골라 각 드론의 /cfN/external_position(PointStamped)으로 발행합니다.
crazyflie_driver_node가 이 토픽을 받아 cf.extpos.send_extpos()로
펌웨어 EKF에 주입합니다.

z축 처리:
  - 기본값(use_uwb_z=False): /cfN/odom의 현재 EKF z를 그대로 사용해
    Flow deck ToF 추정값을 보존 (UWB의 z 잡음이 EKF를 흔들지 않음).
  - use_uwb_z=True: 태그 z를 그대로 주입.

토픽:
  Sub: q1/tags (q1_gateway_msgs/TagArray)
       /cfN/odom (nav_msgs/Odometry)  [use_uwb_z=False일 때만]
  Pub: /cfN/external_position (geometry_msgs/PointStamped)  드론별
"""

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry

from q1_gateway_msgs.msg import TagArray


class TagExtposNode(Node):

    def __init__(self):
        super().__init__('tag_extpos')

        # 매핑: tag_ids[i] ↔ cf_names[i]
        self.declare_parameter('tag_ids', ['DR01'])
        self.declare_parameter('cf_names', ['cf0'])
        self.declare_parameter('min_quality', 30)
        self.declare_parameter('max_jump_m', 0.5)
        self.declare_parameter('use_uwb_z', False)
        self.declare_parameter('frame_id', 'world')
        self.declare_parameter('rate_limit_hz', 0.0)  # 0이면 제한 없음

        tag_ids = list(self.get_parameter('tag_ids').get_parameter_value().string_array_value)
        cf_names = list(self.get_parameter('cf_names').get_parameter_value().string_array_value)
        if len(tag_ids) != len(cf_names):
            raise ValueError(
                f'tag_ids({len(tag_ids)})와 cf_names({len(cf_names)}) 길이 불일치')

        self.min_quality = self.get_parameter('min_quality').value
        self.max_jump = self.get_parameter('max_jump_m').value
        self.use_uwb_z = self.get_parameter('use_uwb_z').value
        self._jump_reset_n = 10  # 연속 N회 reject시 anchor 리셋
        self.frame_id = self.get_parameter('frame_id').value
        rate_limit = self.get_parameter('rate_limit_hz').value
        self.min_period = 1.0 / rate_limit if rate_limit > 0.0 else 0.0

        # 드론별 상태
        self.mapping = {}  # tag_id -> dict(cf, pub, prev_xy, last_pub_t, current_z)
        for tag_id, cf_name in zip(tag_ids, cf_names):
            pub = self.create_publisher(
                PointStamped, f'/{cf_name}/external_position', 10)
            self.mapping[tag_id] = {
                'cf': cf_name,
                'pub': pub,
                'prev_xy': None,
                'last_pub_t': 0.0,
                'current_z': 0.0,
                'rx_count': 0,
                'pub_count': 0,
                'consec_rejects': 0,
            }
            if not self.use_uwb_z:
                self.create_subscription(
                    Odometry, f'/{cf_name}/odom',
                    lambda msg, tid=tag_id: self._odom_cb(tid, msg), 10)

        self.create_subscription(TagArray, 'q1/tags', self._tags_cb, 50)
        self.create_timer(5.0, self._stats)

        self.get_logger().info(
            f'tag_extpos 시작 — 매핑: '
            + ', '.join(f'{t}→{m["cf"]}' for t, m in self.mapping.items())
            + f' (use_uwb_z={self.use_uwb_z}, QF≥{self.min_quality})')

    def _odom_cb(self, tag_id: str, msg: Odometry):
        self.mapping[tag_id]['current_z'] = float(msg.pose.pose.position.z)

    def _tags_cb(self, msg: TagArray):
        for tag in msg.tags:
            entry = self.mapping.get(tag.id)
            if entry is None:
                continue
            entry['rx_count'] += 1

            if tag.quality < self.min_quality:
                continue

            x, y = float(tag.x), float(tag.y)

            # 안전망: 리스너 필터를 통과한 이상치 최종 차단
            prev = entry['prev_xy']
            if prev is not None:
                jump = math.hypot(x - prev[0], y - prev[1])
                if jump > self.max_jump:
                    entry['consec_rejects'] += 1
                    if entry['consec_rejects'] >= self._jump_reset_n:
                        self.get_logger().warn(
                            f'[{tag.id}] jump filter reset '
                            f'({entry["consec_rejects"]}회 연속 reject, '
                            f'마지막 jump={jump:.2f}m) — anchor 갱신')
                        entry['prev_xy'] = (x, y)
                        entry['consec_rejects'] = 0
                    continue
            entry['consec_rejects'] = 0
            entry['prev_xy'] = (x, y)

            # rate limit
            now = time.time()
            if self.min_period > 0.0 and (now - entry['last_pub_t']) < self.min_period:
                continue
            entry['last_pub_t'] = now

            # z 결정
            z = float(tag.z) if self.use_uwb_z else entry['current_z']

            out = PointStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = self.frame_id
            out.point.x = x
            out.point.y = y
            out.point.z = z
            entry['pub'].publish(out)
            entry['pub_count'] += 1

    def _stats(self):
        for tag_id, m in self.mapping.items():
            self.get_logger().info(
                f'  {tag_id}→{m["cf"]}: rx={m["rx_count"]} pub={m["pub_count"]}')


def main(args=None):
    rclpy.init(args=args)
    node = TagExtposNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
