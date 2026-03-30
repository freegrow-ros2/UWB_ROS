"""
Human-Tag Simulator.

Simulates a person carrying a UWB Human Tag walking around the room.
Publishes on q1/tags (TagArray) — the SAME topic that mqtt_bridge_node
uses in the real system — so follow_me_node works identically against
both the real Gateway and this simulator.

The person's path can be:
  - 'circle'  : automatic circular movement  (default)
  - 'manual'  : click a point in RViz (Publish Point tool)
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped

from q1_gateway_msgs.msg import Tag, TagArray


class TargetTagSimNode(Node):

    def __init__(self):
        super().__init__('target_tag_sim')

        self.declare_parameter('radius', 2.5)
        self.declare_parameter('center_x', 0.0)
        self.declare_parameter('center_y', 0.0)
        self.declare_parameter('speed', 0.3)       # rad/s
        self.declare_parameter('tag_id', 'HUMAN_01')
        self.declare_parameter('pan_id', '0001')
        self.declare_parameter('gateway_id', 'SIM_GW')
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('mode', 'circle')   # 'circle' or 'manual'

        self.radius = self.get_parameter('radius').value
        self.cx = self.get_parameter('center_x').value
        self.cy = self.get_parameter('center_y').value
        self.speed = self.get_parameter('speed').value
        self.tag_id = self.get_parameter('tag_id').value
        self.pan_id = self.get_parameter('pan_id').value
        self.gateway_id = self.get_parameter('gateway_id').value
        rate = self.get_parameter('publish_rate').value
        self.mode = self.get_parameter('mode').value

        self.angle = 0.0
        self.manual_x = self.cx + self.radius
        self.manual_y = self.cy

        # Publish on q1/tags — same as real mqtt_bridge_node
        self.pub_tags = self.create_publisher(TagArray, 'q1/tags', 10)
        # Also publish PointStamped for RViz visualisation
        self.pub_point = self.create_publisher(
            PointStamped, 'q1/target/point', 10)

        self.create_subscription(
            PointStamped, '/clicked_point', self._clicked_cb, 10)

        self.create_timer(1.0 / rate, self._tick)

        self.get_logger().info(
            f'Human-tag sim started  tag_id={self.tag_id}  '
            f'mode={self.mode}  radius={self.radius}  '
            f'speed={self.speed} rad/s')

    def _clicked_cb(self, msg: PointStamped):
        """Switch to manual mode when user clicks in RViz."""
        self.manual_x = msg.point.x
        self.manual_y = msg.point.y
        self.mode = 'manual'
        self.get_logger().info(
            f'Manual target set: ({self.manual_x:.2f}, {self.manual_y:.2f})')

    def _tick(self):
        now = self.get_clock().now()

        if self.mode == 'circle':
            dt = 1.0 / 10.0
            self.angle += self.speed * dt
            x = self.cx + self.radius * math.cos(self.angle)
            y = self.cy + self.radius * math.sin(self.angle)
        else:
            x = self.manual_x
            y = self.manual_y

        stamp = now.to_msg()

        # --- TagArray (same as mqtt_bridge_node output) ---
        tag = Tag()
        tag.stamp = stamp
        tag.id = self.tag_id
        tag.pan_id = self.pan_id
        tag.x = x
        tag.y = y
        tag.z = 0.0
        tag.quality = 95

        tag_array = TagArray()
        tag_array.gateway_id = self.gateway_id
        tag_array.stamp = stamp
        tag_array.tags.append(tag)
        self.pub_tags.publish(tag_array)

        # --- PointStamped (RViz) ---
        pt = PointStamped()
        pt.header.stamp = stamp
        pt.header.frame_id = 'odom'
        pt.point.x = x
        pt.point.y = y
        pt.point.z = 0.0
        self.pub_point.publish(pt)


def main(args=None):
    rclpy.init(args=args)
    node = TargetTagSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
