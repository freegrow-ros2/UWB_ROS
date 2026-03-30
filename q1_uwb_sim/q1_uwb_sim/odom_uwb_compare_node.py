"""
Example 1 – Odom vs UWB Position Comparison.

Subscribes to /odom (dead-reckoning) and q1/tag/pose (UWB estimate),
publishes two nav_msgs/Path messages and a MarkerArray so that both
trajectories can be compared side-by-side in RViz2.

Also periodically logs the drift (Euclidean distance between the two).
"""

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA

from q1_gateway_msgs.msg import Tag


class OdomUwbCompareNode(Node):

    def __init__(self):
        super().__init__('odom_uwb_compare')

        self.declare_parameter('path_frame', 'odom')
        self.declare_parameter('max_path_length', 2000)
        self.declare_parameter('log_interval', 2.0)  # seconds

        self.frame = self.get_parameter('path_frame').value
        self.max_len = self.get_parameter('max_path_length').value
        log_interval = self.get_parameter('log_interval').value

        # Paths
        self.odom_path = Path()
        self.odom_path.header.frame_id = self.frame
        self.uwb_path = Path()
        self.uwb_path.header.frame_id = self.frame

        # Latest positions
        self.odom_x = self.odom_y = 0.0
        self.uwb_x = self.uwb_y = 0.0
        self.odom_ok = self.uwb_ok = False

        # Subscribers
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(Tag, 'q1/tag/pose', self._uwb_cb, 10)

        # Publishers
        self.pub_odom_path = self.create_publisher(Path, 'compare/odom_path', 10)
        self.pub_uwb_path = self.create_publisher(Path, 'compare/uwb_path', 10)
        self.pub_markers = self.create_publisher(MarkerArray, 'compare/markers', 10)

        # Timers
        self.create_timer(0.1, self._publish_paths)   # 10 Hz visual update
        self.create_timer(log_interval, self._log_drift)

        self.get_logger().info('Odom-UWB compare node started')

    # ── callbacks ──────────────────────────────────────────────
    def _odom_cb(self, msg: Odometry):
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        self.odom_ok = True

        ps = PoseStamped()
        ps.header = msg.header
        ps.header.frame_id = self.frame
        ps.pose = msg.pose.pose
        self.odom_path.poses.append(ps)
        if len(self.odom_path.poses) > self.max_len:
            self.odom_path.poses.pop(0)

    def _uwb_cb(self, msg: Tag):
        self.uwb_x = msg.x
        self.uwb_y = msg.y
        self.uwb_ok = True

        ps = PoseStamped()
        ps.header.stamp = msg.stamp
        ps.header.frame_id = self.frame
        ps.pose.position.x = msg.x
        ps.pose.position.y = msg.y
        ps.pose.position.z = msg.z
        ps.pose.orientation.w = 1.0
        self.uwb_path.poses.append(ps)
        if len(self.uwb_path.poses) > self.max_len:
            self.uwb_path.poses.pop(0)

    # ── publishers ─────────────────────────────────────────────
    def _publish_paths(self):
        now = self.get_clock().now().to_msg()
        self.odom_path.header.stamp = now
        self.uwb_path.header.stamp = now
        self.pub_odom_path.publish(self.odom_path)
        self.pub_uwb_path.publish(self.uwb_path)

        if not (self.odom_ok and self.uwb_ok):
            return

        ma = MarkerArray()

        # Odom current position – green sphere
        m_odom = Marker()
        m_odom.header.frame_id = self.frame
        m_odom.header.stamp = now
        m_odom.ns = 'odom'
        m_odom.id = 0
        m_odom.type = Marker.SPHERE
        m_odom.action = Marker.ADD
        m_odom.pose.position.x = self.odom_x
        m_odom.pose.position.y = self.odom_y
        m_odom.pose.position.z = 0.15
        m_odom.pose.orientation.w = 1.0
        m_odom.scale.x = m_odom.scale.y = m_odom.scale.z = 0.2
        m_odom.color = ColorRGBA(r=0.2, g=0.9, b=0.2, a=0.9)
        ma.markers.append(m_odom)

        # UWB current position – blue sphere
        m_uwb = Marker()
        m_uwb.header.frame_id = self.frame
        m_uwb.header.stamp = now
        m_uwb.ns = 'uwb'
        m_uwb.id = 1
        m_uwb.type = Marker.SPHERE
        m_uwb.action = Marker.ADD
        m_uwb.pose.position.x = self.uwb_x
        m_uwb.pose.position.y = self.uwb_y
        m_uwb.pose.position.z = 0.15
        m_uwb.pose.orientation.w = 1.0
        m_uwb.scale.x = m_uwb.scale.y = m_uwb.scale.z = 0.2
        m_uwb.color = ColorRGBA(r=0.2, g=0.4, b=1.0, a=0.9)
        ma.markers.append(m_uwb)

        # Drift line connecting the two
        m_line = Marker()
        m_line.header.frame_id = self.frame
        m_line.header.stamp = now
        m_line.ns = 'drift'
        m_line.id = 2
        m_line.type = Marker.LINE_STRIP
        m_line.action = Marker.ADD
        m_line.scale.x = 0.02
        m_line.color = ColorRGBA(r=1.0, g=0.3, b=0.3, a=0.8)
        m_line.pose.orientation.w = 1.0
        from geometry_msgs.msg import Point
        m_line.points.append(Point(x=self.odom_x, y=self.odom_y, z=0.15))
        m_line.points.append(Point(x=self.uwb_x, y=self.uwb_y, z=0.15))
        ma.markers.append(m_line)

        # Text showing drift distance
        drift = math.hypot(self.odom_x - self.uwb_x, self.odom_y - self.uwb_y)
        m_txt = Marker()
        m_txt.header.frame_id = self.frame
        m_txt.header.stamp = now
        m_txt.ns = 'drift_text'
        m_txt.id = 3
        m_txt.type = Marker.TEXT_VIEW_FACING
        m_txt.action = Marker.ADD
        m_txt.pose.position.x = (self.odom_x + self.uwb_x) / 2.0
        m_txt.pose.position.y = (self.odom_y + self.uwb_y) / 2.0
        m_txt.pose.position.z = 0.4
        m_txt.pose.orientation.w = 1.0
        m_txt.scale.z = 0.12
        m_txt.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        m_txt.text = f'{drift:.3f} m'
        ma.markers.append(m_txt)

        self.pub_markers.publish(ma)

    def _log_drift(self):
        if not (self.odom_ok and self.uwb_ok):
            return
        drift = math.hypot(self.odom_x - self.uwb_x, self.odom_y - self.uwb_y)
        self.get_logger().info(
            f'Odom({self.odom_x:.3f},{self.odom_y:.3f}) '
            f'UWB({self.uwb_x:.3f},{self.uwb_y:.3f}) '
            f'drift={drift:.4f}m')


def main(args=None):
    rclpy.init(args=args)
    node = OdomUwbCompareNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
