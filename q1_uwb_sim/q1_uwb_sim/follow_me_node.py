"""
Example 2 – Follow Me.

Drives the robot to maintain a target distance from a person carrying
a UWB Human Tag.

Data flow (real system):
  Person (Human Tag) → Anchors → Gateway → MQTT
    → mqtt_bridge_node → q1/tags (TagArray)

Data flow (simulation):
  target_tag_sim → q1/tags (TagArray)

This node subscribes to q1/tags, filters by target_tag_id,
and uses /odom for the robot's own position.

Fail-safe:
  - Stops immediately when quality factor drops below threshold.
  - Stops if no tag data received within timeout period.
"""

import math
import time as pytime

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA

from q1_gateway_msgs.msg import TagArray


class FollowMeNode(Node):

    def __init__(self):
        super().__init__('follow_me')

        # Parameters
        self.declare_parameter('target_tag_id', 'HUMAN_01')
        self.declare_parameter('target_distance', 1.0)
        self.declare_parameter('distance_tolerance', 1.0)
        self.declare_parameter('qf_threshold', 30)
        self.declare_parameter('timeout_sec', 2.0)
        self.declare_parameter('max_linear_vel', 0.3)
        self.declare_parameter('max_angular_vel', 1.0)
        self.declare_parameter('kp_linear', 0.5)
        self.declare_parameter('kp_angular', 1.5)

        self.target_tag_id = self.get_parameter('target_tag_id').value
        self.target_dist = self.get_parameter('target_distance').value
        self.tolerance = self.get_parameter('distance_tolerance').value
        self.qf_thresh = self.get_parameter('qf_threshold').value
        self.timeout = self.get_parameter('timeout_sec').value
        self.max_lin = self.get_parameter('max_linear_vel').value
        self.max_ang = self.get_parameter('max_angular_vel').value
        self.kp_lin = self.get_parameter('kp_linear').value
        self.kp_ang = self.get_parameter('kp_angular').value

        # State
        self.target_x = self.target_y = 0.0
        self.target_qf = 0
        self.last_tag_time = 0.0

        self.robot_x = self.robot_y = self.robot_yaw = 0.0
        self.odom_ok = False

        self.stopped = False

        # Subscribe to q1/tags (TagArray) — same topic as real Gateway
        self.create_subscription(TagArray, 'q1/tags', self._tags_cb, 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)

        # Publishers
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_markers = self.create_publisher(
            MarkerArray, 'follow_me/markers', 10)

        # Control loop at 10 Hz
        self.create_timer(0.1, self._control_loop)

        self.get_logger().info(
            f'Follow-Me started  target_tag={self.target_tag_id}  '
            f'target_dist={self.target_dist}m  '
            f'tolerance=+/-{self.tolerance}m  qf_thresh={self.qf_thresh}')

    # ── callbacks ──────────────────────────────────────────────
    def _tags_cb(self, msg: TagArray):
        """Extract the target person's tag from the TagArray."""
        for tag in msg.tags:
            if tag.id == self.target_tag_id:
                self.target_x = tag.x
                self.target_y = tag.y
                self.target_qf = tag.quality
                self.last_tag_time = pytime.monotonic()
                return

    def _odom_cb(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.robot_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom_ok = True

    # ── control ────────────────────────────────────────────────
    def _control_loop(self):
        cmd = Twist()
        now = pytime.monotonic()

        # --- Fail-safe: no data ---
        if self.last_tag_time == 0.0:
            self.pub_cmd.publish(cmd)
            return

        elapsed = now - self.last_tag_time
        if elapsed > self.timeout:
            if not self.stopped:
                self.get_logger().warn(
                    f'FAIL-SAFE: tag timeout ({elapsed:.1f}s > {self.timeout}s) '
                    f'– stopping')
                self.stopped = True
            self.pub_cmd.publish(cmd)
            self._publish_vis(0.0, True)
            return

        # --- Fail-safe: low quality ---
        if self.target_qf < self.qf_thresh:
            if not self.stopped:
                self.get_logger().warn(
                    f'FAIL-SAFE: quality too low (qf={self.target_qf} '
                    f'< {self.qf_thresh}) – stopping')
                self.stopped = True
            self.pub_cmd.publish(cmd)
            self._publish_vis(0.0, True)
            return

        if not self.odom_ok:
            self.pub_cmd.publish(cmd)
            return

        self.stopped = False

        # --- Compute distance & heading to target ---
        dx = self.target_x - self.robot_x
        dy = self.target_y - self.robot_y
        distance = math.hypot(dx, dy)
        bearing = math.atan2(dy, dx)
        heading_err = self._normalize(bearing - self.robot_yaw)

        # --- Distance error ---
        dist_err = distance - self.target_dist

        # --- Angular control: always face target ---
        cmd.angular.z = self._clamp(
            self.kp_ang * heading_err, -self.max_ang, self.max_ang)

        # --- Linear control: move only outside tolerance band ---
        if abs(dist_err) > self.tolerance:
            if abs(heading_err) < math.pi / 2.0:
                cmd.linear.x = self._clamp(
                    self.kp_lin * dist_err, -self.max_lin, self.max_lin)
            else:
                cmd.linear.x = 0.0
        else:
            cmd.linear.x = 0.0

        self.pub_cmd.publish(cmd)
        self._publish_vis(distance, False)

        self.get_logger().debug(
            f'dist={distance:.2f}m  err={dist_err:.2f}  '
            f'lin={cmd.linear.x:.2f}  ang={cmd.angular.z:.2f}  '
            f'qf={self.target_qf}')

    # ── helpers ────────────────────────────────────────────────
    @staticmethod
    def _normalize(angle):
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle

    @staticmethod
    def _clamp(v, lo, hi):
        return max(lo, min(hi, v))

    def _publish_vis(self, distance, is_stopped):
        """Publish markers: target sphere, distance ring, status."""
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()

        # Target position – yellow sphere (person)
        m = Marker()
        m.header.frame_id = 'odom'
        m.header.stamp = now
        m.ns = 'target'
        m.id = 0
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = self.target_x
        m.pose.position.y = self.target_y
        m.pose.position.z = 0.3
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.25
        m.color = ColorRGBA(r=1.0, g=0.9, b=0.0, a=0.9)
        ma.markers.append(m)

        # Target label
        lbl = Marker()
        lbl.header.frame_id = 'odom'
        lbl.header.stamp = now
        lbl.ns = 'target_label'
        lbl.id = 0
        lbl.type = Marker.TEXT_VIEW_FACING
        lbl.action = Marker.ADD
        lbl.pose.position.x = self.target_x
        lbl.pose.position.y = self.target_y
        lbl.pose.position.z = 0.55
        lbl.pose.orientation.w = 1.0
        lbl.scale.z = 0.12
        lbl.color = ColorRGBA(r=1.0, g=1.0, b=0.6, a=1.0)
        lbl.text = self.target_tag_id
        ma.markers.append(lbl)

        # Tolerance ring around target
        ring = Marker()
        ring.header.frame_id = 'odom'
        ring.header.stamp = now
        ring.ns = 'ring'
        ring.id = 1
        ring.type = Marker.CYLINDER
        ring.action = Marker.ADD
        ring.pose.position.x = self.target_x
        ring.pose.position.y = self.target_y
        ring.pose.position.z = 0.01
        ring.pose.orientation.w = 1.0
        diameter = 2.0 * (self.target_dist + self.tolerance)
        ring.scale.x = ring.scale.y = diameter
        ring.scale.z = 0.005
        if is_stopped:
            ring.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.25)
        else:
            ring.color = ColorRGBA(r=0.0, g=0.8, b=0.2, a=0.15)
        ma.markers.append(ring)

        # Status text
        txt = Marker()
        txt.header.frame_id = 'odom'
        txt.header.stamp = now
        txt.ns = 'info'
        txt.id = 2
        txt.type = Marker.TEXT_VIEW_FACING
        txt.action = Marker.ADD
        txt.pose.position.x = self.target_x
        txt.pose.position.y = self.target_y
        txt.pose.position.z = 0.75
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.15
        txt.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        status = 'STOPPED' if is_stopped else 'TRACKING'
        txt.text = f'{status}  {distance:.2f}m  qf={self.target_qf}'
        ma.markers.append(txt)

        self.pub_markers.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = FollowMeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
