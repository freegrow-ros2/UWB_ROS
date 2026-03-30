"""
Example 2 – Dynamic Follow Me (Drone).

Commands a single Crazyflie to follow a person carrying a UWB Human Tag,
maintaining a set horizontal distance and fixed altitude.

Data flow:
  target_tag_sim → q1/tags  (human tag)
  uwb_drone_sim  → q1/tags  (drone tags)
  [this node]    → /cfN/cmd_pos, takeoff, land

Fail-safe:
  - Hovers in place when tag lost (timeout)
  - Hovers when quality factor drops below threshold
  - Limits follow speed to max_speed
"""

import math
import time as pytime

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Float32, Empty, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from q1_gateway_msgs.msg import TagArray


class DroneFollowMeNode(Node):
    """P-controller that drives a drone to follow a human tag."""

    WAIT_TAKEOFF = 0
    FOLLOWING = 1
    FAIL_SAFE = 2

    def __init__(self):
        super().__init__('drone_follow_me')

        # --- Parameters ---
        self.declare_parameter('drone_id', 0)
        self.declare_parameter('drone_tag_id', 'DEV_TAG_00')
        self.declare_parameter('target_tag_id', 'HUMAN_01')
        self.declare_parameter('follow_distance', 1.5)
        self.declare_parameter('follow_height', 1.0)
        self.declare_parameter('distance_tolerance', 0.3)
        self.declare_parameter('max_speed', 0.4)
        self.declare_parameter('kp', 0.8)
        self.declare_parameter('qf_threshold', 30)
        self.declare_parameter('timeout_sec', 2.0)

        self.drone_id = self.get_parameter('drone_id').value
        self.drone_tag = self.get_parameter('drone_tag_id').value
        self.target_tag = self.get_parameter('target_tag_id').value
        self.follow_dist = self.get_parameter('follow_distance').value
        self.follow_h = self.get_parameter('follow_height').value
        self.tolerance = self.get_parameter('distance_tolerance').value
        self.max_speed = self.get_parameter('max_speed').value
        self.kp = self.get_parameter('kp').value
        self.qf_thresh = self.get_parameter('qf_threshold').value
        self.timeout = self.get_parameter('timeout_sec').value

        # State
        self.state = self.WAIT_TAKEOFF

        self.human_x = self.human_y = 0.0
        self.human_qf = 0
        self.last_human_time = 0.0

        self.drone_x = self.drone_y = self.drone_z = 0.0
        self.drone_received = False

        self.takeoff_sent = False

        # --- Subscribers ---
        self.create_subscription(TagArray, 'q1/tags', self._tags_cb, 10)

        # --- Publishers ---
        prefix = f'/cf{self.drone_id}'
        self.pub_cmd = self.create_publisher(Point, f'{prefix}/cmd_pos', 10)
        self.pub_takeoff = self.create_publisher(
            Float32, f'{prefix}/takeoff', 10)
        self.pub_land = self.create_publisher(Empty, f'{prefix}/land', 10)
        self.pub_markers = self.create_publisher(
            MarkerArray, '/drone_follow_me/markers', 10)

        # --- Timers ---
        self.create_timer(0.1, self._control_loop)
        self.create_timer(0.2, self._publish_viz)

        self.get_logger().info(
            f'Drone Follow-Me started  drone=cf{self.drone_id}  '
            f'target={self.target_tag}  dist={self.follow_dist}m  '
            f'height={self.follow_h}m')

    # ── Callbacks ─────────────────────────────────────────────
    def _tags_cb(self, msg: TagArray):
        for tag in msg.tags:
            if tag.id == self.target_tag:
                self.human_x = tag.x
                self.human_y = tag.y
                self.human_qf = tag.quality
                self.last_human_time = pytime.monotonic()
            elif tag.id == self.drone_tag:
                self.drone_x = tag.x
                self.drone_y = tag.y
                self.drone_z = tag.z
                self.drone_received = True

    # ── Control ───────────────────────────────────────────────
    def _control_loop(self):
        now = pytime.monotonic()

        # --- Phase: WAIT_TAKEOFF ---
        if self.state == self.WAIT_TAKEOFF:
            if not self.takeoff_sent:
                msg = Float32()
                msg.data = self.follow_h
                self.pub_takeoff.publish(msg)
                self.takeoff_sent = True
                self.get_logger().info('Takeoff command sent')
                return
            if self.drone_received and self.drone_z > self.follow_h * 0.8:
                self.state = self.FOLLOWING
                self.get_logger().info('Takeoff complete — following')
            return

        # --- Fail-safe checks ---
        if self.last_human_time == 0.0:
            return

        elapsed = now - self.last_human_time
        if elapsed > self.timeout:
            if self.state != self.FAIL_SAFE:
                self.get_logger().warn(
                    f'FAIL-SAFE: tag timeout ({elapsed:.1f}s) — hovering')
                self.state = self.FAIL_SAFE
            return

        if self.human_qf < self.qf_thresh:
            if self.state != self.FAIL_SAFE:
                self.get_logger().warn(
                    f'FAIL-SAFE: low quality (qf={self.human_qf}) — hovering')
                self.state = self.FAIL_SAFE
            return

        if self.state == self.FAIL_SAFE:
            self.get_logger().info('Recovered — resuming follow')
            self.state = self.FOLLOWING

        if not self.drone_received:
            return

        # --- Following logic ---
        dx = self.human_x - self.drone_x
        dy = self.human_y - self.drone_y
        distance = math.hypot(dx, dy)

        if distance < 0.01:
            return

        # Target: maintain follow_dist behind human (on the line drone→human)
        direction_x = dx / distance
        direction_y = dy / distance

        target_x = self.human_x - direction_x * self.follow_dist
        target_y = self.human_y - direction_y * self.follow_dist
        target_z = self.follow_h

        # Distance error
        dist_err = distance - self.follow_dist

        # Only move if outside tolerance
        if abs(dist_err) < self.tolerance:
            return

        # P-control with speed limit
        speed = min(self.max_speed, abs(self.kp * dist_err))
        cmd_x = self.drone_x + direction_x * speed * (1.0 if dist_err > 0 else -1.0)
        cmd_y = self.drone_y + direction_y * speed * (1.0 if dist_err > 0 else -1.0)

        msg = Point()
        msg.x = cmd_x
        msg.y = cmd_y
        msg.z = target_z
        self.pub_cmd.publish(msg)

        self.get_logger().debug(
            f'dist={distance:.2f}m  err={dist_err:.2f}  '
            f'cmd=({cmd_x:.2f},{cmd_y:.2f},{target_z:.2f})')

    # ── Visualization ─────────────────────────────────────────
    def _publish_viz(self):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()

        # Human marker (yellow sphere)
        m = Marker()
        m.header.frame_id = 'odom'
        m.header.stamp = now
        m.ns = 'human'
        m.id = 0
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = self.human_x
        m.pose.position.y = self.human_y
        m.pose.position.z = 0.3
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.3
        m.color = ColorRGBA(r=1.0, g=0.9, b=0.0, a=0.9)
        ma.markers.append(m)

        # Human label
        lbl = Marker()
        lbl.header.frame_id = 'odom'
        lbl.header.stamp = now
        lbl.ns = 'human_label'
        lbl.id = 0
        lbl.type = Marker.TEXT_VIEW_FACING
        lbl.action = Marker.ADD
        lbl.pose.position.x = self.human_x
        lbl.pose.position.y = self.human_y
        lbl.pose.position.z = 0.6
        lbl.pose.orientation.w = 1.0
        lbl.scale.z = 0.12
        lbl.color = ColorRGBA(r=1.0, g=1.0, b=0.6, a=1.0)
        lbl.text = self.target_tag
        ma.markers.append(lbl)

        # Follow distance ring
        ring = Marker()
        ring.header.frame_id = 'odom'
        ring.header.stamp = now
        ring.ns = 'follow_ring'
        ring.id = 0
        ring.type = Marker.CYLINDER
        ring.action = Marker.ADD
        ring.pose.position.x = self.human_x
        ring.pose.position.y = self.human_y
        ring.pose.position.z = self.follow_h
        ring.pose.orientation.w = 1.0
        ring.scale.x = ring.scale.y = 2.0 * self.follow_dist
        ring.scale.z = 0.005
        is_safe = self.state == self.FOLLOWING
        ring.color = ColorRGBA(
            r=0.0 if is_safe else 1.0,
            g=0.8 if is_safe else 0.0,
            b=0.2, a=0.15)
        ma.markers.append(ring)

        # Connection line (drone → human)
        if self.drone_received:
            line = Marker()
            line.header.frame_id = 'odom'
            line.header.stamp = now
            line.ns = 'connection'
            line.id = 0
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD
            line.pose.orientation.w = 1.0
            line.scale.x = 0.01
            line.color = ColorRGBA(r=0.5, g=0.5, b=1.0, a=0.6)
            line.points.append(
                Point(x=self.drone_x, y=self.drone_y, z=self.drone_z))
            line.points.append(
                Point(x=self.human_x, y=self.human_y, z=0.3))
            ma.markers.append(line)

        # Status text
        txt = Marker()
        txt.header.frame_id = 'odom'
        txt.header.stamp = now
        txt.ns = 'status'
        txt.id = 0
        txt.type = Marker.TEXT_VIEW_FACING
        txt.action = Marker.ADD
        txt.pose.position.x = self.drone_x
        txt.pose.position.y = self.drone_y
        txt.pose.position.z = self.drone_z + 0.25
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.1
        txt.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        states = ['TAKEOFF', 'FOLLOWING', 'FAIL-SAFE']
        dist = math.hypot(self.human_x - self.drone_x,
                          self.human_y - self.drone_y)
        txt.text = f'{states[self.state]}  {dist:.2f}m  qf={self.human_qf}'
        ma.markers.append(txt)

        self.pub_markers.publish(ma)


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
