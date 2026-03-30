"""
AGV Geofence Node – Virtual Zone Control for Spatial Management.

Monitors the AGV's UWB position against rectangular zones defined in YAML.
Demonstrates spatial management infrastructure for AGV operations.

Zone types and actions:
  - "forbidden"  → immediate STOP (zero cmd_vel override)
  - "slowdown"   → scale cmd_vel by speed_limit factor (0.0–1.0)
  - "warn"       → publish alert, no motion change
  - "allowed"    → informational only (e.g. charging station)

Events published on geofence/alerts (std_msgs/String):
  - ENTER / EXIT events with zone name and type
  - STOP events for forbidden zones

Visualization published as MarkerArray on geofence/zones for RViz2.
"""

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, Point
from std_msgs.msg import String, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from q1_gateway_msgs.msg import Tag


class Zone:
    __slots__ = ('name', 'type', 'x_min', 'x_max', 'y_min', 'y_max',
                 'speed_limit', 'label', 'inside')

    def __init__(self, name, ztype, x_min, x_max, y_min, y_max,
                 speed_limit=1.0, label=''):
        self.name = name
        self.type = ztype
        self.x_min = x_min
        self.x_max = x_max
        self.y_min = y_min
        self.y_max = y_max
        self.speed_limit = speed_limit
        self.label = label or name
        self.inside = False

    def contains(self, x, y):
        return (self.x_min <= x <= self.x_max and
                self.y_min <= y <= self.y_max)


class AgvGeofenceNode(Node):

    def __init__(self):
        super().__init__('geofence_node')

        self.declare_parameter('check_rate', 10.0)
        self.declare_parameter('zone_names', ['danger_zone'])

        zone_names = self.get_parameter('zone_names').value
        check_rate = self.get_parameter('check_rate').value

        # Load zones from parameters
        self.zones: list[Zone] = []
        for name in zone_names:
            self.declare_parameter(f'{name}.type', 'forbidden')
            self.declare_parameter(f'{name}.x_min', 0.0)
            self.declare_parameter(f'{name}.x_max', 1.0)
            self.declare_parameter(f'{name}.y_min', 0.0)
            self.declare_parameter(f'{name}.y_max', 1.0)
            self.declare_parameter(f'{name}.speed_limit', 1.0)
            self.declare_parameter(f'{name}.label', name)

            z = Zone(
                name=name,
                ztype=self.get_parameter(f'{name}.type').value,
                x_min=self.get_parameter(f'{name}.x_min').value,
                x_max=self.get_parameter(f'{name}.x_max').value,
                y_min=self.get_parameter(f'{name}.y_min').value,
                y_max=self.get_parameter(f'{name}.y_max').value,
                speed_limit=self.get_parameter(f'{name}.speed_limit').value,
                label=self.get_parameter(f'{name}.label').value,
            )
            self.zones.append(z)
            self.get_logger().info(
                f'Zone [{z.label}] type={z.type}  '
                f'({z.x_min},{z.y_min})-({z.x_max},{z.y_max})  '
                f'speed_limit={z.speed_limit}')

        # State
        self.tag_x = self.tag_y = 0.0
        self.tag_ok = False
        self.robot_x = self.robot_y = self.robot_yaw = 0.0
        self.in_forbidden = False
        self.active_speed_limit = 1.0  # current effective speed limit

        # Subscribers
        self.create_subscription(Tag, 'q1/tag/pose', self._tag_cb, 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel_input', self._cmd_vel_cb, 10)

        # Publishers
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_alert = self.create_publisher(String, 'geofence/alerts', 10)
        self.pub_markers = self.create_publisher(
            MarkerArray, 'geofence/zones', 10)
        self.pub_status = self.create_publisher(String, 'geofence/status', 10)

        # Timers
        self.create_timer(1.0 / check_rate, self._check)
        self.create_timer(0.2, self._publish_markers)
        self.create_timer(1.0, self._publish_status)

        self.get_logger().info(
            f'AGV Geofence started with {len(self.zones)} zone(s)\n'
            f'  Drive with: ros2 run teleop_twist_keyboard '
            f'teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_input')

    # ── Callbacks ─────────────────────────────────────────────

    def _tag_cb(self, msg: Tag):
        self.tag_x = msg.x
        self.tag_y = msg.y
        self.tag_ok = True

    def _odom_cb(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.robot_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _cmd_vel_cb(self, msg: Twist):
        """Intercept cmd_vel_input and apply geofence speed limits."""
        out = Twist()

        if self.in_forbidden:
            # Hard stop — override everything
            self.pub_cmd.publish(out)
            return

        # Apply slowdown factor
        out.linear.x = msg.linear.x * self.active_speed_limit
        out.linear.y = msg.linear.y * self.active_speed_limit
        out.angular.z = msg.angular.z * self.active_speed_limit
        self.pub_cmd.publish(out)

    # ── Zone Check ────────────────────────────────────────────

    def _check(self):
        if not self.tag_ok:
            return

        self.in_forbidden = False
        min_speed_limit = 1.0

        for z in self.zones:
            was_inside = z.inside
            z.inside = z.contains(self.tag_x, self.tag_y)

            # ── Entry event ──
            if z.inside and not was_inside:
                self._send_alert(f'ENTER {z.type.upper()} [{z.label}]')

                if z.type == 'forbidden':
                    self.get_logger().error(
                        f'FORBIDDEN [{z.label}] - EMERGENCY STOP')
                    self.pub_cmd.publish(Twist())
                elif z.type == 'slowdown':
                    self.get_logger().warn(
                        f'SLOWDOWN [{z.label}] - speed limit '
                        f'{z.speed_limit*100:.0f}%')
                elif z.type == 'warn':
                    self.get_logger().warn(f'WARNING [{z.label}]')
                else:
                    self.get_logger().info(f'ENTERED [{z.label}]')

            # ── While inside ──
            if z.inside:
                if z.type == 'forbidden':
                    self.in_forbidden = True
                    self.pub_cmd.publish(Twist())
                elif z.type == 'slowdown':
                    min_speed_limit = min(min_speed_limit, z.speed_limit)

            # ── Exit event ──
            if not z.inside and was_inside:
                self._send_alert(f'EXIT {z.type.upper()} [{z.label}]')
                if z.type == 'forbidden':
                    self.get_logger().info(
                        f'Exited forbidden [{z.label}] - motion restored')
                elif z.type == 'slowdown':
                    self.get_logger().info(
                        f'Exited slowdown [{z.label}] - speed restored')

        self.active_speed_limit = min_speed_limit

    def _send_alert(self, text):
        alert = String()
        alert.data = text
        self.pub_alert.publish(alert)

    # ── Status ────────────────────────────────────────────────

    def _publish_status(self):
        if not self.tag_ok:
            return
        inside_zones = [z.label for z in self.zones if z.inside]
        status = String()
        if self.in_forbidden:
            status.data = f'STOPPED | zones: {inside_zones}'
        elif self.active_speed_limit < 1.0:
            status.data = (f'SLOWDOWN {self.active_speed_limit*100:.0f}% '
                           f'| zones: {inside_zones}')
        else:
            status.data = f'NORMAL | zones: {inside_zones}'
        self.pub_status.publish(status)
        self.get_logger().info(status.data)

    # ── Visualization ─────────────────────────────────────────

    def _publish_markers(self):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()

        for i, z in enumerate(self.zones):
            cx = (z.x_min + z.x_max) / 2.0
            cy = (z.y_min + z.y_max) / 2.0
            sx = z.x_max - z.x_min
            sy = z.y_max - z.y_min

            base_color, active_color, border_color = self._zone_colors(z.type)

            # Zone fill
            m = Marker()
            m.header.frame_id = 'odom'
            m.header.stamp = now
            m.ns = 'zone_area'
            m.id = i
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = cx
            m.pose.position.y = cy
            m.pose.position.z = 0.01
            m.pose.orientation.w = 1.0
            m.scale.x = sx
            m.scale.y = sy
            m.scale.z = 0.02
            m.color = active_color if z.inside else base_color
            ma.markers.append(m)

            # Zone border
            border = Marker()
            border.header.frame_id = 'odom'
            border.header.stamp = now
            border.ns = 'zone_border'
            border.id = i
            border.type = Marker.LINE_STRIP
            border.action = Marker.ADD
            border.scale.x = 0.04
            border.pose.orientation.w = 1.0
            border.color = border_color
            border.points = [
                Point(x=z.x_min, y=z.y_min, z=0.02),
                Point(x=z.x_max, y=z.y_min, z=0.02),
                Point(x=z.x_max, y=z.y_max, z=0.02),
                Point(x=z.x_min, y=z.y_max, z=0.02),
                Point(x=z.x_min, y=z.y_min, z=0.02),
            ]
            ma.markers.append(border)

            # Zone label
            lbl = Marker()
            lbl.header.frame_id = 'odom'
            lbl.header.stamp = now
            lbl.ns = 'zone_label'
            lbl.id = i
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = cx
            lbl.pose.position.y = cy
            lbl.pose.position.z = 0.35
            lbl.pose.orientation.w = 1.0
            lbl.scale.z = 0.18
            lbl.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            status_str = ''
            if z.inside:
                if z.type == 'forbidden':
                    status_str = ' [STOPPED]'
                elif z.type == 'slowdown':
                    status_str = f' [SLOW {z.speed_limit*100:.0f}%]'
                else:
                    status_str = ' [INSIDE]'
            lbl.text = f'{z.label}{status_str}'
            ma.markers.append(lbl)

        # Robot position marker (UWB estimated)
        if self.tag_ok:
            robot_m = Marker()
            robot_m.header.frame_id = 'odom'
            robot_m.header.stamp = now
            robot_m.ns = 'robot_pos'
            robot_m.id = 0
            robot_m.type = Marker.CYLINDER
            robot_m.action = Marker.ADD
            robot_m.pose.position.x = self.tag_x
            robot_m.pose.position.y = self.tag_y
            robot_m.pose.position.z = 0.05
            robot_m.pose.orientation.w = 1.0
            robot_m.scale.x = robot_m.scale.y = 0.2
            robot_m.scale.z = 0.1
            if self.in_forbidden:
                robot_m.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.9)
            elif self.active_speed_limit < 1.0:
                robot_m.color = ColorRGBA(r=1.0, g=0.7, b=0.0, a=0.9)
            else:
                robot_m.color = ColorRGBA(r=0.0, g=0.8, b=1.0, a=0.9)
            ma.markers.append(robot_m)

            # Robot status text
            rtxt = Marker()
            rtxt.header.frame_id = 'odom'
            rtxt.header.stamp = now
            rtxt.ns = 'robot_status'
            rtxt.id = 0
            rtxt.type = Marker.TEXT_VIEW_FACING
            rtxt.action = Marker.ADD
            rtxt.pose.position.x = self.tag_x
            rtxt.pose.position.y = self.tag_y
            rtxt.pose.position.z = 0.5
            rtxt.pose.orientation.w = 1.0
            rtxt.scale.z = 0.15
            rtxt.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            if self.in_forbidden:
                rtxt.text = 'AGV: STOPPED'
            elif self.active_speed_limit < 1.0:
                rtxt.text = f'AGV: SLOW {self.active_speed_limit*100:.0f}%'
            else:
                rtxt.text = 'AGV: NORMAL'
            ma.markers.append(rtxt)

        self.pub_markers.publish(ma)

    @staticmethod
    def _zone_colors(ztype):
        if ztype == 'forbidden':
            return (ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.20),
                    ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.50),
                    ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.9))
        elif ztype == 'slowdown':
            return (ColorRGBA(r=1.0, g=0.5, b=0.0, a=0.15),
                    ColorRGBA(r=1.0, g=0.5, b=0.0, a=0.45),
                    ColorRGBA(r=1.0, g=0.5, b=0.0, a=0.9))
        elif ztype == 'warn':
            return (ColorRGBA(r=1.0, g=0.9, b=0.0, a=0.15),
                    ColorRGBA(r=1.0, g=0.9, b=0.0, a=0.45),
                    ColorRGBA(r=1.0, g=0.9, b=0.0, a=0.9))
        else:  # allowed
            return (ColorRGBA(r=0.0, g=0.8, b=0.0, a=0.12),
                    ColorRGBA(r=0.0, g=0.8, b=0.0, a=0.30),
                    ColorRGBA(r=0.0, g=0.8, b=0.0, a=0.9))


def main(args=None):
    rclpy.init(args=args)
    node = AgvGeofenceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
