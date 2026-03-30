"""
Example 3 – Geofencing (Virtual Zone Control).

Monitors the robot's UWB position against rectangular zones loaded from
parameters.  When the robot enters or exits a zone the node:
  - "forbidden" zones → publishes zero cmd_vel to stop the robot
  - "warn"      zones → publishes an alert string
  - "allowed"   zones → no action (informational)

Zone visualisation is published as MarkerArray for RViz2.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA

from q1_gateway_msgs.msg import Tag


class Zone:
    __slots__ = ('name', 'type', 'x_min', 'x_max', 'y_min', 'y_max',
                 'inside')

    def __init__(self, name, ztype, x_min, x_max, y_min, y_max):
        self.name = name
        self.type = ztype
        self.x_min = x_min
        self.x_max = x_max
        self.y_min = y_min
        self.y_max = y_max
        self.inside = False

    def contains(self, x, y):
        return (self.x_min <= x <= self.x_max and
                self.y_min <= y <= self.y_max)


class GeofenceNode(Node):

    def __init__(self):
        super().__init__('geofence_node')

        self.declare_parameter('zone_names', ['danger_zone', 'restricted_area'])
        self.declare_parameter('check_rate', 10.0)

        zone_names = self.get_parameter('zone_names').value
        check_rate = self.get_parameter('check_rate').value

        # Load each zone's parameters
        self.zones: list[Zone] = []
        for name in zone_names:
            self.declare_parameter(f'{name}.type', 'forbidden')
            self.declare_parameter(f'{name}.x_min', 0.0)
            self.declare_parameter(f'{name}.x_max', 1.0)
            self.declare_parameter(f'{name}.y_min', 0.0)
            self.declare_parameter(f'{name}.y_max', 1.0)

            z = Zone(
                name=name,
                ztype=self.get_parameter(f'{name}.type').value,
                x_min=self.get_parameter(f'{name}.x_min').value,
                x_max=self.get_parameter(f'{name}.x_max').value,
                y_min=self.get_parameter(f'{name}.y_min').value,
                y_max=self.get_parameter(f'{name}.y_max').value,
            )
            self.zones.append(z)
            self.get_logger().info(
                f'Zone [{z.name}] type={z.type}  '
                f'({z.x_min},{z.y_min})-({z.x_max},{z.y_max})')

        # State
        self.tag_x = self.tag_y = 0.0
        self.tag_ok = False

        # Sub / Pub
        self.create_subscription(Tag, 'q1/tag/pose', self._tag_cb, 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_alert = self.create_publisher(String, 'geofence/alerts', 10)
        self.pub_markers = self.create_publisher(
            MarkerArray, 'geofence/zones', 10)

        self.create_timer(1.0 / check_rate, self._check)
        self.create_timer(0.5, self._publish_zone_markers)

        self.get_logger().info(
            f'Geofence started with {len(self.zones)} zone(s)')

    def _tag_cb(self, msg: Tag):
        self.tag_x = msg.x
        self.tag_y = msg.y
        self.tag_ok = True

    def _check(self):
        if not self.tag_ok:
            return

        for z in self.zones:
            was_inside = z.inside
            z.inside = z.contains(self.tag_x, self.tag_y)

            # Entry event
            if z.inside and not was_inside:
                alert = String()
                alert.data = f'ENTER {z.type.upper()} zone [{z.name}]'
                self.pub_alert.publish(alert)
                self.get_logger().warn(alert.data)

                if z.type == 'forbidden':
                    self.get_logger().error(
                        f'FORBIDDEN zone [{z.name}] – sending STOP')
                    self.pub_cmd.publish(Twist())

            # While inside forbidden → keep sending stop
            if z.inside and z.type == 'forbidden':
                self.pub_cmd.publish(Twist())

            # Exit event
            if not z.inside and was_inside:
                alert = String()
                alert.data = f'EXIT {z.type.upper()} zone [{z.name}]'
                self.pub_alert.publish(alert)
                self.get_logger().info(alert.data)

    def _publish_zone_markers(self):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()

        for i, z in enumerate(self.zones):
            cx = (z.x_min + z.x_max) / 2.0
            cy = (z.y_min + z.y_max) / 2.0
            sx = z.x_max - z.x_min
            sy = z.y_max - z.y_min

            # Zone area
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

            if z.type == 'forbidden':
                base_color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.25)
                active_color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.55)
            elif z.type == 'warn':
                base_color = ColorRGBA(r=1.0, g=0.7, b=0.0, a=0.25)
                active_color = ColorRGBA(r=1.0, g=0.7, b=0.0, a=0.55)
            else:
                base_color = ColorRGBA(r=0.0, g=0.8, b=0.0, a=0.15)
                active_color = ColorRGBA(r=0.0, g=0.8, b=0.0, a=0.35)

            m.color = active_color if z.inside else base_color
            ma.markers.append(m)

            # Zone border (LINE_STRIP)
            border = Marker()
            border.header.frame_id = 'odom'
            border.header.stamp = now
            border.ns = 'zone_border'
            border.id = i
            border.type = Marker.LINE_STRIP
            border.action = Marker.ADD
            border.scale.x = 0.03
            border.pose.orientation.w = 1.0

            if z.type == 'forbidden':
                border.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=0.9)
            elif z.type == 'warn':
                border.color = ColorRGBA(r=1.0, g=0.7, b=0.0, a=0.9)
            else:
                border.color = ColorRGBA(r=0.0, g=0.8, b=0.0, a=0.9)

            pts = [
                Point(x=z.x_min, y=z.y_min, z=0.02),
                Point(x=z.x_max, y=z.y_min, z=0.02),
                Point(x=z.x_max, y=z.y_max, z=0.02),
                Point(x=z.x_min, y=z.y_max, z=0.02),
                Point(x=z.x_min, y=z.y_min, z=0.02),
            ]
            border.points = pts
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
            lbl.pose.position.z = 0.3
            lbl.pose.orientation.w = 1.0
            lbl.scale.z = 0.15
            lbl.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            status = ' [INSIDE]' if z.inside else ''
            lbl.text = f'{z.name} ({z.type}){status}'
            ma.markers.append(lbl)

        self.pub_markers.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = GeofenceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
