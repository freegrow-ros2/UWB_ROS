"""
Example 1 – Waypoint Mission.

Reads per-drone 3D waypoints from parameters and commands each drone
to fly through them sequentially.  Each drone takes off, visits all
waypoints with a configurable hover pause, returns to start, and lands.

Data flow:
  uwb_drone_sim → q1/tags → [this node] → /cfN/cmd_pos, takeoff, land
"""

import math
import time as pytime

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Float32, Empty, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from q1_gateway_msgs.msg import TagArray


class WaypointMissionNode(Node):
    """Waypoint mission controller for a Crazyflie swarm."""

    # Per-drone states
    IDLE = 0
    TAKEOFF = 1
    NAVIGATE = 2
    HOVER_WAIT = 3
    RETURN = 4
    LAND = 5
    DONE = 6

    STATE_NAMES = ['IDLE', 'TAKEOFF', 'NAV', 'HOVER', 'RETURN', 'LAND', 'DONE']

    COLORS = [
        ColorRGBA(r=1.0, g=0.2, b=0.2, a=1.0),
        ColorRGBA(r=0.2, g=1.0, b=0.2, a=1.0),
        ColorRGBA(r=0.3, g=0.3, b=1.0, a=1.0),
        ColorRGBA(r=1.0, g=0.6, b=0.0, a=1.0),
        ColorRGBA(r=0.8, g=0.0, b=0.8, a=1.0),
    ]

    def __init__(self):
        super().__init__('waypoint_mission')

        # --- Parameters ---
        self.declare_parameter('num_drones', 5)
        self.declare_parameter('tag_prefix', 'DEV_TAG_')
        self.declare_parameter('takeoff_height', 1.0)
        self.declare_parameter('hover_time', 2.0)
        self.declare_parameter('reached_threshold', 0.3)
        self.declare_parameter('auto_start', True)

        self.n = self.get_parameter('num_drones').value
        self.tag_prefix = self.get_parameter('tag_prefix').value
        self.takeoff_h = self.get_parameter('takeoff_height').value
        self.hover_time = self.get_parameter('hover_time').value
        self.threshold = self.get_parameter('reached_threshold').value
        auto_start = self.get_parameter('auto_start').value

        # Per-drone waypoints from parameters
        self.waypoints = []
        for i in range(self.n):
            self.declare_parameter(f'cf{i}_waypoints_x', [0.0])
            self.declare_parameter(f'cf{i}_waypoints_y', [0.0])
            self.declare_parameter(f'cf{i}_waypoints_z', [1.0])
            wx = self.get_parameter(f'cf{i}_waypoints_x').value
            wy = self.get_parameter(f'cf{i}_waypoints_y').value
            wz = self.get_parameter(f'cf{i}_waypoints_z').value
            wps = []
            for j in range(len(wx)):
                wps.append([
                    wx[j],
                    wy[j] if j < len(wy) else 0.0,
                    wz[j] if j < len(wz) else self.takeoff_h])
            self.waypoints.append(wps)

        # Tag IDs
        self.tag_ids = [f'{self.tag_prefix}{i:02d}' for i in range(self.n)]

        # Per-drone state
        self.drone_states = [self.IDLE] * self.n
        self.wp_index = [0] * self.n
        self.hover_start = [0.0] * self.n
        self.start_positions = [[0.0, 0.0]] * self.n

        # UWB position feedback
        self.drone_pos = [[0.0, 0.0, 0.0] for _ in range(self.n)]
        self.pos_received = [False] * self.n

        # --- Subscribers ---
        self.create_subscription(TagArray, 'q1/tags', self._tags_cb, 10)

        # --- Per-drone command publishers ---
        self.pub_cmd = []
        self.pub_takeoff = []
        self.pub_land = []
        for i in range(self.n):
            self.pub_cmd.append(
                self.create_publisher(Point, f'/cf{i}/cmd_pos', 10))
            self.pub_takeoff.append(
                self.create_publisher(Float32, f'/cf{i}/takeoff', 10))
            self.pub_land.append(
                self.create_publisher(Empty, f'/cf{i}/land', 10))

        # --- Visualization ---
        self.pub_markers = self.create_publisher(
            MarkerArray, '/waypoint_mission/markers', 10)

        # --- Timers ---
        self.create_timer(0.1, self._control_loop)
        self.create_timer(0.2, self._publish_viz)

        self.mission_started = False
        if auto_start:
            self.create_timer(3.0, self._start_mission_once)

        self.get_logger().info(
            f'Waypoint Mission: {self.n} drones, '
            f'waypoints={[len(w) for w in self.waypoints]}')

    # ── Callbacks ─────────────────────────────────────────────
    def _tags_cb(self, msg: TagArray):
        for tag in msg.tags:
            for i in range(self.n):
                if tag.id == self.tag_ids[i]:
                    self.drone_pos[i] = [tag.x, tag.y, tag.z]
                    if not self.pos_received[i]:
                        self.start_positions[i] = [tag.x, tag.y]
                        self.pos_received[i] = True

    def _start_mission_once(self):
        if self.mission_started:
            return
        self.mission_started = True
        self.get_logger().info('=== Mission starting — takeoff all drones ===')
        for i in range(self.n):
            self.drone_states[i] = self.TAKEOFF
            msg = Float32()
            msg.data = self.takeoff_h
            self.pub_takeoff[i].publish(msg)

    # ── Control loop ──────────────────────────────────────────
    def _control_loop(self):
        now = pytime.monotonic()

        for i in range(self.n):
            if not self.pos_received[i]:
                continue

            state = self.drone_states[i]
            pos = self.drone_pos[i]

            if state in (self.IDLE, self.DONE):
                continue

            elif state == self.TAKEOFF:
                if pos[2] > self.takeoff_h * 0.8:
                    if self.waypoints[i]:
                        self.drone_states[i] = self.NAVIGATE
                        self.wp_index[i] = 0
                        wp = self.waypoints[i][0]
                        self._send_cmd(i, wp)
                        self.get_logger().info(
                            f'cf{i}: -> WP0 ({wp[0]:.1f},{wp[1]:.1f},{wp[2]:.1f})')
                    else:
                        self.drone_states[i] = self.RETURN

            elif state == self.NAVIGATE:
                wp = self.waypoints[i][self.wp_index[i]]
                self._send_cmd(i, wp)  # 매 루프 재전송 (드론이 계속 추적)
                if self._dist_3d(pos, wp) < self.threshold:
                    self.drone_states[i] = self.HOVER_WAIT
                    self.hover_start[i] = now
                    self.get_logger().info(
                        f'cf{i}: reached WP{self.wp_index[i]}, hovering {self.hover_time}s')

            elif state == self.HOVER_WAIT:
                if now - self.hover_start[i] > self.hover_time:
                    self.wp_index[i] += 1
                    if self.wp_index[i] < len(self.waypoints[i]):
                        wp = self.waypoints[i][self.wp_index[i]]
                        self._send_cmd(i, wp)
                        self.drone_states[i] = self.NAVIGATE
                        self.get_logger().info(
                            f'cf{i}: -> WP{self.wp_index[i]}')
                    else:
                        sx, sy = self.start_positions[i]
                        self._send_cmd(i, [sx, sy, self.takeoff_h])
                        self.drone_states[i] = self.RETURN
                        self.get_logger().info(f'cf{i}: returning to start')

            elif state == self.RETURN:
                sx, sy = self.start_positions[i]
                self._send_cmd(i, [sx, sy, self.takeoff_h])  # 재전송
                if self._dist_3d(pos, [sx, sy, self.takeoff_h]) < self.threshold:
                    self.pub_land[i].publish(Empty())
                    self.drone_states[i] = self.LAND
                    self.get_logger().info(f'cf{i}: landing')

            elif state == self.LAND:
                if pos[2] < 0.05:
                    self.drone_states[i] = self.DONE
                    self.get_logger().info(f'cf{i}: mission complete')

    # ── Helpers ───────────────────────────────────────────────
    def _send_cmd(self, i, wp):
        msg = Point()
        msg.x = float(wp[0])
        msg.y = float(wp[1])
        msg.z = float(wp[2])
        self.pub_cmd[i].publish(msg)

    @staticmethod
    def _dist_3d(a, b):
        return math.sqrt(
            (a[0] - b[0])**2 + (a[1] - b[1])**2 + (a[2] - b[2])**2)

    # ── Visualization ─────────────────────────────────────────
    def _publish_viz(self):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()

        for i in range(self.n):
            color = self.COLORS[i % len(self.COLORS)]
            wps = self.waypoints[i]
            if not wps:
                continue

            # Waypoint spheres
            for j, wp in enumerate(wps):
                m = Marker()
                m.header.frame_id = 'odom'
                m.header.stamp = now
                m.ns = f'wp_cf{i}'
                m.id = j
                m.type = Marker.SPHERE
                m.action = Marker.ADD
                m.pose.position.x = wp[0]
                m.pose.position.y = wp[1]
                m.pose.position.z = wp[2]
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = m.scale.z = 0.15
                is_current = (self.drone_states[i] in (self.NAVIGATE, self.HOVER_WAIT)
                              and j == self.wp_index[i])
                m.color = ColorRGBA(
                    r=color.r, g=color.g, b=color.b,
                    a=1.0 if is_current else 0.3)
                ma.markers.append(m)

                # WP label
                lbl = Marker()
                lbl.header.frame_id = 'odom'
                lbl.header.stamp = now
                lbl.ns = f'wplbl_cf{i}'
                lbl.id = j
                lbl.type = Marker.TEXT_VIEW_FACING
                lbl.action = Marker.ADD
                lbl.pose.position.x = wp[0]
                lbl.pose.position.y = wp[1]
                lbl.pose.position.z = wp[2] + 0.2
                lbl.pose.orientation.w = 1.0
                lbl.scale.z = 0.07
                lbl.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.8)
                lbl.text = f'cf{i}-WP{j}'
                ma.markers.append(lbl)

            # Path lines
            if len(wps) > 1:
                path = Marker()
                path.header.frame_id = 'odom'
                path.header.stamp = now
                path.ns = f'path_cf{i}'
                path.id = 0
                path.type = Marker.LINE_STRIP
                path.action = Marker.ADD
                path.pose.orientation.w = 1.0
                path.scale.x = 0.015
                path.color = ColorRGBA(
                    r=color.r, g=color.g, b=color.b, a=0.4)
                for wp in wps:
                    path.points.append(
                        Point(x=wp[0], y=wp[1], z=wp[2]))
                ma.markers.append(path)

            # Status text
            txt = Marker()
            txt.header.frame_id = 'odom'
            txt.header.stamp = now
            txt.ns = f'status_cf{i}'
            txt.id = 0
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            pos = self.drone_pos[i]
            txt.pose.position.x = pos[0]
            txt.pose.position.y = pos[1]
            txt.pose.position.z = pos[2] + 0.25
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.07
            txt.color = ColorRGBA(r=1.0, g=1.0, b=0.5, a=1.0)
            state_name = self.STATE_NAMES[self.drone_states[i]]
            wp_info = f' WP{self.wp_index[i]}/{len(wps)}' if wps else ''
            txt.text = f'{state_name}{wp_info}'
            ma.markers.append(txt)

        self.pub_markers.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
