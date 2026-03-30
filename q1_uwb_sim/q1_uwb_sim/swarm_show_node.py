"""
Example 3 – 5-Unit Swarm Show.

Commands 5 Crazyflie drones to perform synchronized formation changes.
Formations: line → circle → V-shape → pentagon → cross.

Features:
  - Collision avoidance using potential-field method
  - Minimum inter-drone separation enforcement
  - Synchronized formation transitions with hold time
  - RViz visualization of formations and safety zones
"""

import math
import time as pytime

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from std_msgs.msg import Float32, Empty, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from q1_gateway_msgs.msg import TagArray


class SwarmShowNode(Node):
    """Swarm show controller with formation transitions and collision avoidance."""

    # Show phases
    IDLE = 0
    TAKEOFF = 1
    HOLD_FORMATION = 2
    TRANSITION = 3
    LAND = 4
    DONE = 5

    PHASE_NAMES = ['IDLE', 'TAKEOFF', 'HOLD', 'TRANSITION', 'LAND', 'DONE']

    COLORS = [
        ColorRGBA(r=1.0, g=0.2, b=0.2, a=1.0),
        ColorRGBA(r=0.2, g=1.0, b=0.2, a=1.0),
        ColorRGBA(r=0.3, g=0.3, b=1.0, a=1.0),
        ColorRGBA(r=1.0, g=0.6, b=0.0, a=1.0),
        ColorRGBA(r=0.8, g=0.0, b=0.8, a=1.0),
    ]

    def __init__(self):
        super().__init__('swarm_show')

        # --- Parameters ---
        self.declare_parameter('num_drones', 5)
        self.declare_parameter('tag_prefix', 'DEV_TAG_')
        self.declare_parameter('takeoff_height', 1.0)
        self.declare_parameter('formation_scale', 1.5)
        self.declare_parameter('hold_time', 5.0)
        self.declare_parameter('min_separation', 0.5)
        self.declare_parameter('reached_threshold', 0.3)
        self.declare_parameter('formations',
                               ['line', 'circle', 'v_shape', 'pentagon', 'cross'])
        self.declare_parameter('auto_start', True)
        self.declare_parameter('center_x', 0.0)
        self.declare_parameter('center_y', 0.0)

        self.n = self.get_parameter('num_drones').value
        self.tag_prefix = self.get_parameter('tag_prefix').value
        self.takeoff_h = self.get_parameter('takeoff_height').value
        self.scale = self.get_parameter('formation_scale').value
        self.hold_time = self.get_parameter('hold_time').value
        self.min_sep = self.get_parameter('min_separation').value
        self.threshold = self.get_parameter('reached_threshold').value
        self.formation_seq = self.get_parameter('formations').value
        auto_start = self.get_parameter('auto_start').value
        self.cx = self.get_parameter('center_x').value
        self.cy = self.get_parameter('center_y').value

        # Tag IDs
        self.tag_ids = [f'{self.tag_prefix}{i:02d}' for i in range(self.n)]

        # State
        self.phase = self.IDLE
        self.formation_idx = 0
        self.hold_start = 0.0
        self.current_targets = [[0.0, 0.0, 0.0] for _ in range(self.n)]

        # UWB position feedback
        self.drone_pos = [[0.0, 0.0, 0.0] for _ in range(self.n)]
        self.start_positions = [[0.0, 0.0]] * self.n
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
            MarkerArray, '/swarm_show/markers', 10)

        # --- Timers ---
        self.create_timer(0.1, self._control_loop)
        self.create_timer(0.2, self._publish_viz)

        self.show_started = False
        if auto_start:
            self.create_timer(3.0, self._start_show_once)

        self.get_logger().info(
            f'Swarm Show: {self.n} drones, '
            f'formations={self.formation_seq}  '
            f'scale={self.scale}  hold={self.hold_time}s  '
            f'min_sep={self.min_sep}m')

    # ── Callbacks ─────────────────────────────────────────────
    def _tags_cb(self, msg: TagArray):
        for tag in msg.tags:
            for i in range(self.n):
                if tag.id == self.tag_ids[i]:
                    self.drone_pos[i] = [tag.x, tag.y, tag.z]
                    if not self.pos_received[i]:
                        self.start_positions[i] = [tag.x, tag.y]
                        self.pos_received[i] = True

    def _start_show_once(self):
        if self.show_started:
            return
        self.show_started = True
        self.get_logger().info('=== Swarm Show starting — takeoff ===')
        self.phase = self.TAKEOFF
        for i in range(self.n):
            msg = Float32()
            msg.data = self.takeoff_h
            self.pub_takeoff[i].publish(msg)

    # ── Control loop ──────────────────────────────────────────
    def _control_loop(self):
        now = pytime.monotonic()

        if self.phase == self.IDLE or self.phase == self.DONE:
            return

        # Wait for all position data
        if not all(self.pos_received):
            return

        if self.phase == self.TAKEOFF:
            all_up = all(
                self.drone_pos[i][2] > self.takeoff_h * 0.8
                for i in range(self.n))
            if all_up:
                self._begin_formation(0)

        elif self.phase == self.TRANSITION:
            # 매 루프 재전송 (드론이 계속 타겟 추적)
            for i in range(self.n):
                self._send_cmd(i, self.current_targets[i])
            all_reached = all(
                self._dist_3d(self.drone_pos[i], self.current_targets[i])
                < self.threshold
                for i in range(self.n))
            if all_reached:
                self.phase = self.HOLD_FORMATION
                self.hold_start = now
                fname = self.formation_seq[self.formation_idx]
                self.get_logger().info(
                    f'Formation "{fname}" reached — holding {self.hold_time}s')

        elif self.phase == self.HOLD_FORMATION:
            # Keep sending targets (drones may drift with UWB noise)
            for i in range(self.n):
                self._send_cmd(i, self.current_targets[i])

            if now - self.hold_start > self.hold_time:
                next_idx = self.formation_idx + 1
                if next_idx < len(self.formation_seq):
                    self._begin_formation(next_idx)
                else:
                    self._begin_landing()

        elif self.phase == self.LAND:
            all_down = all(
                self.drone_pos[i][2] < 0.05
                for i in range(self.n))
            if all_down:
                self.phase = self.DONE
                self.get_logger().info('=== Swarm Show complete ===')

    def _begin_formation(self, idx):
        self.formation_idx = idx
        fname = self.formation_seq[idx]
        targets = self._compute_formation(fname)
        targets = self._apply_collision_avoidance(targets)
        self.current_targets = targets
        self.phase = self.TRANSITION

        self.get_logger().info(
            f'Transition -> formation "{fname}" '
            f'({idx + 1}/{len(self.formation_seq)})')

        for i in range(self.n):
            self._send_cmd(i, targets[i])

    def _begin_landing(self):
        self.get_logger().info('All formations complete — landing')
        self.phase = self.LAND
        for i in range(self.n):
            self.pub_land[i].publish(Empty())

    # ── Formation computation ─────────────────────────────────
    def _compute_formation(self, name):
        """Compute absolute target positions for a named formation."""
        n = self.n
        s = self.scale
        h = self.takeoff_h
        cx, cy = self.cx, self.cy

        if name == 'line':
            return [
                [cx + s * (i - (n - 1) / 2) / max(n - 1, 1) * 2, cy, h]
                for i in range(n)]

        elif name == 'circle':
            return [
                [cx + s * math.cos(2 * math.pi * i / n),
                 cy + s * math.sin(2 * math.pi * i / n), h]
                for i in range(n)]

        elif name == 'v_shape':
            positions = []
            mid = (n - 1) / 2.0
            for i in range(n):
                offset = abs(i - mid)
                x = cx + s * (i - mid) / max(mid, 1) * 0.8
                y = cy - s * offset / max(mid, 1) * 0.6
                positions.append([x, y, h])
            return positions

        elif name == 'pentagon':
            return [
                [cx + s * math.cos(2 * math.pi * i / 5 + math.pi / 2),
                 cy + s * math.sin(2 * math.pi * i / 5 + math.pi / 2), h]
                for i in range(n)]

        elif name == 'cross':
            positions = [[cx, cy, h]]
            offsets = [(s, 0), (-s, 0), (0, s), (0, -s)]
            for i in range(min(n - 1, 4)):
                positions.append(
                    [cx + offsets[i][0], cy + offsets[i][1], h])
            return positions

        elif name == 'diamond':
            return [
                [cx + s * math.cos(2 * math.pi * i / n + math.pi / 4),
                 cy + s * math.sin(2 * math.pi * i / n + math.pi / 4), h]
                for i in range(n)]

        elif name == 'stacked':
            # Vertical stack at different heights
            return [
                [cx, cy, 0.5 + i * 0.4]
                for i in range(n)]

        else:
            self.get_logger().warn(f'Unknown formation "{name}", using line')
            return self._compute_formation('line')

    def _apply_collision_avoidance(self, targets):
        """Apply potential-field collision avoidance to target positions."""
        adjusted = [list(t) for t in targets]

        for _iteration in range(5):
            for i in range(self.n):
                for j in range(i + 1, self.n):
                    dx = adjusted[i][0] - adjusted[j][0]
                    dy = adjusted[i][1] - adjusted[j][1]
                    dist = math.sqrt(dx * dx + dy * dy)
                    if dist < self.min_sep and dist > 0.001:
                        repel = (self.min_sep - dist) / dist * 0.3
                        adjusted[i][0] += dx * repel
                        adjusted[i][1] += dy * repel
                        adjusted[j][0] -= dx * repel
                        adjusted[j][1] -= dy * repel

        return adjusted

    # ── Helpers ───────────────────────────────────────────────
    def _send_cmd(self, i, target):
        msg = Point()
        msg.x = float(target[0])
        msg.y = float(target[1])
        msg.z = float(target[2])
        self.pub_cmd[i].publish(msg)

    @staticmethod
    def _dist_3d(a, b):
        return math.sqrt(
            (a[0] - b[0])**2 + (a[1] - b[1])**2 + (a[2] - b[2])**2)

    # ── Visualization ─────────────────────────────────────────
    def _publish_viz(self):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()

        # Formation target markers (ghost positions)
        for i in range(self.n):
            color = self.COLORS[i % len(self.COLORS)]
            tgt = self.current_targets[i]

            # Target ghost
            ghost = Marker()
            ghost.header.frame_id = 'odom'
            ghost.header.stamp = now
            ghost.ns = 'target_ghost'
            ghost.id = i
            ghost.type = Marker.SPHERE
            ghost.action = Marker.ADD
            ghost.pose.position.x = tgt[0]
            ghost.pose.position.y = tgt[1]
            ghost.pose.position.z = tgt[2]
            ghost.pose.orientation.w = 1.0
            ghost.scale.x = ghost.scale.y = ghost.scale.z = 0.1
            ghost.color = ColorRGBA(
                r=color.r, g=color.g, b=color.b, a=0.3)
            ma.markers.append(ghost)

            # Safety circle
            safety = Marker()
            safety.header.frame_id = 'odom'
            safety.header.stamp = now
            safety.ns = 'safety_circle'
            safety.id = i
            safety.type = Marker.CYLINDER
            safety.action = Marker.ADD
            safety.pose.position.x = self.drone_pos[i][0]
            safety.pose.position.y = self.drone_pos[i][1]
            safety.pose.position.z = self.drone_pos[i][2]
            safety.pose.orientation.w = 1.0
            safety.scale.x = safety.scale.y = self.min_sep
            safety.scale.z = 0.002
            safety.color = ColorRGBA(r=1.0, g=0.3, b=0.3, a=0.15)
            ma.markers.append(safety)

            # Line from current pos to target
            line = Marker()
            line.header.frame_id = 'odom'
            line.header.stamp = now
            line.ns = 'target_line'
            line.id = i
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD
            line.pose.orientation.w = 1.0
            line.scale.x = 0.008
            line.color = ColorRGBA(r=0.8, g=0.8, b=0.8, a=0.3)
            pos = self.drone_pos[i]
            line.points.append(Point(x=pos[0], y=pos[1], z=pos[2]))
            line.points.append(Point(x=tgt[0], y=tgt[1], z=tgt[2]))
            ma.markers.append(line)

        # Formation outline (connect all targets in order)
        if len(self.current_targets) > 1:
            outline = Marker()
            outline.header.frame_id = 'odom'
            outline.header.stamp = now
            outline.ns = 'formation_outline'
            outline.id = 0
            outline.type = Marker.LINE_STRIP
            outline.action = Marker.ADD
            outline.pose.orientation.w = 1.0
            outline.scale.x = 0.01
            outline.color = ColorRGBA(r=0.5, g=1.0, b=0.5, a=0.4)
            for tgt in self.current_targets:
                outline.points.append(
                    Point(x=tgt[0], y=tgt[1], z=tgt[2]))
            # Close the loop
            outline.points.append(
                Point(x=self.current_targets[0][0],
                      y=self.current_targets[0][1],
                      z=self.current_targets[0][2]))
            ma.markers.append(outline)

        # Phase / formation info
        info = Marker()
        info.header.frame_id = 'odom'
        info.header.stamp = now
        info.ns = 'show_info'
        info.id = 0
        info.type = Marker.TEXT_VIEW_FACING
        info.action = Marker.ADD
        info.pose.position.x = self.cx
        info.pose.position.y = self.cy
        info.pose.position.z = self.takeoff_h + 0.8
        info.pose.orientation.w = 1.0
        info.scale.z = 0.15
        info.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        phase_name = self.PHASE_NAMES[self.phase]
        if self.formation_idx < len(self.formation_seq):
            fname = self.formation_seq[self.formation_idx]
        else:
            fname = '-'
        info.text = (f'SWARM SHOW  [{phase_name}]  '
                     f'{fname} ({self.formation_idx + 1}/'
                     f'{len(self.formation_seq)})')
        ma.markers.append(info)

        self.pub_markers.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = SwarmShowNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
