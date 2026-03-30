"""
UWB Simulation Node for Gazebo.

Subscribes to /odom from Gazebo diff_drive plugin, simulates UWB ranging
with Gaussian noise, performs trilateration, and publishes the same topics
as the real serial_tag_node — a drop-in replacement for simulation.

Published topics (identical to serial_tag_node):
  q1/tag/pose  (Tag)
  q1/tag/point (PointStamped)
  q1/tag/full  (TagFullData)
"""

import math

import numpy as np

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PointStamped

from q1_gateway_msgs.msg import Tag, TagFullData, AnchorDistance


class UwbSimNode(Node):
    """Simulates UWB tag position from Gazebo odometry."""

    def __init__(self):
        super().__init__('q1_uwb_sim')

        # --- Parameters ---
        self.declare_parameter('anchor0', [-4.5, -3.5, 2.0])
        self.declare_parameter('anchor1', [4.5, -3.5, 2.0])
        self.declare_parameter('anchor2', [4.5, 3.5, 2.0])
        self.declare_parameter('anchor3', [-4.5, 3.5, 2.0])
        self.declare_parameter('range_noise_std', 0.05)   # metres
        self.declare_parameter('tag_id', 'SIM_TAG_01')
        self.declare_parameter('pan_id', '0001')
        self.declare_parameter('frame_id', 'uwb_link')
        self.declare_parameter('uwb_z_offset', 0.3)       # tag height on robot
        self.declare_parameter('publish_rate', 10.0)       # Hz

        self.anchors = np.array([
            self.get_parameter('anchor0').value,
            self.get_parameter('anchor1').value,
            self.get_parameter('anchor2').value,
            self.get_parameter('anchor3').value,
        ], dtype=np.float64)
        self.noise_std = self.get_parameter('range_noise_std').value
        self.tag_id = self.get_parameter('tag_id').value
        self.pan_id = self.get_parameter('pan_id').value
        self.frame_id = self.get_parameter('frame_id').value
        self.uwb_z = self.get_parameter('uwb_z_offset').value
        pub_rate = self.get_parameter('publish_rate').value

        # --- State ---
        self.latest_x = 0.0
        self.latest_y = 0.0
        self.latest_z = 0.0
        self.odom_received = False

        # --- Sub / Pub ---
        self.sub_odom = self.create_subscription(
            Odometry, '/odom', self._odom_cb, 10)

        self.pub_tag = self.create_publisher(Tag, 'q1/tag/pose', 10)
        self.pub_point = self.create_publisher(PointStamped, 'q1/tag/point', 10)
        self.pub_full = self.create_publisher(TagFullData, 'q1/tag/full', 10)

        # Timer-driven publish (decoupled from odom rate)
        period = 1.0 / pub_rate
        self.timer = self.create_timer(period, self._publish_uwb)

        self.get_logger().info(
            f'UWB Sim started  anchors={self.anchors.tolist()}  '
            f'noise_std={self.noise_std}  rate={pub_rate} Hz')

    # ------------------------------------------------------------------
    def _odom_cb(self, msg: Odometry):
        """Cache latest ground-truth position from Gazebo."""
        self.latest_x = msg.pose.pose.position.x
        self.latest_y = msg.pose.pose.position.y
        self.latest_z = msg.pose.pose.position.z + self.uwb_z
        self.odom_received = True

    # ------------------------------------------------------------------
    def _publish_uwb(self):
        """Simulate UWB ranging + trilateration and publish."""
        if not self.odom_received:
            return

        true_pos = np.array([self.latest_x, self.latest_y, self.latest_z])

        # 1) Simulate noisy range measurements
        distances = []
        noisy_distances = []
        for anchor in self.anchors:
            d_true = np.linalg.norm(true_pos - anchor)
            d_noisy = d_true + np.random.normal(0.0, self.noise_std)
            d_noisy = max(d_noisy, 0.0)  # clamp negative
            distances.append(d_true)
            noisy_distances.append(d_noisy)

        # 2) Trilateration (least-squares, 2-D)
        est_x, est_y = self._trilaterate_2d(
            self.anchors[:, :2], noisy_distances)
        est_z = true_pos[2]  # keep true Z (UWB is 2-D usually)

        # 3) Quality factor: inversely related to noise magnitude
        residual = math.sqrt((est_x - true_pos[0])**2 +
                             (est_y - true_pos[1])**2)
        qf = max(0, min(100, int(100 - residual * 200)))

        now = self.get_clock().now().to_msg()

        # --- Tag ---
        tag = Tag()
        tag.stamp = now
        tag.id = self.tag_id
        tag.pan_id = self.pan_id
        tag.x = est_x
        tag.y = est_y
        tag.z = est_z
        tag.quality = qf
        self.pub_tag.publish(tag)

        # --- PointStamped ---
        pt = PointStamped()
        pt.header.stamp = now
        pt.header.frame_id = self.frame_id
        pt.point.x = est_x
        pt.point.y = est_y
        pt.point.z = est_z
        self.pub_point.publish(pt)

        # --- TagFullData ---
        full = TagFullData()
        full.stamp = now
        full.tag_id = self.tag_id
        full.x = est_x
        full.y = est_y
        full.z = est_z
        full.quality = qf
        full.anchor_count = len(self.anchors)
        for i, anchor in enumerate(self.anchors):
            ad = AnchorDistance()
            ad.id = f'AN{i}'
            ad.x = float(anchor[0])
            ad.y = float(anchor[1])
            ad.z = float(anchor[2])
            ad.distance = noisy_distances[i]
            full.anchors.append(ad)
        self.pub_full.publish(full)

        self.get_logger().debug(
            f'UWB est=({est_x:.3f},{est_y:.3f}) true=({true_pos[0]:.3f},'
            f'{true_pos[1]:.3f}) qf={qf}')

    # ------------------------------------------------------------------
    @staticmethod
    def _trilaterate_2d(anchors_2d, distances):
        """
        Least-squares 2-D trilateration.

        Linearise (x-xi)^2 + (y-yi)^2 = di^2 by subtracting the last
        equation, then solve the over-determined Ax = b.
        """
        n = len(anchors_2d)
        if n < 3:
            return 0.0, 0.0

        # Reference: last anchor
        xn, yn = anchors_2d[-1]
        dn = distances[-1]

        A = np.zeros((n - 1, 2))
        b = np.zeros(n - 1)
        for i in range(n - 1):
            xi, yi = anchors_2d[i]
            di = distances[i]
            A[i, 0] = 2.0 * (xn - xi)
            A[i, 1] = 2.0 * (yn - yi)
            b[i] = (di**2 - dn**2) - (xi**2 - xn**2) - (yi**2 - yn**2)

        try:
            result, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
            return float(result[0]), float(result[1])
        except np.linalg.LinAlgError:
            return 0.0, 0.0


def main(args=None):
    rclpy.init(args=args)
    node = UwbSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
