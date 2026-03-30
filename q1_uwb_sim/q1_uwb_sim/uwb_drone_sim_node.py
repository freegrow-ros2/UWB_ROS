"""
UWB Drone Simulation Node.

Simulates UWB ranging for multiple Crazyflie drones.
Subscribes to /cfN/odom from crazyflie_sim_node, applies Gaussian noise,
performs trilateration, and publishes tag data — identical output to the
real Q1 Gateway for downstream node compatibility.

Published topics:
  q1/tags                 (TagArray)        All drone tags at publish_rate Hz
  q1/drone/cfN/pose       (Tag)            Per-drone tag data
  q1/drone/cfN/full       (TagFullData)    Per-drone full data with anchors
"""

import math

import numpy as np

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry

from q1_gateway_msgs.msg import Tag, TagArray, TagFullData, AnchorDistance


class UwbDroneSimNode(Node):
    """Simulates UWB positioning for a swarm of drones."""

    def __init__(self):
        super().__init__('uwb_drone_sim')

        # --- Parameters ---
        self.declare_parameter('num_drones', 5)
        self.declare_parameter('anchor0', [-4.5, -3.5, 2.0])
        self.declare_parameter('anchor1', [4.5, -3.5, 2.0])
        self.declare_parameter('anchor2', [4.5, 3.5, 2.0])
        self.declare_parameter('anchor3', [-4.5, 3.5, 2.0])
        self.declare_parameter('range_noise_std', 0.05)
        self.declare_parameter('tag_prefix', 'DEV_TAG_')
        self.declare_parameter('pan_id', '0001')
        self.declare_parameter('gateway_id', 'SIM_GW')
        self.declare_parameter('publish_rate', 10.0)

        self.n = self.get_parameter('num_drones').value
        self.anchors = np.array([
            self.get_parameter('anchor0').value,
            self.get_parameter('anchor1').value,
            self.get_parameter('anchor2').value,
            self.get_parameter('anchor3').value,
        ], dtype=np.float64)
        self.noise_std = self.get_parameter('range_noise_std').value
        self.tag_prefix = self.get_parameter('tag_prefix').value
        self.pan_id = self.get_parameter('pan_id').value
        self.gateway_id = self.get_parameter('gateway_id').value
        pub_rate = self.get_parameter('publish_rate').value

        # Tag IDs: DEV_TAG_00, DEV_TAG_01, ...
        self.tag_ids = [f'{self.tag_prefix}{i:02d}' for i in range(self.n)]

        # State: latest position per drone
        self.drone_pos = [[0.0, 0.0, 0.0] for _ in range(self.n)]
        self.odom_received = [False] * self.n

        # Subscribe to each drone's odometry
        for i in range(self.n):
            self.create_subscription(
                Odometry, f'/cf{i}/odom',
                lambda msg, idx=i: self._odom_cb(msg, idx), 10)

        # Publishers
        self.pub_tags = self.create_publisher(TagArray, 'q1/tags', 10)
        self.pub_tag = []
        self.pub_full = []
        for i in range(self.n):
            self.pub_tag.append(
                self.create_publisher(Tag, f'q1/drone/cf{i}/pose', 10))
            self.pub_full.append(
                self.create_publisher(TagFullData, f'q1/drone/cf{i}/full', 10))

        # Timer
        self.create_timer(1.0 / pub_rate, self._publish_uwb)

        self.get_logger().info(
            f'UWB Drone Sim started  drones={self.n}  '
            f'tags={self.tag_ids}  noise_std={self.noise_std}  '
            f'rate={pub_rate} Hz')

    # ------------------------------------------------------------------
    def _odom_cb(self, msg: Odometry, idx: int):
        self.drone_pos[idx] = [
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z]
        self.odom_received[idx] = True

    # ------------------------------------------------------------------
    def _publish_uwb(self):
        now = self.get_clock().now().to_msg()

        tag_array = TagArray()
        tag_array.gateway_id = self.gateway_id
        tag_array.stamp = now

        for i in range(self.n):
            if not self.odom_received[i]:
                continue

            true_pos = np.array(self.drone_pos[i])

            # Simulate noisy range measurements
            noisy_dists = []
            for anchor in self.anchors:
                d_true = np.linalg.norm(true_pos - anchor)
                d_noisy = max(0.0, d_true + np.random.normal(
                    0.0, self.noise_std))
                noisy_dists.append(d_noisy)

            # 2D trilateration
            est_x, est_y = self._trilaterate_2d(
                self.anchors[:, :2], noisy_dists)
            est_z = true_pos[2]  # keep true Z

            # Quality factor
            residual = math.sqrt(
                (est_x - true_pos[0])**2 + (est_y - true_pos[1])**2)
            qf = max(0, min(100, int(100 - residual * 200)))

            # --- Tag ---
            tag = Tag()
            tag.stamp = now
            tag.id = self.tag_ids[i]
            tag.pan_id = self.pan_id
            tag.x = est_x
            tag.y = est_y
            tag.z = est_z
            tag.quality = qf
            tag_array.tags.append(tag)
            self.pub_tag[i].publish(tag)

            # --- TagFullData ---
            full = TagFullData()
            full.stamp = now
            full.tag_id = self.tag_ids[i]
            full.x = est_x
            full.y = est_y
            full.z = est_z
            full.quality = qf
            full.anchor_count = len(self.anchors)
            for j, anchor in enumerate(self.anchors):
                ad = AnchorDistance()
                ad.id = f'AN{j}'
                ad.x = float(anchor[0])
                ad.y = float(anchor[1])
                ad.z = float(anchor[2])
                ad.distance = noisy_dists[j]
                full.anchors.append(ad)
            self.pub_full[i].publish(full)

        self.pub_tags.publish(tag_array)

    # ------------------------------------------------------------------
    @staticmethod
    def _trilaterate_2d(anchors_2d, distances):
        """Least-squares 2D trilateration (same algorithm as uwb_sim_node)."""
        n = len(anchors_2d)
        if n < 3:
            return 0.0, 0.0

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
    node = UwbDroneSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
