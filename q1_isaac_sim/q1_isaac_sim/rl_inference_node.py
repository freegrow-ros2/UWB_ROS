"""ROS2 node: run an exported RL hover/follow policy (ONNX) in closed loop.

Loads ``policy.onnx`` (exported by ``q1_isaac_sim.rl.play``), reconstructs the
SAME 12-dim observation the policy was trained on from an Odometry stream + a
goal, runs onnxruntime, and publishes the 4-dim action.

Observation contract (must match hover_env / quadcopter_env exactly):
    obs[0:3]  root_lin_vel_b      body-frame linear velocity  (odom.twist.linear)
    obs[3:6]  root_ang_vel_b      body-frame angular velocity (odom.twist.angular)
    obs[6:9]  projected_gravity_b gravity unit vector in body frame
    obs[9:12] desired_pos_b       (goal - pos) rotated into the body frame

Action contract:
    a[0] thrust_norm in [-1,1]  -> thrust = thrust_to_weight*weight*(a0+1)/2  (+Z body)
    a[1:4] body moments         -> moment = moment_scale * a[1:4]

IMPORTANT (sim2real): this emits a LOW-LEVEL controller output (collective
thrust + body moments). The existing crazyflie_driver_node speaks HIGH-LEVEL
position setpoints (/cf*/cmd_pos), so this is NOT wired to it. Real deployment
needs the cflib low-level commander (attitude-rate + thrust) and a sys-ID pass
(Phase 3) to match thrust_to_weight / moment_scale to the physical drone. Until
then this node is for sim-side closed-loop evaluation and as the integration
surface for Phase 3.
"""
from __future__ import annotations

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


def quat_rotate_inverse(q_wxyz: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotate v into the body frame (inverse of q). Matches IsaacLab
    isaaclab.utils.math.quat_rotate_inverse with quat order (w,x,y,z)."""
    w = q_wxyz[0]
    qv = q_wxyz[1:]
    a = v * (2.0 * w * w - 1.0)
    b = np.cross(qv, v) * (2.0 * w)
    c = qv * (np.dot(qv, v) * 2.0)
    return a - b + c


class RlInferenceNode(Node):
    def __init__(self):
        super().__init__("rl_inference")
        self.declare_parameter("onnx_path", "")
        self.declare_parameter("prefix", "cf1")
        self.declare_parameter("rate_hz", 50.0)
        # Mirror the env cfg so the published action can also be reported as a
        # physical wrench if a downstream wants it.
        self.declare_parameter("thrust_to_weight", 1.9)
        self.declare_parameter("moment_scale", 0.01)

        onnx_path = self.get_parameter("onnx_path").value
        self.prefix = self.get_parameter("prefix").value
        if not onnx_path:
            raise RuntimeError("Set -p onnx_path:=/abs/path/to/policy.onnx")

        import onnxruntime as ort
        self.sess = ort.InferenceSession(onnx_path,
                                         providers=["CPUExecutionProvider"])
        self.in_name = self.sess.get_inputs()[0].name
        self.out_name = self.sess.get_outputs()[0].name
        self.get_logger().info(
            f"loaded {onnx_path}: input {self.in_name}"
            f"{self.sess.get_inputs()[0].shape} -> output {self.out_name}"
            f"{self.sess.get_outputs()[0].shape}")

        self._pos = np.zeros(3)
        self._quat_wxyz = np.array([1.0, 0.0, 0.0, 0.0])
        self._lin_b = np.zeros(3)
        self._ang_b = np.zeros(3)
        self._goal = np.array([0.0, 0.0, 1.0])
        self._have_odom = False

        self.create_subscription(
            Odometry, f"/{self.prefix}/odom", self._odom_cb, 10)
        self.create_subscription(
            Point, f"/{self.prefix}/rl_goal", self._goal_cb, 10)
        self.action_pub = self.create_publisher(
            Float32MultiArray, f"/{self.prefix}/rl_action", 10)

        period = 1.0 / float(self.get_parameter("rate_hz").value)
        self.create_timer(period, self._step)
        self.get_logger().info(
            f"rl_inference up for {self.prefix}: odom+rl_goal -> rl_action "
            "[thrust_norm, mx, my, mz]")

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        self._pos = np.array([p.x, p.y, p.z])
        self._quat_wxyz = np.array([o.w, o.x, o.y, o.z])
        lv = msg.twist.twist.linear
        av = msg.twist.twist.angular
        self._lin_b = np.array([lv.x, lv.y, lv.z])
        self._ang_b = np.array([av.x, av.y, av.z])
        self._have_odom = True

    def _goal_cb(self, msg: Point):
        self._goal = np.array([msg.x, msg.y, msg.z])

    def _build_obs(self) -> np.ndarray:
        grav_b = quat_rotate_inverse(self._quat_wxyz, np.array([0.0, 0.0, -1.0]))
        desired_b = quat_rotate_inverse(self._quat_wxyz, self._goal - self._pos)
        return np.concatenate([self._lin_b, self._ang_b, grav_b, desired_b]).astype(np.float32)

    def _step(self):
        if not self._have_odom:
            return
        obs = self._build_obs()[None, :]  # (1,12)
        action = self.sess.run([self.out_name], {self.in_name: obs})[0][0]
        msg = Float32MultiArray()
        msg.data = [float(x) for x in action]
        self.action_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RlInferenceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
