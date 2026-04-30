"""
cmd_pos → cmd_vel 변환 어댑터 (Bitcraze ros_gz_crazyflie 스택용).

Bitcraze 공식 Gazebo 스택은 /cmd_vel(Twist) 입력만 받습니다.
이 노드는 우리 q1_crazyflie 노드들이 발행하는 /cfN/cmd_pos(Point)를
/cfN/cmd_vel(Twist) 또는 /cmd_vel(Twist)로 변환합니다.

제어 방식:
  - 위치 오차에 P 게인 적용해 desired velocity 산출
  - max_velocity_xy/z로 클램프
  - yaw는 0 (수평 유지) — 필요 시 이동 방향으로 회전

토픽:
  Sub: <pos_topic> (geometry_msgs/Point)        목표 위치
       <odom_topic> (nav_msgs/Odometry)          현재 위치
  Pub: <vel_topic> (geometry_msgs/Twist)         속도 명령
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry


class PosToTwistNode(Node):

    def __init__(self):
        super().__init__('pos_to_twist')

        self.declare_parameter('pos_topic', '/cf0/cmd_pos')
        self.declare_parameter('odom_topic', '/crazyflie/odom')
        self.declare_parameter('vel_topic', '/cmd_vel')
        self.declare_parameter('kp_xy', 0.8)
        self.declare_parameter('kp_z', 0.6)
        self.declare_parameter('max_velocity_xy', 0.5)
        self.declare_parameter('max_velocity_z', 0.4)
        self.declare_parameter('reach_threshold', 0.05)
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('initial_takeoff', True)  # 첫 cmd 받으면 이륙 명령 보냄
        self.declare_parameter('takeoff_z_threshold', 0.15)

        pos_topic = self.get_parameter('pos_topic').value
        odom_topic = self.get_parameter('odom_topic').value
        vel_topic = self.get_parameter('vel_topic').value
        self.kp_xy = self.get_parameter('kp_xy').value
        self.kp_z = self.get_parameter('kp_z').value
        self.max_xy = self.get_parameter('max_velocity_xy').value
        self.max_z = self.get_parameter('max_velocity_z').value
        self.reach = self.get_parameter('reach_threshold').value
        rate = self.get_parameter('rate_hz').value
        self.initial_takeoff = self.get_parameter('initial_takeoff').value
        self.takeoff_z = self.get_parameter('takeoff_z_threshold').value

        self.target = None
        self.pos = None
        self.in_air = False

        self.create_subscription(Point, pos_topic, self._pos_cb, 10)
        self.create_subscription(Odometry, odom_topic, self._odom_cb, 10)
        self.vel_pub = self.create_publisher(Twist, vel_topic, 10)
        self.create_timer(1.0 / rate, self._tick)

        self.get_logger().info(
            f'pos_to_twist: {pos_topic} + {odom_topic} → {vel_topic} '
            f'(kp_xy={self.kp_xy}, kp_z={self.kp_z}, '
            f'max_xy={self.max_xy}, max_z={self.max_z})')

    def _pos_cb(self, msg: Point):
        self.target = (float(msg.x), float(msg.y), float(msg.z))

    def _odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        self.pos = (float(p.x), float(p.y), float(p.z))
        if p.z > self.takeoff_z:
            self.in_air = True

    def _tick(self):
        if self.target is None or self.pos is None:
            return
        if not self.in_air and self.initial_takeoff:
            # control_services 이륙 트리거: 양의 linear.z 보내면 0.5m까지 상승
            cmd = Twist()
            cmd.linear.z = 0.5
            self.vel_pub.publish(cmd)
            return

        dx = self.target[0] - self.pos[0]
        dy = self.target[1] - self.pos[1]
        dz = self.target[2] - self.pos[2]

        vx = max(-self.max_xy, min(self.max_xy, self.kp_xy * dx))
        vy = max(-self.max_xy, min(self.max_xy, self.kp_xy * dy))
        vz = max(-self.max_z, min(self.max_z, self.kp_z * dz))

        # 수평 도달했으면 vx,vy=0
        if math.hypot(dx, dy) < self.reach:
            vx = 0.0
            vy = 0.0
        if abs(dz) < self.reach:
            vz = 0.0

        cmd = Twist()
        cmd.linear.x = vx
        cmd.linear.y = vy
        cmd.linear.z = vz
        self.vel_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = PosToTwistNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
