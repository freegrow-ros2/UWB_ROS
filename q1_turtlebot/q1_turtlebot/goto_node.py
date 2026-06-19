"""
UWB 좌표 GoTo — 터틀봇을 지정 UWB 월드 좌표로 자동 이동.

동작:
  1. /goal_pos 토픽으로 목표 (x, y) 수신
  2. 시리얼에서 UWB로 자기 위치 추적
  3. 목표 방향으로 회전 + 전진
  4. goal_tolerance 이내 도달 시 정지

시리얼 포맷 (자동 감지):
  TAG 모드:     POS,x,y,z,qf            (자기 위치만)
  LISTENER 모드: POS,idx,id,x,y,z,qf    (여러 태그 — robot_tag_id로 필터)

토픽:
  Sub: /goal_pos (geometry_msgs/Point)
       /odom (nav_msgs/Odometry)
  Pub: /cmd_vel (geometry_msgs/Twist)
       /goto/status (std_msgs/String)

사용 예:
  ros2 launch q1_turtlebot goto.launch.py
  ros2 topic pub --once /goal_pos geometry_msgs/Point "{x: 3.0, y: 2.0}"
"""

import math
import time
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

try:
    import serial
except ImportError:
    raise ImportError("pyserial required: pip3 install pyserial")


class GoToNode(Node):

    def __init__(self):
        super().__init__('goto_node')

        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('robot_tag_id', '')   # 빈값이면 TAG 모드 (자기 위치만)
        self.declare_parameter('goal_tolerance', 0.15)
        self.declare_parameter('max_speed', 0.15)
        self.declare_parameter('max_angular', 1.5)
        self.declare_parameter('kp_linear', 0.5)
        self.declare_parameter('kp_angular', 1.5)
        self.declare_parameter('qf_threshold', 30)
        self.declare_parameter('uwb_timeout_sec', 2.0)
        self.declare_parameter('rotate_only_threshold_deg', 30.0)

        self.port = self.get_parameter('serial_port').value
        self.baud = self.get_parameter('baud_rate').value
        self.robot_tag = self.get_parameter('robot_tag_id').value.strip().upper()
        self.tolerance = self.get_parameter('goal_tolerance').value
        self.max_speed = self.get_parameter('max_speed').value
        self.max_angular = self.get_parameter('max_angular').value
        self.kp_lin = self.get_parameter('kp_linear').value
        self.kp_ang = self.get_parameter('kp_angular').value
        self.qf_thresh = self.get_parameter('qf_threshold').value
        self.uwb_timeout = self.get_parameter('uwb_timeout_sec').value
        self.rotate_thresh = math.radians(
            self.get_parameter('rotate_only_threshold_deg').value)

        # 상태
        self.robot_pos = None
        self.robot_yaw = 0.0          # /odom yaw (로봇 로컬 프레임)
        self.uwb_heading = None       # UWB 움직임으로부터 추정된 heading (UWB world)
        self.uwb_heading_t = 0.0
        self.uwb_heading_max_age = 3.0  # 초, 이보다 오래되면 신뢰 안 함
        self.uwb_heading_min_move = 0.05  # m, 이 이상 움직여야 heading 갱신
        self.robot_qf = 0
        self.last_uwb_t = 0.0
        self.goal = None
        self._lock = threading.Lock()
        self._prev_robot = None
        self._max_jump = 0.5

        # ROS
        self.create_subscription(Point, '/goal_pos', self._goal_cb, 1)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/goto/status', 10)
        self.create_timer(0.1, self._control_loop)

        # 시리얼
        self.ser = None
        self._running = True
        self._connect_serial()

        self.get_logger().info(
            f'GoTo 시작  로봇태그={self.robot_tag or "(TAG mode)"}\n'
            f'  시리얼={self.port}  허용오차={self.tolerance}m\n'
            f'  최대속도={self.max_speed}m/s  최대회전={self.max_angular}rad/s')

    # --- 콜백 ---

    def _goal_cb(self, msg: Point):
        with self._lock:
            self.goal = (float(msg.x), float(msg.y))
        self.get_logger().info(f'새 목표 수신: ({msg.x:.2f}, {msg.y:.2f})')

    def _odom_cb(self, msg: Odometry):
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny_cosp, cosy_cosp)

    # --- 시리얼 ---

    def _connect_serial(self):
        try:
            self.ser = serial.Serial(
                port=self.port, baudrate=self.baud, timeout=1.0)
            self.ser.write(b'\r')
            time.sleep(0.3)
            self.ser.write(b'lep\r')
            time.sleep(0.3)
            self.ser.reset_input_buffer()
            self._read_thread = threading.Thread(
                target=self._read_loop, daemon=True)
            self._read_thread.start()
            self.get_logger().info(f'Serial connected: {self.port} @ {self.baud}')
        except serial.SerialException as e:
            self.get_logger().error(f'Serial failed: {e}')

    def _read_loop(self):
        while self._running and self.ser and self.ser.is_open:
            try:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                if not line.startswith('POS'):
                    continue
                self._parse_pos(line)
            except Exception as e:
                self.get_logger().warn(f'Parse error: {e}')

    def _parse_pos(self, line: str):
        parts = line.split(',')
        if parts[0] != 'POS':
            return
        try:
            if len(parts) >= 7:
                # LISTENER 모드: POS,idx,id,x,y,z,qf,...
                tag_id = parts[2].strip().upper()
                if self.robot_tag and tag_id != self.robot_tag:
                    return
                x = float(parts[3])
                y = float(parts[4])
                qf = int(parts[6])
            elif len(parts) == 5:
                # TAG 모드: POS,x,y,z,qf (자기 위치)
                x = float(parts[1])
                y = float(parts[2])
                qf = int(parts[4])
            else:
                return
        except (ValueError, IndexError):
            return

        if qf < self.qf_thresh:
            return

        with self._lock:
            prev = self._prev_robot
            if prev is not None:
                jump = math.hypot(x - prev[0], y - prev[1])
                if jump > self._max_jump:
                    return  # 점프 무시
                # UWB world 기준 heading 추정 (로봇이 움직였을 때만)
                move = math.hypot(x - prev[0], y - prev[1])
                if move > self.uwb_heading_min_move:
                    self.uwb_heading = math.atan2(y - prev[1], x - prev[0])
                    self.uwb_heading_t = time.time()
            self._prev_robot = (x, y)
            self.robot_pos = (x, y)
            self.robot_qf = qf
            self.last_uwb_t = time.time()

    # --- 제어 ---

    def _publish_status(self, text: str):
        self.status_pub.publish(String(data=text))

    def _stop(self):
        self.cmd_pub.publish(Twist())

    def _control_loop(self):
        with self._lock:
            robot_pos = self.robot_pos
            odom_yaw = self.robot_yaw
            uwb_heading = self.uwb_heading
            uwb_heading_t = self.uwb_heading_t
            qf = self.robot_qf
            last_t = self.last_uwb_t
            goal = self.goal

        # 헤딩 결정: 최근에 UWB로 추정된 heading이 있으면 우선 사용
        # 없으면 /odom yaw로 fallback (좌표 프레임 안 맞으면 부정확함)
        if uwb_heading is not None and (time.time() - uwb_heading_t) < self.uwb_heading_max_age:
            yaw = uwb_heading
            heading_src = 'UWB'
        else:
            yaw = odom_yaw
            heading_src = 'odom'

        if goal is None:
            self._stop()
            return

        if robot_pos is None:
            self._publish_status('WAIT_UWB')
            self._stop()
            return

        if time.time() - last_t > self.uwb_timeout:
            self._publish_status(f'UWB_TIMEOUT ({time.time()-last_t:.1f}s)')
            self._stop()
            return

        if qf < self.qf_thresh:
            self._publish_status(f'QF_LOW ({qf})')
            self._stop()
            return

        dx = goal[0] - robot_pos[0]
        dy = goal[1] - robot_pos[1]
        dist = math.hypot(dx, dy)

        if dist <= self.tolerance:
            self._stop()
            self._publish_status(f'ARRIVED  d={dist:.2f}m')
            return

        # 목표 방향
        target_yaw = math.atan2(dy, dx)
        yaw_err = target_yaw - yaw
        yaw_err = math.atan2(math.sin(yaw_err), math.cos(yaw_err))

        cmd = Twist()
        # 각도 큰 경우 회전만, 작은 경우 전진+회전
        if abs(yaw_err) > self.rotate_thresh:
            cmd.linear.x = 0.0
        else:
            cmd.linear.x = max(-self.max_speed,
                               min(self.max_speed, self.kp_lin * dist))
        cmd.angular.z = max(-self.max_angular,
                            min(self.max_angular, self.kp_ang * yaw_err))
        self.cmd_pub.publish(cmd)

        self._publish_status(
            f'GOTO  d={dist:.2f}m  yaw_err={math.degrees(yaw_err):+.0f}deg  '
            f'v={cmd.linear.x:.2f} ω={cmd.angular.z:+.2f}')

    def destroy_node(self):
        self._running = False
        if self.ser and self.ser.is_open:
            self.ser.close()
        self._stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GoToNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
