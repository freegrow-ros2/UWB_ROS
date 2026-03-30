"""
Crazyflie 2.1 Swarm Simulator — Full Rigid Body Dynamics.

Bitcraze 공식 Gazebo SDF 파라미터 기반 12-상태 강체 동역학:
  상태 = [x,y,z, vx,vy,vz, φ,θ,ψ, p,q,r]
  뉴턴-오일러 방정식: F=ma, τ=Iα+ω×(Iω)

물리 파라미터 (ros_gz_crazyflie model.sdf):
  질량 0.0282kg, Ixx=1.657e-5, Iyy=1.666e-5, Izz=2.926e-5
  모터상수 kf=1.28192e-8, 토크상수 km=0.005964552
  최대 ω=2618 rad/s, 암길이 0.031m (대각선)

Published topics:
  /cfN/odom   (Odometry)     Ground truth 위치/속도/자세
  /cfN/imu    (Imu)          가속도+자이로 (노이즈+바이어스)
  /drone_sim/markers (MarkerArray)  RViz 시각화

Subscribed topics:
  /cfN/cmd_pos (Point)  위치 명령
  /cfN/takeoff (Float32) 이륙
  /cfN/land    (Empty)   착륙
  /cfN/reset   (Empty)   리셋
"""

import math
from dataclasses import dataclass, field

import numpy as np

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point, TransformStamped, Quaternion
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, Empty, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster


# ── 12-상태 드론 ──────────────────────────────────────────────

@dataclass
class DroneState:
    """12-상태 강체 드론."""
    # 병진 (월드 프레임)
    pos: np.ndarray = field(default_factory=lambda: np.zeros(3))   # [x, y, z]
    vel: np.ndarray = field(default_factory=lambda: np.zeros(3))   # [vx, vy, vz]
    accel_world: np.ndarray = field(default_factory=lambda: np.zeros(3))

    # 회전 (오일러 ZYX: roll φ, pitch θ, yaw ψ)
    att: np.ndarray = field(default_factory=lambda: np.zeros(3))   # [φ, θ, ψ]
    omega: np.ndarray = field(default_factory=lambda: np.zeros(3)) # [p, q, r] body rates

    # 모터 (angular velocity, rad/s)
    motor_w: np.ndarray = field(default_factory=lambda: np.zeros(4))

    # 내장 컨트롤러 상태
    z_integral: float = 0.0
    vel_integral_xy: np.ndarray = field(default_factory=lambda: np.zeros(2))

    # 비행 상태
    flight_state: int = 0
    target: np.ndarray = field(default_factory=lambda: np.zeros(3))
    start_pos: np.ndarray = field(default_factory=lambda: np.zeros(3))

    # IMU 바이어스
    accel_bias: np.ndarray = field(default_factory=lambda: np.zeros(3))
    gyro_bias: np.ndarray = field(default_factory=lambda: np.zeros(3))


def _euler_to_quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return Quaternion(
        x=sr * cp * cy - cr * sp * sy,
        y=cr * sp * cy + sr * cp * sy,
        z=cr * cp * sy - sr * sp * cy,
        w=cr * cp * cy + sr * sp * sy)


def _rotation_matrix(phi, theta, psi):
    """ZYX 오일러 → 회전 행렬 (바디→월드)."""
    cr, sr = math.cos(phi), math.sin(phi)
    cp, sp = math.cos(theta), math.sin(theta)
    cy, sy = math.cos(psi), math.sin(psi)
    return np.array([
        [cy*cp,  cy*sp*sr - sy*cr,  cy*sp*cr + sy*sr],
        [sy*cp,  sy*sp*sr + cy*cr,  sy*sp*cr - cy*sr],
        [-sp,    cp*sr,             cp*cr],
    ])


# ── 메인 노드 ─────────────────────────────────────────────────

class CrazyflieSimNode(Node):
    LANDED, TAKING_OFF, HOVERING, MOVING, LANDING = range(5)
    STATE_NAMES = ['LANDED', 'TAKEOFF', 'HOVER', 'MOVING', 'LANDING']
    COLORS = [
        ColorRGBA(r=1.0, g=0.2, b=0.2, a=1.0),
        ColorRGBA(r=0.2, g=1.0, b=0.2, a=1.0),
        ColorRGBA(r=0.3, g=0.3, b=1.0, a=1.0),
        ColorRGBA(r=1.0, g=0.6, b=0.0, a=1.0),
        ColorRGBA(r=0.8, g=0.0, b=0.8, a=1.0),
    ]

    def __init__(self):
        super().__init__('crazyflie_sim')

        # ── 파라미터 선언 ──
        self.declare_parameter('num_drones', 5)
        self.declare_parameter('start_x', [-2.0, -1.0, 0.0, 1.0, 2.0])
        self.declare_parameter('start_y', [-2.0, -2.0, -2.0, -2.0, -2.0])
        self.declare_parameter('sim_rate', 50.0)
        self.declare_parameter('reached_threshold', 0.05)
        self.declare_parameter('extra_mass_ratio', 0.0)

        # CF2.1 강체 파라미터 (Bitcraze SDF)
        self.declare_parameter('mass', 0.0282)
        self.declare_parameter('gravity', 9.81)
        self.declare_parameter('Ixx', 1.6571710e-05)
        self.declare_parameter('Iyy', 1.6655602e-05)
        self.declare_parameter('Izz', 2.9261652e-05)
        self.declare_parameter('arm_length', 0.031)         # m (모터 중심까지)
        self.declare_parameter('kf', 1.28192e-08)           # 추력계수 N/(rad/s)²
        self.declare_parameter('km', 0.005964552)           # 토크/추력 비
        self.declare_parameter('max_motor_w', 2618.0)       # rad/s
        self.declare_parameter('motor_tau', 0.05)           # 모터 시상수
        self.declare_parameter('rotor_drag', 8.06428e-05)   # 회전 항력 계수
        self.declare_parameter('drag_xy', 0.5)
        self.declare_parameter('drag_z', 0.3)

        # 내장 컨트롤러 (Bitcraze pid_controller.py 기반)
        self.declare_parameter('ctrl_kp_xy', 2.0)
        self.declare_parameter('ctrl_kd_xy', 0.5)
        self.declare_parameter('ctrl_kp_z', 15.0)
        self.declare_parameter('ctrl_ki_z', 5.0)
        self.declare_parameter('ctrl_kd_z', 20.0)
        self.declare_parameter('ctrl_kp_att_rp', 0.5)
        self.declare_parameter('ctrl_kd_att_rp', 0.1)
        self.declare_parameter('ctrl_kp_att_y', 1.0)
        self.declare_parameter('ctrl_kd_att_y', 0.5)

        # IMU 노이즈
        self.declare_parameter('imu_accel_noise_std', 0.1)
        self.declare_parameter('imu_gyro_noise_std', 0.01)
        self.declare_parameter('imu_accel_bias', 0.02)
        self.declare_parameter('imu_bias_drift', 0.0001)

        # ── 파라미터 읽기 ──
        self.n = self.get_parameter('num_drones').value
        self.start_x_list = self.get_parameter('start_x').value
        self.start_y_list = self.get_parameter('start_y').value
        sim_rate = self.get_parameter('sim_rate').value
        self.dt = 1.0 / sim_rate
        self.threshold = self.get_parameter('reached_threshold').value
        extra_mass = self.get_parameter('extra_mass_ratio').value

        base_mass = self.get_parameter('mass').value
        self.mass = base_mass * (1.0 + extra_mass)
        self.g = self.get_parameter('gravity').value

        # 관성 행렬 (UWB 태그 질량 비례 증가)
        mass_scale = 1.0 + extra_mass
        self.I = np.diag([
            self.get_parameter('Ixx').value * mass_scale,
            self.get_parameter('Iyy').value * mass_scale,
            self.get_parameter('Izz').value * mass_scale,
        ])
        self.I_inv = np.linalg.inv(self.I)

        self.arm = self.get_parameter('arm_length').value
        self.kf = self.get_parameter('kf').value
        self.km_ratio = self.get_parameter('km').value
        self.max_w = self.get_parameter('max_motor_w').value
        self.motor_tau = self.get_parameter('motor_tau').value
        self.rotor_drag = self.get_parameter('rotor_drag').value
        self.drag_xy = self.get_parameter('drag_xy').value
        self.drag_z = self.get_parameter('drag_z').value

        # 유도 상수
        self.max_thrust_per_motor = self.kf * self.max_w**2  # N
        self.max_thrust_total = 4 * self.max_thrust_per_motor
        self.hover_thrust = self.mass * self.g  # N
        self.hover_w = math.sqrt(self.hover_thrust / (4 * self.kf))  # rad/s

        # 모터 배치 (X 형 CF2.1): 각 모터 위치 [x, y] 와 회전 방향
        # m1: 앞-우(+x,-y) CW, m2: 뒤-우(-x,-y) CCW
        # m3: 뒤-좌(-x,+y) CW, m4: 앞-좌(+x,+y) CCW
        L = self.arm  # 0.031m
        self.motor_pos = np.array([
            [+L, -L],  # m1
            [-L, -L],  # m2
            [-L, +L],  # m3
            [+L, +L],  # m4
        ])
        self.motor_dir = np.array([+1, -1, +1, -1])  # CW=+1, CCW=-1

        # Allocation matrix: [F,τx,τy,τz] = A @ [w1²,...,w4²]
        A = np.zeros((4, 4))
        for i in range(4):
            A[0, i] = self.kf
            A[1, i] = -self.kf * self.motor_pos[i][1]  # roll
            A[2, i] = self.kf * self.motor_pos[i][0]    # pitch
            A[3, i] = self.motor_dir[i] * self.km_ratio * self.kf  # yaw
        self.alloc_inv = np.linalg.inv(A)  # w² = A_inv @ [F,τx,τy,τz]

        # 컨트롤러 게인
        self.kp_xy = self.get_parameter('ctrl_kp_xy').value
        self.kd_xy = self.get_parameter('ctrl_kd_xy').value
        self.kp_z = self.get_parameter('ctrl_kp_z').value
        self.ki_z = self.get_parameter('ctrl_ki_z').value
        self.kd_z = self.get_parameter('ctrl_kd_z').value
        self.kp_att_rp = self.get_parameter('ctrl_kp_att_rp').value
        self.kd_att_rp = self.get_parameter('ctrl_kd_att_rp').value
        self.kp_att_y = self.get_parameter('ctrl_kp_att_y').value
        self.kd_att_y = self.get_parameter('ctrl_kd_att_y').value

        # IMU
        self.imu_accel_noise = self.get_parameter('imu_accel_noise_std').value
        self.imu_gyro_noise = self.get_parameter('imu_gyro_noise_std').value
        imu_bias_init = self.get_parameter('imu_accel_bias').value
        self.imu_bias_drift = self.get_parameter('imu_bias_drift').value

        # ── 드론 초기화 ──
        self.drones: list[DroneState] = []
        for i in range(self.n):
            x = self.start_x_list[i] if i < len(self.start_x_list) else float(i)
            y = self.start_y_list[i] if i < len(self.start_y_list) else 0.0
            d = DroneState()
            d.pos = np.array([x, y, 0.0])
            d.target = np.array([x, y, 0.0])
            d.start_pos = np.array([x, y, 0.0])
            d.accel_bias = np.random.uniform(-imu_bias_init, imu_bias_init, 3)
            d.gyro_bias = np.random.uniform(-0.002, 0.002, 3)
            self.drones.append(d)

        # ── ROS2 인터페이스 ──
        self.pub_odom = []
        self.pub_imu = []
        for i in range(self.n):
            self.pub_odom.append(
                self.create_publisher(Odometry, f'/cf{i}/odom', 10))
            self.pub_imu.append(
                self.create_publisher(Imu, f'/cf{i}/imu', 10))
            self.create_subscription(
                Point, f'/cf{i}/cmd_pos',
                lambda msg, idx=i: self._cmd_pos_cb(msg, idx), 10)
            self.create_subscription(
                Float32, f'/cf{i}/takeoff',
                lambda msg, idx=i: self._takeoff_cb(msg, idx), 10)
            self.create_subscription(
                Empty, f'/cf{i}/land',
                lambda msg, idx=i: self._land_cb(msg, idx), 10)
            self.create_subscription(
                Empty, f'/cf{i}/reset',
                lambda msg, idx=i: self._reset_cb(msg, idx), 10)

        self.pub_markers = self.create_publisher(
            MarkerArray, '/drone_sim/markers', 10)
        self.tf_br = TransformBroadcaster(self)

        self.create_timer(self.dt, self._sim_step)
        self.create_timer(0.1, self._publish_viz)

        tw = self.max_thrust_total / (self.mass * self.g)
        self.get_logger().info(
            f'═══ CF2.1 Full Rigid Body Dynamics ═══\n'
            f'  drones={self.n}  mass={self.mass:.4f}kg  T/W={tw:.2f}\n'
            f'  I=({self.I[0,0]:.2e}, {self.I[1,1]:.2e}, {self.I[2,2]:.2e})\n'
            f'  arm={self.arm}m  kf={self.kf:.2e}  km={self.km_ratio}\n'
            f'  hover_ω={self.hover_w:.0f} rad/s  max_ω={self.max_w}\n'
            f'  motor_τ={self.motor_tau}s  rate={sim_rate}Hz')

    # ── 콜백 ──────────────────────────────────────────────────

    def _reset_cb(self, _msg: Empty, idx: int):
        d = self.drones[idx]
        sx = self.start_x_list[idx] if idx < len(self.start_x_list) else float(idx)
        sy = self.start_y_list[idx] if idx < len(self.start_y_list) else 0.0
        d.pos = np.array([sx, sy, 0.0])
        d.vel = np.zeros(3)
        d.accel_world = np.zeros(3)
        d.att = np.zeros(3)
        d.omega = np.zeros(3)
        d.motor_w = np.zeros(4)
        d.z_integral = 0.0
        d.vel_integral_xy = np.zeros(2)
        d.target = np.array([sx, sy, 0.0])
        d.start_pos = np.array([sx, sy, 0.0])
        d.flight_state = self.LANDED

    def _cmd_pos_cb(self, msg: Point, idx: int):
        d = self.drones[idx]
        if d.flight_state == self.LANDED:
            return
        d.target = np.array([msg.x, msg.y, msg.z])
        d.flight_state = self.MOVING

    def _takeoff_cb(self, msg: Float32, idx: int):
        d = self.drones[idx]
        if d.flight_state != self.LANDED:
            return
        height = max(0.1, msg.data)
        d.target = np.array([d.pos[0], d.pos[1], height])
        d.flight_state = self.TAKING_OFF
        self.get_logger().info(f'cf{idx}: takeoff -> {height:.2f}m')

    def _land_cb(self, _msg: Empty, idx: int):
        d = self.drones[idx]
        if d.flight_state == self.LANDED:
            return
        d.target = np.array([d.pos[0], d.pos[1], 0.0])
        d.flight_state = self.LANDING
        self.get_logger().info(f'cf{idx}: landing')

    # ── 물리 시뮬 ─────────────────────────────────────────────

    def _sim_step(self):
        stamp = self.get_clock().now().to_msg()
        for i in range(self.n):
            d = self.drones[i]
            self._update_dynamics(d)
            self._publish_odom(i, d, stamp)
            self._publish_imu(i, d, stamp)
            self._publish_tf(i, d, stamp)

    def _update_dynamics(self, d: DroneState):
        # 500Hz 내부 sub-stepping (50Hz 타이머에서 10번 반복)
        n_sub = 10
        sub_dt = self.dt / n_sub

        if d.flight_state == self.LANDED:
            d.vel = np.zeros(3)
            d.accel_world = np.zeros(3)
            d.motor_w = np.zeros(4)
            d.att = np.zeros(3)
            d.omega = np.zeros(3)
            d.z_integral = 0.0
            return

        pos_err = d.target - d.pos

        for _ in range(n_sub):
            phi, theta, psi = d.att
            p, q, r = d.omega

            # ═══ 1. 위치→속도 컨트롤러 (외부 루프) ═══
            pos_err = d.target - d.pos
            vel_des = np.array([
                np.clip(self.kp_xy * pos_err[0], -0.5, 0.5),
                np.clip(self.kp_xy * pos_err[1], -0.5, 0.5),
            ])

            # ═══ 2. 속도→자세 컨트롤러 ═══
            vel_err = vel_des - d.vel[:2]
            pitch_des = np.clip(
                self.kp_att_rp * vel_err[0] - self.kd_att_rp * d.vel[0],
                -0.3, 0.3)
            roll_des = np.clip(
                -(self.kp_att_rp * vel_err[1] - self.kd_att_rp * d.vel[1]),
                -0.3, 0.3)

            # ═══ 3. 자세→토크 컨트롤러 (직접 토크 계산) ═══
            # 원하는 토크 [N·m] = I * (kp*(att_des-att) - kd*omega)
            tau_des = np.array([
                self.I[0, 0] * (250.0 * (roll_des - phi) - 30.0 * p),
                self.I[1, 1] * (250.0 * (pitch_des - theta) - 30.0 * q),
                self.I[2, 2] * (100.0 * (0.0 - psi) - 20.0 * r),
            ])

            # ═══ 4. 고도 PID → 총 추력 [N] + cos(tilt) 보상 ═══
            z_err = d.target[2] - d.pos[2]
            d.z_integral = np.clip(d.z_integral + z_err * sub_dt, -0.2, 0.2)
            cos_tilt = max(0.5, math.cos(phi) * math.cos(theta))
            F_des = (self.mass * self.g
                     + self.kp_z * z_err * self.mass
                     + self.ki_z * d.z_integral * self.mass
                     + self.kd_z * (-d.vel[2]) * self.mass) / cos_tilt
            F_des = np.clip(F_des, 0.0, self.max_thrust_total)

            # ═══ 5. 토크+추력 → 모터 RPM (정확한 allocation) ═══
            # A_inv @ [F, τx, τy, τz] = [w1², w2², w3², w4²]
            wrench = np.array([F_des, tau_des[0], tau_des[1], tau_des[2]])
            w_sq_des = self.alloc_inv @ wrench
            w_sq_des = np.clip(w_sq_des, 0.0, self.max_w**2)
            w_cmds = np.sqrt(w_sq_des)

            # ═══ 6. 모터 동역학 ═══
            alpha_m = sub_dt / (self.motor_tau + sub_dt)
            d.motor_w += alpha_m * (w_cmds - d.motor_w)
            d.motor_w = np.clip(d.motor_w, 0.0, self.max_w)

            # ═══ 7. 추력 & 토크 (물리) ═══
            thrusts = self.kf * d.motor_w**2
            total_F = float(np.sum(thrusts))
            tau_body = np.zeros(3)
            for i in range(4):
                tau_body[0] += thrusts[i] * (-self.motor_pos[i][1])
                tau_body[1] += thrusts[i] * self.motor_pos[i][0]
                tau_body[2] += self.motor_dir[i] * self.km_ratio * thrusts[i]

            # ═══ 8. 회전 동역학: τ = Iα + ω×(Iω) ═══
            Iw = self.I @ d.omega
            alpha_rot = self.I_inv @ (tau_body - np.cross(d.omega, Iw))
            d.omega += alpha_rot * sub_dt
            d.omega = np.clip(d.omega, -50.0, 50.0)

            # ═══ 9. 자세 운동학 ═══
            sp, cp = math.sin(phi), math.cos(phi)
            tt = math.tan(theta) if abs(theta) < 1.4 else math.copysign(5.0, theta)
            ct = math.cos(theta) if abs(math.cos(theta)) > 0.01 else 0.01
            d.att[0] += (p + (q * sp + r * cp) * tt) * sub_dt
            d.att[1] += (q * cp - r * sp) * sub_dt
            d.att[2] += ((q * sp + r * cp) / ct) * sub_dt
            for i in range(3):
                while d.att[i] > math.pi:
                    d.att[i] -= 2 * math.pi
                while d.att[i] < -math.pi:
                    d.att[i] += 2 * math.pi

            # ═══ 10. 병진 동역학 ═══
            R = _rotation_matrix(d.att[0], d.att[1], d.att[2])
            thrust_world = R @ np.array([0.0, 0.0, total_F])
            d.accel_world = (thrust_world / self.mass
                             + np.array([0.0, 0.0, -self.g])
                             + np.array([-self.drag_xy * d.vel[0],
                                         -self.drag_xy * d.vel[1],
                                         -self.drag_z * d.vel[2]]))
            d.vel += d.accel_world * sub_dt
            d.pos += d.vel * sub_dt

            # ═══ 11. 바닥 클램프 (sub-step 내) ═══
            if d.pos[2] < 0.0:
                d.pos[2] = 0.0
                if d.vel[2] < 0.0:
                    d.vel[2] = 0.0

        # ═══ 12. 바닥 접촉 처리 (sub-step 후 1회) ═══
        if d.pos[2] <= 0.001:
            d.omega = np.zeros(3)
            d.att[0] = 0.0
            d.att[1] = 0.0
            d.z_integral = 0.0

        # ═══ 13. 상태 전이 ═══
        dist = float(np.linalg.norm(pos_err))
        if d.flight_state == self.TAKING_OFF:
            if d.pos[2] > d.target[2] * 0.95 and abs(d.vel[2]) < 0.05:
                d.flight_state = self.HOVERING
        elif d.flight_state == self.MOVING:
            if dist < 0.15:
                d.flight_state = self.HOVERING
        elif d.flight_state == self.LANDING:
            if d.pos[2] < 0.01 and abs(d.vel[2]) < 0.01:
                d.pos[2] = 0.0
                d.vel = np.zeros(3)
                d.omega = np.zeros(3)
                d.flight_state = self.LANDED

    # ── 퍼블리셔 ──────────────────────────────────────────────

    def _publish_odom(self, i: int, d: DroneState, stamp):
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = 'odom'
        msg.child_frame_id = f'cf{i}/base_link'
        msg.pose.pose.position.x = float(d.pos[0])
        msg.pose.pose.position.y = float(d.pos[1])
        msg.pose.pose.position.z = float(d.pos[2])
        msg.pose.pose.orientation = _euler_to_quat(*d.att.tolist())
        msg.twist.twist.linear.x = float(d.vel[0])
        msg.twist.twist.linear.y = float(d.vel[1])
        msg.twist.twist.linear.z = float(d.vel[2])
        msg.twist.twist.angular.x = float(d.omega[0])
        msg.twist.twist.angular.y = float(d.omega[1])
        msg.twist.twist.angular.z = float(d.omega[2])
        self.pub_odom[i].publish(msg)

    def _publish_imu(self, i: int, d: DroneState, stamp):
        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = f'cf{i}/base_link'

        # 바이어스 드리프트
        d.accel_bias += np.random.normal(0.0, self.imu_bias_drift, 3) * self.dt
        d.gyro_bias += np.random.normal(0.0, self.imu_bias_drift * 0.1, 3) * self.dt

        # Specific force (월드) = accel + g
        sf_world = d.accel_world + np.array([0.0, 0.0, self.g])

        # 바디 프레임으로 변환
        R = _rotation_matrix(d.att[0], d.att[1], d.att[2])
        sf_body = R.T @ sf_world

        # 가속도 = specific force + 바이어스 + 노이즈
        accel_meas = sf_body + d.accel_bias + np.random.normal(
            0.0, self.imu_accel_noise, 3)
        msg.linear_acceleration.x = float(accel_meas[0])
        msg.linear_acceleration.y = float(accel_meas[1])
        msg.linear_acceleration.z = float(accel_meas[2])

        # 자이로 = 바디 각속도 + 바이어스 + 노이즈
        gyro_meas = d.omega + d.gyro_bias + np.random.normal(
            0.0, self.imu_gyro_noise, 3)
        msg.angular_velocity.x = float(gyro_meas[0])
        msg.angular_velocity.y = float(gyro_meas[1])
        msg.angular_velocity.z = float(gyro_meas[2])

        msg.orientation = _euler_to_quat(*d.att.tolist())
        self.pub_imu[i].publish(msg)

    def _publish_tf(self, i: int, d: DroneState, stamp):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = f'cf{i}/base_link'
        t.transform.translation.x = float(d.pos[0])
        t.transform.translation.y = float(d.pos[1])
        t.transform.translation.z = float(d.pos[2])
        t.transform.rotation = _euler_to_quat(*d.att.tolist())
        self.tf_br.sendTransform(t)

    # ── 시각화 ─────────────────────────────────────────────────

    def _publish_viz(self):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()

        for i in range(self.n):
            d = self.drones[i]
            color = self.COLORS[i % len(self.COLORS)]
            cx, cy, z = float(d.pos[0]), float(d.pos[1]), float(d.pos[2])
            arm = 0.046
            phi, theta = float(d.att[0]), float(d.att[1])

            # 드론 바디 (십자 + 자세 반영)
            body = Marker()
            body.header.frame_id = 'odom'
            body.header.stamp = now
            body.ns = 'drone_body'
            body.id = i
            body.type = Marker.LINE_LIST
            body.action = Marker.ADD
            body.pose.orientation.w = 1.0
            body.scale.x = 0.02
            body.points.extend([
                Point(x=cx - arm * math.cos(theta), y=cy,
                      z=z + arm * math.sin(theta)),
                Point(x=cx + arm * math.cos(theta), y=cy,
                      z=z - arm * math.sin(theta)),
                Point(x=cx, y=cy - arm * math.cos(phi),
                      z=z - arm * math.sin(phi)),
                Point(x=cx, y=cy + arm * math.cos(phi),
                      z=z + arm * math.sin(phi)),
            ])
            body.color = color
            ma.markers.append(body)

            # 프로펠러
            for j, (ox, oy) in enumerate(
                    [(-arm, 0), (arm, 0), (0, -arm), (0, arm)]):
                prop = Marker()
                prop.header.frame_id = 'odom'
                prop.header.stamp = now
                prop.ns = f'prop_{j}'
                prop.id = i
                prop.type = Marker.CYLINDER
                prop.action = Marker.ADD
                prop.pose.position.x = cx + ox
                prop.pose.position.y = cy + oy
                prop.pose.position.z = z + 0.005
                prop.pose.orientation.w = 1.0
                prop.scale.x = prop.scale.y = 0.04
                prop.scale.z = 0.003
                prop.color = ColorRGBA(
                    r=color.r * 0.7, g=color.g * 0.7,
                    b=color.b * 0.7, a=0.7)
                ma.markers.append(prop)

            # 라벨
            label = Marker()
            label.header.frame_id = 'odom'
            label.header.stamp = now
            label.ns = 'drone_label'
            label.id = i
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = cx
            label.pose.position.y = cy
            label.pose.position.z = z + 0.12
            label.pose.orientation.w = 1.0
            label.scale.z = 0.08
            label.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            rp_deg = math.degrees(math.sqrt(phi**2 + theta**2))
            state_name = self.STATE_NAMES[d.flight_state]
            label.text = (f'cf{i} [{state_name}] {z:.2f}m '
                          f'tilt={rp_deg:.1f}°')
            ma.markers.append(label)

            # 랜딩패드
            pad = Marker()
            pad.header.frame_id = 'odom'
            pad.header.stamp = now
            pad.ns = 'landing_pad'
            pad.id = i
            pad.type = Marker.CYLINDER
            pad.action = Marker.ADD
            pad.pose.position.x = float(d.start_pos[0])
            pad.pose.position.y = float(d.start_pos[1])
            pad.pose.position.z = 0.005
            pad.pose.orientation.w = 1.0
            pad.scale.x = pad.scale.y = 0.15
            pad.scale.z = 0.005
            pad.color = ColorRGBA(
                r=color.r * 0.5, g=color.g * 0.5,
                b=color.b * 0.5, a=0.4)
            ma.markers.append(pad)

        self.pub_markers.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = CrazyflieSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
