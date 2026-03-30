"""
EKF Estimator Node — Crazyflie 펌웨어 EKF 시뮬레이션.

실제 Crazyflie의 stabilizer.estimator=2 (EKF)를 시뮬레이션합니다.
UWB 위치를 IQR 필터로 전처리한 후 EKF에서 IMU/바로미터와 융합합니다.

실제 드론 적용 시:
  cf.param.set_value('stabilizer.estimator', '2')  # EKF 활성화
  cf.extpos.send_extpos(iqr_x, iqr_y, iqr_z)      # IQR 필터링된 위치 전송

센서 융합:
  예측(Prediction): IMU 가속도 → 상태 전파 (100Hz)
  업데이트(Update):
    - UWB 위치 (IQR 필터 후) → XY 보정 (10Hz)
    - 바로미터 → Z 보정 (50Hz)

상태 벡터: [x, y, z, vx, vy, vz]

Published topics:
  /cf0/ekf/pose           (Odometry)  EKF 추정 위치
  /cf0/ekf/status         (String)    EKF 상태 (variance 등)

Subscribed topics:
  q1/drone/cf0/pose       (Tag)       UWB 위치 (노이즈)
  /cf0/imu                (Imu)       IMU 데이터 (노이즈)
  /cf0/odom               (Odometry)  바로미터 시뮬레이션 (odom.z + noise)
"""

import math
from collections import deque

import numpy as np

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String, Empty
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

from q1_gateway_msgs.msg import Tag


class IQRFilter:
    """IQR 아웃라이어 필터 (UWB 전처리용)."""

    def __init__(self, window_size=20, k=1.5):
        self.k = k
        self.bufs = [deque(maxlen=window_size) for _ in range(3)]

    def update(self, x, y, z):
        vals = [x, y, z]
        for i, v in enumerate(vals):
            self.bufs[i].append(v)

        if len(self.bufs[0]) < 5:
            return [float(np.median(list(b))) for b in self.bufs]

        return [self._filter(list(b)) for b in self.bufs]

    def _filter(self, data):
        arr = np.array(data)
        q1, q3 = np.percentile(arr, [25, 75])
        iqr = q3 - q1
        inliers = arr[(arr >= q1 - self.k * iqr) &
                       (arr <= q3 + self.k * iqr)]
        return float(np.median(inliers)) if len(inliers) > 0 else float(np.median(arr))

    def reset(self):
        for b in self.bufs:
            b.clear()

    @property
    def outlier_count(self):
        if len(self.bufs[0]) < 5:
            return 0
        total = 0
        for b in self.bufs:
            arr = np.array(list(b))
            q1, q3 = np.percentile(arr, [25, 75])
            iqr = q3 - q1
            total += int(np.sum((arr < q1 - self.k * iqr) |
                                (arr > q3 + self.k * iqr)))
        return total


class EKFEstimatorNode(Node):
    """Crazyflie EKF 시뮬레이션: IQR + IMU + 바로미터 융합."""

    def __init__(self):
        super().__init__('ekf_estimator')

        # 파라미터
        self.declare_parameter('drone_id', 0)
        self.declare_parameter('ekf_rate', 100.0)
        self.declare_parameter('iqr_window_size', 20)
        self.declare_parameter('iqr_k', 1.5)
        self.declare_parameter('baro_noise_std', 0.02)
        self.declare_parameter('min_quality', 20)

        # EKF 프로세스 노이즈
        self.declare_parameter('process_noise_pos', 0.01)
        self.declare_parameter('process_noise_vel', 0.1)

        # EKF 측정 노이즈
        self.declare_parameter('uwb_meas_noise_xy', 0.10)  # ±10cm
        self.declare_parameter('uwb_meas_noise_z', 0.20)   # Z 정밀도 낮음
        self.declare_parameter('baro_meas_noise', 0.02)
        self.declare_parameter('imu_meas_noise', 0.1)

        drone_id = self.get_parameter('drone_id').value
        ekf_rate = self.get_parameter('ekf_rate').value
        iqr_window = self.get_parameter('iqr_window_size').value
        iqr_k = self.get_parameter('iqr_k').value
        self.baro_noise_std = self.get_parameter('baro_noise_std').value
        self.min_quality = self.get_parameter('min_quality').value

        q_pos = self.get_parameter('process_noise_pos').value
        q_vel = self.get_parameter('process_noise_vel').value
        self.r_uwb_xy = self.get_parameter('uwb_meas_noise_xy').value
        self.r_uwb_z = self.get_parameter('uwb_meas_noise_z').value
        self.r_baro = self.get_parameter('baro_meas_noise').value
        self.r_imu = self.get_parameter('imu_meas_noise').value

        self.prefix = f'cf{drone_id}'
        self.dt = 1.0 / ekf_rate

        # IQR 필터
        self.iqr = IQRFilter(window_size=iqr_window, k=iqr_k)

        # EKF 상태: [x, y, z, vx, vy, vz]
        self.x = np.zeros(6)
        self.P = np.eye(6) * 1.0  # 초기 공분산 (큰 불확실성)

        # 프로세스 노이즈 Q
        self.Q = np.diag([q_pos, q_pos, q_pos, q_vel, q_vel, q_vel])

        # 센서 데이터
        self.imu_accel = np.zeros(3)
        self.imu_received = False
        self.baro_z = 0.0
        self.baro_base = None
        self.baro_received = False
        self.uwb_received = False
        self.initialized = False

        # 통계
        self.var_history = deque(maxlen=20)

        # 퍼블리셔
        self.pub_pose = self.create_publisher(
            Odometry, f'/{self.prefix}/ekf/pose', 10)
        self.pub_status = self.create_publisher(
            String, f'/{self.prefix}/ekf/status', 10)
        self.tf_br = TransformBroadcaster(self)

        # 구독
        self.create_subscription(
            Tag, f'q1/drone/{self.prefix}/pose', self._uwb_cb, 10)
        self.create_subscription(
            Imu, f'/{self.prefix}/imu', self._imu_cb, 10)
        self.create_subscription(
            Odometry, f'/{self.prefix}/odom', self._odom_cb, 10)

        # EKF 리셋 토픽 (파라미터 변경 후 호출)
        self.create_subscription(
            Empty, f'/{self.prefix}/ekf/reset', self._reset_cb, 10)

        # 파라미터 변경 콜백
        self.add_on_set_parameters_callback(self._param_change_cb)

        # EKF 타이머
        self.create_timer(self.dt, self._ekf_step)
        self.create_timer(1.0, self._publish_status)

        self.get_logger().info(
            f'EKF Estimator: {self.prefix}  '
            f'IQR(w={iqr_window}, k={iqr_k})  '
            f'R_uwb_xy={self.r_uwb_xy}  R_baro={self.r_baro}  '
            f'rate={ekf_rate}Hz')

    # ── 리셋/파라미터 ──────────────────────────────────────

    def _reset_cb(self, msg):
        """EKF 상태 리셋 (kalman.resetEstimation 시뮬레이션)."""
        self.x = np.zeros(6)
        self.P = np.eye(6) * 1.0
        self.iqr.reset()
        self.initialized = False
        self.baro_base = None
        self.var_history.clear()
        self.get_logger().info('EKF 리셋')

    def _param_change_cb(self, params):
        """파라미터 동적 변경 시 EKF 행렬 업데이트."""
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == 'process_noise_pos':
                self.Q[0, 0] = self.Q[1, 1] = self.Q[2, 2] = p.value
            elif p.name == 'process_noise_vel':
                self.Q[3, 3] = self.Q[4, 4] = self.Q[5, 5] = p.value
            elif p.name == 'uwb_meas_noise_xy':
                self.r_uwb_xy = p.value
            elif p.name == 'uwb_meas_noise_z':
                self.r_uwb_z = p.value
            elif p.name == 'baro_meas_noise':
                self.r_baro = p.value
            elif p.name == 'imu_meas_noise':
                self.r_imu = p.value
        return SetParametersResult(successful=True)

    # ── 센서 콜백 ──────────────────────────────────────────

    def _uwb_cb(self, msg: Tag):
        """UWB → IQR 필터 → EKF 업데이트."""
        if msg.quality < self.min_quality:
            return

        # IQR 필터링
        fx, fy, fz = self.iqr.update(msg.x, msg.y, msg.z)

        if not self.initialized:
            self.x[:3] = [fx, fy, fz]
            self.initialized = True
            self.get_logger().info(
                f'EKF 초기화: ({fx:.2f}, {fy:.2f}, {fz:.2f})')
            return

        # EKF 측정 업데이트 — UWB XY
        H_xy = np.zeros((2, 6))
        H_xy[0, 0] = 1.0  # x
        H_xy[1, 1] = 1.0  # y
        z_meas = np.array([fx, fy])
        z_pred = H_xy @ self.x
        R_xy = np.diag([self.r_uwb_xy ** 2, self.r_uwb_xy ** 2])
        self._ekf_update(H_xy, z_meas, z_pred, R_xy)

        # UWB Z (낮은 정밀도)
        H_z = np.zeros((1, 6))
        H_z[0, 2] = 1.0
        R_z = np.array([[self.r_uwb_z ** 2]])
        self._ekf_update(H_z, np.array([fz]), H_z @ self.x, R_z)

        self.uwb_received = True

    def _imu_cb(self, msg: Imu):
        """IMU specific force (body frame) → 월드 프레임 가속도 변환."""
        # 쿼터니언으로 body→world 변환
        qx = msg.orientation.x
        qy = msg.orientation.y
        qz = msg.orientation.z
        qw = msg.orientation.w
        # 쿼터니언 → 회전 행렬
        R = np.array([
            [1-2*(qy*qy+qz*qz), 2*(qx*qy-qz*qw),   2*(qx*qz+qy*qw)],
            [2*(qx*qy+qz*qw),   1-2*(qx*qx+qz*qz), 2*(qy*qz-qx*qw)],
            [2*(qx*qz-qy*qw),   2*(qy*qz+qx*qw),   1-2*(qx*qx+qy*qy)],
        ])
        sf_body = np.array([
            msg.linear_acceleration.x,
            msg.linear_acceleration.y,
            msg.linear_acceleration.z,
        ])
        sf_world = R @ sf_body
        self.imu_accel = sf_world - np.array([0.0, 0.0, 9.81])
        self.imu_received = True

    def _odom_cb(self, msg: Odometry):
        """바로미터 시뮬레이션 (odom.z + noise) → EKF 업데이트."""
        raw_z = msg.pose.pose.position.z + np.random.normal(
            0.0, self.baro_noise_std)

        if self.baro_base is None:
            self.baro_base = raw_z

        self.baro_z = raw_z - self.baro_base
        self.baro_received = True

        if not self.initialized:
            return

        # EKF 측정 업데이트 — 바로미터 Z
        H = np.zeros((1, 6))
        H[0, 2] = 1.0
        R = np.array([[self.r_baro ** 2]])
        self._ekf_update(H, np.array([self.baro_z]), H @ self.x, R)

    # ── EKF ────────────────────────────────────────────────

    def _ekf_step(self):
        """EKF 예측 단계 (IMU 기반)."""
        if not self.initialized:
            return

        dt = self.dt

        # 상태 전이 행렬 F
        F = np.eye(6)
        F[0, 3] = dt  # x += vx * dt
        F[1, 4] = dt  # y += vy * dt
        F[2, 5] = dt  # z += vz * dt

        # IMU 가속도 입력
        if self.imu_received:
            # 속도 업데이트: v += a * dt
            self.x[3] += self.imu_accel[0] * dt
            self.x[4] += self.imu_accel[1] * dt
            self.x[5] += self.imu_accel[2] * dt

        # 위치 업데이트: pos += vel * dt
        self.x[0] += self.x[3] * dt
        self.x[1] += self.x[4] * dt
        self.x[2] += self.x[5] * dt

        # 공분산 전파
        self.P = F @ self.P @ F.T + self.Q * dt

        # 바닥 제한
        if self.x[2] < 0.0:
            self.x[2] = 0.0
            self.x[5] = max(0.0, self.x[5])

        # 추정 위치 발행
        self._publish_pose()

    def _ekf_update(self, H, z_meas, z_pred, R):
        """EKF 측정 업데이트 (표준 칼만 게인 계산)."""
        y = z_meas - z_pred  # innovation
        S = H @ self.P @ H.T + R  # innovation covariance
        try:
            K = self.P @ H.T @ np.linalg.inv(S)  # Kalman gain
        except np.linalg.LinAlgError:
            return

        self.x = self.x + K @ y
        I = np.eye(6)
        self.P = (I - K @ H) @ self.P

    def _publish_pose(self):
        """EKF 추정 위치 발행."""
        now = self.get_clock().now().to_msg()

        msg = Odometry()
        msg.header.stamp = now
        msg.header.frame_id = 'odom'
        msg.child_frame_id = f'{self.prefix}/ekf'
        msg.pose.pose.position.x = float(self.x[0])
        msg.pose.pose.position.y = float(self.x[1])
        msg.pose.pose.position.z = float(self.x[2])
        msg.pose.pose.orientation.w = 1.0
        msg.twist.twist.linear.x = float(self.x[3])
        msg.twist.twist.linear.y = float(self.x[4])
        msg.twist.twist.linear.z = float(self.x[5])
        # 공분산 (6x6의 대각 요소)
        for i in range(6):
            msg.pose.covariance[i * 7] = float(self.P[i, i])
        self.pub_pose.publish(msg)

        # TF
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'odom'
        t.child_frame_id = f'{self.prefix}/ekf'
        t.transform.translation.x = float(self.x[0])
        t.transform.translation.y = float(self.x[1])
        t.transform.translation.z = float(self.x[2])
        t.transform.rotation.w = 1.0
        self.tf_br.sendTransform(t)

    def _publish_status(self):
        """EKF 상태 (Crazyflie의 kalman.varPX/PY/PZ 시뮬레이션)."""
        if not self.initialized:
            return

        var_x = float(self.P[0, 0])
        var_y = float(self.P[1, 1])
        var_z = float(self.P[2, 2])

        self.var_history.append((var_x, var_y, var_z))

        # 수렴 판정 (실제 cflib와 동일: 10샘플 window, max-min < 0.001)
        converged = False
        if len(self.var_history) >= 10:
            recent = list(self.var_history)[-10:]
            vx_range = max(v[0] for v in recent) - min(v[0] for v in recent)
            vy_range = max(v[1] for v in recent) - min(v[1] for v in recent)
            vz_range = max(v[2] for v in recent) - min(v[2] for v in recent)
            converged = (vx_range < 0.001 and vy_range < 0.001 and
                         vz_range < 0.001)

        status = (
            f'EKF varP: ({var_x:.4f}, {var_y:.4f}, {var_z:.4f})  '
            f'pos: ({self.x[0]:.3f}, {self.x[1]:.3f}, {self.x[2]:.3f})  '
            f'converged: {converged}  '
            f'IQR outliers: {self.iqr.outlier_count}')

        msg = String()
        msg.data = status
        self.pub_status.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = EKFEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
