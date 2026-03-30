"""
5대 동시 병렬 PID/EKF 튜닝 노드.

5대 Crazyflie를 동시에 운용하여 각각 다른 파라미터로 호버링 테스트.
라운드 간 완전 초기화 (위치/속도/EKF/IQR/PID 리셋).

사용법:
  ros2 launch q1_uwb_sim parallel_tune.launch.py mode:=pid
  ros2 launch q1_uwb_sim parallel_tune.launch.py mode:=ekf
"""

import math
from collections import deque

import numpy as np

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, Empty, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from q1_gateway_msgs.msg import Tag


# ── 내장 필터/컨트롤러 ──────────────────────────────────

class IQRFilter:
    def __init__(self, window=20, k=1.5):
        self.k = k
        self.bufs = [deque(maxlen=window) for _ in range(3)]

    def update(self, x, y, z):
        for i, v in enumerate([x, y, z]):
            self.bufs[i].append(v)
        if len(self.bufs[0]) < 5:
            return [float(np.median(list(b))) for b in self.bufs]
        return [self._filt(list(b)) for b in self.bufs]

    def _filt(self, data):
        arr = np.array(data)
        q1, q3 = np.percentile(arr, [25, 75])
        iqr = q3 - q1
        inl = arr[(arr >= q1 - self.k * iqr) & (arr <= q3 + self.k * iqr)]
        return float(np.median(inl)) if len(inl) > 0 else float(np.median(arr))

    def reset(self):
        for b in self.bufs:
            b.clear()


class EKFCore:
    def __init__(self, q_pos=0.02, q_vel=0.20, r_uwb=0.10, r_uwb_z=0.20,
                 r_baro=0.02, baro_noise=0.02):
        self.r_uwb = r_uwb
        self.r_uwb_z = r_uwb_z
        self.r_baro = r_baro
        self.baro_noise = baro_noise
        self.Q = np.diag([q_pos, q_pos, q_pos, q_vel, q_vel, q_vel])
        self.x = np.zeros(6)
        self.P = np.eye(6) * 1.0
        self.imu_accel_world = np.zeros(3)  # 월드 프레임 가속도
        self.baro_base = None
        self.initialized = False

    def reset(self):
        self.x = np.zeros(6)
        self.P = np.eye(6) * 1.0
        self.imu_accel_world = np.zeros(3)
        self.baro_base = None
        self.initialized = False

    def set_params(self, q_pos, q_vel, r_uwb, r_baro):
        self.Q = np.diag([q_pos, q_pos, q_pos, q_vel, q_vel, q_vel])
        self.r_uwb = r_uwb
        self.r_baro = r_baro

    def feed_imu(self, ax, ay, az, qx, qy, qz, qw):
        """Body frame specific force → 월드 프레임 가속도 변환."""
        # 쿼터니언 → 회전행렬 (body→world)
        R = np.array([
            [1-2*(qy*qy+qz*qz), 2*(qx*qy-qz*qw),   2*(qx*qz+qy*qw)],
            [2*(qx*qy+qz*qw),   1-2*(qx*qx+qz*qz), 2*(qy*qz-qx*qw)],
            [2*(qx*qz-qy*qw),   2*(qy*qz+qx*qw),   1-2*(qx*qx+qy*qy)],
        ])
        sf_body = np.array([ax, ay, az])
        sf_world = R @ sf_body
        # 월드 프레임 가속도 = specific force - gravity
        self.imu_accel_world = sf_world - np.array([0.0, 0.0, 9.81])

    def feed_baro(self, odom_z):
        raw = odom_z + np.random.normal(0.0, self.baro_noise)
        if self.baro_base is None:
            self.baro_base = raw
        baro_z = raw - self.baro_base
        if not self.initialized:
            return
        H = np.zeros((1, 6))
        H[0, 2] = 1.0
        R = np.array([[self.r_baro ** 2]])
        self._update(H, np.array([baro_z]), H @ self.x, R)

    def feed_uwb(self, fx, fy, fz):
        if not self.initialized:
            self.x[:3] = [fx, fy, fz]
            self.initialized = True
            return
        H_xy = np.zeros((2, 6))
        H_xy[0, 0] = H_xy[1, 1] = 1.0
        R_xy = np.diag([self.r_uwb ** 2, self.r_uwb ** 2])
        self._update(H_xy, np.array([fx, fy]), H_xy @ self.x, R_xy)
        H_z = np.zeros((1, 6))
        H_z[0, 2] = 1.0
        R_z = np.array([[self.r_uwb_z ** 2]])
        self._update(H_z, np.array([fz]), H_z @ self.x, R_z)

    def predict(self, dt):
        if not self.initialized:
            return
        F = np.eye(6)
        F[0, 3] = F[1, 4] = F[2, 5] = dt
        self.x[3:6] += self.imu_accel_world * dt
        self.x[:3] += self.x[3:6] * dt
        self.P = F @ self.P @ F.T + self.Q * dt
        if self.x[2] < 0:
            self.x[2] = 0.0
            self.x[5] = max(0.0, self.x[5])

    def _update(self, H, z_meas, z_pred, R):
        S = H @ self.P @ H.T + R
        try:
            K = self.P @ H.T @ np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return
        self.x += K @ (z_meas - z_pred)
        self.P = (np.eye(6) - K @ H) @ self.P

    @property
    def pos(self):
        return [float(self.x[0]), float(self.x[1]), float(self.x[2])]


class PID:
    def __init__(self, kp, ki, kd, out_min=-0.3, out_max=0.3, i_max=1.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_min, self.out_max, self.i_max = out_min, out_max, i_max
        self.integral = self.prev_err = self.prev_d = 0.0

    def reset(self):
        self.integral = self.prev_err = self.prev_d = 0.0

    def compute(self, error, dt):
        p = self.kp * error
        self.integral = max(-self.i_max, min(self.i_max, self.integral + error * dt))
        i = self.ki * self.integral
        raw_d = (error - self.prev_err) / dt if dt > 0 else 0.0
        self.prev_d = 0.2 * raw_d + 0.8 * self.prev_d
        d = self.kd * self.prev_d
        self.prev_err = error
        return max(self.out_min, min(self.out_max, p + i + d))


# ── 드론 슬롯 ───────────────────────────────────────────

class DroneSlot:
    IDLE, TAKEOFF, STABILIZE, HOVERING, DONE = range(5)

    def __init__(self, idx, start_x, start_y):
        self.idx = idx
        self.start_pos = [start_x, start_y]
        self.active = False
        self.iqr = IQRFilter()
        self.ekf = EKFCore()
        self.z_pid = PID(1.0, 0.1, 0.4)
        self.x_pid = PID(1.0, 0.1, 0.5)
        self.y_pid = PID(1.0, 0.1, 0.5)
        self.state = self.IDLE
        self.gt_pos = [start_x, start_y, 0.0]
        self.hover_start = None
        self.z_history = deque(maxlen=5000)
        self.xy_err_history = deque(maxlen=500)
        self.params = {}
        self.label = ''

    def full_reset(self):
        self.iqr.reset()
        self.ekf.reset()
        self.z_pid.reset()
        self.x_pid.reset()
        self.y_pid.reset()
        self.state = self.IDLE
        self.gt_pos = [self.start_pos[0], self.start_pos[1], 0.0]
        self.hover_start = None
        self.z_history.clear()
        self.xy_err_history.clear()

    def set_pid(self, kp, ki, kd):
        self.z_pid = PID(kp, ki, kd)

    def set_ekf_params(self, q_pos, q_vel, r_uwb, r_baro):
        self.ekf.set_params(q_pos, q_vel, r_uwb, r_baro)

    def metrics(self, target_z):
        if not self.z_history:
            return None
        zd = list(self.z_history)
        gt_z = [d[1] for d in zd]
        max_z = max(gt_z)
        overshoot = max(0.0, (max_z - target_z) / target_z * 100.0)
        band = target_z * 0.05
        settling = 0.0
        for i in range(len(gt_z) - 1, -1, -1):
            if abs(gt_z[i] - target_z) > band:
                settling = zd[i][0]
                break
        n_ss = max(1, len(gt_z) // 2)
        ss = [abs(z - target_z) for z in gt_z[-n_ss:]]
        xy_mean = float(np.mean(list(self.xy_err_history))) if self.xy_err_history else 0.0
        return {
            'overshoot': overshoot, 'settling': settling,
            'ss_mean': float(np.mean(ss)), 'ss_std': float(np.std(ss)),
            'xy_err': xy_mean,
        }


# ── 메인 노드 ───────────────────────────────────────────

class ParallelTuneNode(Node):
    NUM_DRONES = 5
    # 라운드 상태
    R_IDLE, R_RESETTING, R_TAKEOFF, R_STABILIZE, R_HOVERING, R_LANDING, R_DONE = range(7)

    def __init__(self):
        super().__init__('parallel_tune')

        self.declare_parameter('mode', 'pid')  # 'pid' or 'ekf'
        self.declare_parameter('takeoff_height', 0.5)
        self.declare_parameter('hover_duration', 10.0)
        self.declare_parameter('control_rate', 50.0)
        self.declare_parameter('ekf_rate', 100.0)
        # EKF 기본값 (EKF 튜닝 시에는 이것이 스윕됨)
        self.declare_parameter('ekf_q_pos', 0.020)
        self.declare_parameter('ekf_q_vel', 0.20)
        self.declare_parameter('ekf_r_uwb', 0.10)
        self.declare_parameter('ekf_r_baro', 0.02)
        # PID 기본값 (PID 튜닝 시에는 이것이 스윕됨)
        self.declare_parameter('pid_kp', 1.000)
        self.declare_parameter('pid_ki', 0.100)
        self.declare_parameter('pid_kd', 0.400)

        self.mode = self.get_parameter('mode').value
        self.target_z = self.get_parameter('takeoff_height').value
        self.hover_dur = self.get_parameter('hover_duration').value
        ctrl_rate = self.get_parameter('control_rate').value
        ekf_rate = self.get_parameter('ekf_rate').value
        self.base_ekf = {
            'q_pos': self.get_parameter('ekf_q_pos').value,
            'q_vel': self.get_parameter('ekf_q_vel').value,
            'r_uwb': self.get_parameter('ekf_r_uwb').value,
            'r_baro': self.get_parameter('ekf_r_baro').value,
        }
        self.base_pid = {
            'kp': self.get_parameter('pid_kp').value,
            'ki': self.get_parameter('pid_ki').value,
            'kd': self.get_parameter('pid_kd').value,
        }

        self.dt_ctrl = 1.0 / ctrl_rate
        self.dt_ekf = 1.0 / ekf_rate

        # 드론 슬롯
        start_xs = [-2.0, -1.0, 0.0, 1.0, 2.0]
        self.slots = [DroneSlot(i, start_xs[i], 0.0) for i in range(self.NUM_DRONES)]

        # 파라미터 세트 생성
        self.param_sets = self._generate_params()
        self.total_rounds = math.ceil(len(self.param_sets) / self.NUM_DRONES)
        self.current_round = 0
        self.round_state = self.R_IDLE
        self.round_timer = 0.0
        self.all_results = []

        # 퍼블리셔
        self.pub_takeoff = []
        self.pub_cmd = []
        self.pub_land = []
        self.pub_reset = []
        for i in range(self.NUM_DRONES):
            self.pub_takeoff.append(self.create_publisher(Float32, f'/cf{i}/takeoff', 10))
            self.pub_cmd.append(self.create_publisher(Point, f'/cf{i}/cmd_pos', 10))
            self.pub_land.append(self.create_publisher(Empty, f'/cf{i}/land', 10))
            self.pub_reset.append(self.create_publisher(Empty, f'/cf{i}/reset', 10))

        self.pub_markers = self.create_publisher(MarkerArray, '/parallel_tune/markers', 10)

        # 구독
        for i in range(self.NUM_DRONES):
            self.create_subscription(
                Odometry, f'/cf{i}/odom',
                lambda msg, idx=i: self._odom_cb(msg, idx), 10)
            self.create_subscription(
                Imu, f'/cf{i}/imu',
                lambda msg, idx=i: self._imu_cb(msg, idx), 10)
            self.create_subscription(
                Tag, f'q1/drone/cf{i}/pose',
                lambda msg, idx=i: self._uwb_cb(msg, idx), 10)

        # 타이머
        self.create_timer(self.dt_ctrl, self._control_loop)
        self.create_timer(self.dt_ekf, self._ekf_loop)
        self.create_timer(0.2, self._publish_viz)

        # 시작 지연
        self.create_timer(3.0, self._begin)
        self.begun = False

        self.get_logger().info(
            f'═══ 병렬 튜닝 ({self.mode.upper()}) ═══\n'
            f'  드론 5대, {len(self.param_sets)}세트, {self.total_rounds}라운드\n'
            f'  호버: {self.hover_dur}s  고도: {self.target_z}m\n'
            f'  예상 시간: ~{self.total_rounds * 25}초')

    # ── 파라미터 생성 ──────────────────────────────────────

    def _generate_params(self):
        sets = []
        if self.mode == 'pid':
            kp0 = self.base_pid['kp']
            ki0 = self.base_pid['ki']
            kd0 = self.base_pid['kd']
            # Phase 1: Kp 단독 스윕 (0.005 간격, 소숫점 3자리)
            for kp in np.arange(0.940, 1.065, 0.005):
                sets.append({'kp': round(kp, 3), 'ki': ki0, 'kd': kd0})
            # Phase 2: Ki 단독 스윕 (0.005 간격)
            for ki in np.arange(0.070, 0.135, 0.005):
                if abs(ki - ki0) > 0.001:
                    sets.append({'kp': kp0, 'ki': round(ki, 3), 'kd': kd0})
            # Phase 3: Kd 단독 스윕 (0.005 간격)
            for kd in np.arange(0.340, 0.465, 0.005):
                if abs(kd - kd0) > 0.001:
                    sets.append({'kp': kp0, 'ki': ki0, 'kd': round(kd, 3)})
            # Phase 4: 2축 교차 (Kp×Ki, Kp×Kd, Ki×Kd)
            for dkp in np.arange(-0.030, 0.035, 0.010):
                for dki in np.arange(-0.015, 0.020, 0.005):
                    if dkp == 0 and dki == 0:
                        continue
                    sets.append({
                        'kp': round(kp0 + dkp, 3),
                        'ki': round(ki0 + dki, 3),
                        'kd': kd0})
            for dkp in np.arange(-0.030, 0.035, 0.010):
                for dkd in np.arange(-0.030, 0.035, 0.010):
                    if dkp == 0 and dkd == 0:
                        continue
                    sets.append({
                        'kp': round(kp0 + dkp, 3),
                        'ki': ki0,
                        'kd': round(kd0 + dkd, 3)})
            for dki in np.arange(-0.015, 0.020, 0.005):
                for dkd in np.arange(-0.030, 0.035, 0.010):
                    if dki == 0 and dkd == 0:
                        continue
                    sets.append({
                        'kp': kp0,
                        'ki': round(ki0 + dki, 3),
                        'kd': round(kd0 + dkd, 3)})
            # Phase 5: 3축 교차 (유망 코너)
            for dkp in [-0.010, 0.0, 0.010]:
                for dki in [-0.005, 0.0, 0.005]:
                    for dkd in [-0.010, 0.0, 0.010]:
                        if dkp == 0 and dki == 0 and dkd == 0:
                            continue
                        sets.append({
                            'kp': round(kp0 + dkp, 3),
                            'ki': round(ki0 + dki, 3),
                            'kd': round(kd0 + dkd, 3)})
        else:  # ekf
            q0 = self.base_ekf['q_pos']
            v0 = self.base_ekf['q_vel']
            r0 = self.base_ekf['r_uwb']
            b0 = self.base_ekf['r_baro']
            # Phase 1: Q_pos 단독 스윕 (0.001 간격, 소숫점 3자리)
            for q in np.arange(0.014, 0.027, 0.001):
                sets.append({'q_pos': round(q, 3), 'q_vel': round(q * 10, 2),
                             'r_uwb': r0, 'r_baro': b0})
            # Phase 2: R_uwb 단독 스윕 (0.005 간격)
            for r in np.arange(0.070, 0.135, 0.005):
                if abs(r - r0) > 0.001:
                    sets.append({'q_pos': q0, 'q_vel': v0,
                                 'r_uwb': round(r, 3), 'r_baro': b0})
            # Phase 3: R_baro 단독 스윕 (0.002 간격)
            for rb in np.arange(0.010, 0.032, 0.002):
                if abs(rb - b0) > 0.001:
                    sets.append({'q_pos': q0, 'q_vel': v0,
                                 'r_uwb': r0, 'r_baro': round(rb, 3)})
            # Phase 4: 2축 교차 (Q×R_uwb, Q×R_baro, R_uwb×R_baro)
            for dq in np.arange(-0.003, 0.004, 0.001):
                for dr in np.arange(-0.015, 0.020, 0.005):
                    if dq == 0 and dr == 0:
                        continue
                    sets.append({
                        'q_pos': round(q0 + dq, 3),
                        'q_vel': round(v0 + dq * 10, 2),
                        'r_uwb': round(r0 + dr, 3),
                        'r_baro': b0})
            for dq in np.arange(-0.003, 0.004, 0.001):
                for db in np.arange(-0.006, 0.008, 0.002):
                    if dq == 0 and db == 0:
                        continue
                    sets.append({
                        'q_pos': round(q0 + dq, 3),
                        'q_vel': round(v0 + dq * 10, 2),
                        'r_uwb': r0,
                        'r_baro': round(b0 + db, 3)})
            for dr in np.arange(-0.015, 0.020, 0.005):
                for db in np.arange(-0.006, 0.008, 0.002):
                    if dr == 0 and db == 0:
                        continue
                    sets.append({
                        'q_pos': q0, 'q_vel': v0,
                        'r_uwb': round(r0 + dr, 3),
                        'r_baro': round(b0 + db, 3)})
            # Phase 5: 3축 교차 (유망 코너)
            for dq in [-0.001, 0.0, 0.001]:
                for dr in [-0.005, 0.0, 0.005]:
                    for db in [-0.002, 0.0, 0.002]:
                        if dq == 0 and dr == 0 and db == 0:
                            continue
                        sets.append({
                            'q_pos': round(q0 + dq, 3),
                            'q_vel': round(v0 + dq * 10, 2),
                            'r_uwb': round(r0 + dr, 3),
                            'r_baro': round(b0 + db, 3)})

        # 중복 제거
        seen = set()
        unique = []
        for s in sets:
            key = tuple(sorted(s.items()))
            if key not in seen:
                seen.add(key)
                unique.append(s)
        sets = unique

        self.get_logger().info(f'  생성된 파라미터 세트: {len(sets)}개')
        return sets

    # ── 콜백 ───────────────────────────────────────────────

    def _odom_cb(self, msg: Odometry, idx: int):
        s = self.slots[idx]
        s.gt_pos = [msg.pose.pose.position.x,
                    msg.pose.pose.position.y,
                    msg.pose.pose.position.z]
        if s.active:
            s.ekf.feed_baro(msg.pose.pose.position.z)

    def _imu_cb(self, msg: Imu, idx: int):
        s = self.slots[idx]
        if s.active:
            s.ekf.feed_imu(msg.linear_acceleration.x,
                           msg.linear_acceleration.y,
                           msg.linear_acceleration.z,
                           msg.orientation.x, msg.orientation.y,
                           msg.orientation.z, msg.orientation.w)

    def _uwb_cb(self, msg: Tag, idx: int):
        s = self.slots[idx]
        if not s.active or msg.quality < 20:
            return
        fx, fy, fz = s.iqr.update(msg.x, msg.y, msg.z)
        s.ekf.feed_uwb(fx, fy, fz)

    # ── EKF 루프 ──────────────────────────────────────────

    def _ekf_loop(self):
        for s in self.slots:
            if s.active:
                s.ekf.predict(self.dt_ekf)

    # ── 제어 루프 ──────────────────────────────────────────

    def _begin(self):
        if self.begun:
            return
        self.begun = True
        self._start_round()

    def _control_loop(self):
        if self.round_state == self.R_IDLE or self.round_state == self.R_DONE:
            return

        now = self.get_clock().now()
        elapsed = (now.nanoseconds / 1e9) - self.round_timer

        if self.round_state == self.R_RESETTING:
            if elapsed >= 2.5:
                self._do_takeoff_all()

        elif self.round_state == self.R_TAKEOFF:
            all_up = all(
                s.gt_pos[2] > self.target_z * 0.7
                for s in self.slots if s.active)
            if all_up:
                self.round_state = self.R_STABILIZE
                self.round_timer = now.nanoseconds / 1e9
                for s in self.slots:
                    if s.active:
                        s.z_pid.reset()
                        s.x_pid.reset()
                        s.y_pid.reset()

        elif self.round_state == self.R_STABILIZE:
            # 안정화 중에는 cmd_pos 안 보냄 — 내장 컨트롤러가 호버 유지
            # EKF가 이 기간에 수렴하도록 대기 (UWB+바로미터로 위치 추정 안정화)
            if elapsed >= 5.0:
                self.round_state = self.R_HOVERING
                self.round_timer = now.nanoseconds / 1e9
                for s in self.slots:
                    if s.active:
                        s.z_pid.reset()
                        s.x_pid.reset()
                        s.y_pid.reset()
                        s.z_history.clear()
                        s.xy_err_history.clear()
                        s.hover_start = now.nanoseconds / 1e9

        elif self.round_state == self.R_HOVERING:
            self._apply_all_pid()
            self._record_all()
            if elapsed >= self.hover_dur:
                self._finish_round()

        elif self.round_state == self.R_LANDING:
            all_down = all(
                s.gt_pos[2] < 0.05
                for s in self.slots if s.active)
            if all_down or elapsed > 5.0:
                self.current_round += 1
                if self.current_round < self.total_rounds:
                    self._start_round()
                else:
                    self._print_summary()
                    self.round_state = self.R_DONE

    def _start_round(self):
        """라운드 시작: 리셋 + 파라미터 할당."""
        start = self.current_round * self.NUM_DRONES
        end = min(start + self.NUM_DRONES, len(self.param_sets))

        for i, s in enumerate(self.slots):
            s.full_reset()
            self.pub_reset[i].publish(Empty())
            if start + i < end:
                s.active = True
                p = self.param_sets[start + i]
                s.params = p
                if self.mode == 'pid':
                    s.set_pid(p['kp'], p['ki'], p['kd'])
                    s.set_ekf_params(self.base_ekf['q_pos'], self.base_ekf['q_vel'],
                                     self.base_ekf['r_uwb'], self.base_ekf['r_baro'])
                    s.label = f"Kp={p['kp']:.3f} Ki={p['ki']:.3f} Kd={p['kd']:.3f}"
                else:
                    s.set_pid(self.base_pid['kp'], self.base_pid['ki'], self.base_pid['kd'])
                    s.set_ekf_params(p['q_pos'], p['q_vel'], p['r_uwb'], p['r_baro'])
                    s.label = (f"Q={p['q_pos']:.3f}/{p['q_vel']:.2f} "
                               f"R={p['r_uwb']:.3f}/{p['r_baro']:.3f}")
            else:
                s.active = False

        active = sum(1 for s in self.slots if s.active)
        labels = [s.label for s in self.slots if s.active]
        self.get_logger().info(
            f'\n══ Round {self.current_round + 1}/{self.total_rounds}'
            f'  ({active}대) ══\n  ' + '\n  '.join(
                f'cf{i}: {s.label}' for i, s in enumerate(self.slots) if s.active))

        self.round_state = self.R_RESETTING
        self.round_timer = self.get_clock().now().nanoseconds / 1e9

    def _do_takeoff_all(self):
        for i, s in enumerate(self.slots):
            if s.active:
                msg = Float32()
                msg.data = self.target_z
                self.pub_takeoff[i].publish(msg)
        self.round_state = self.R_TAKEOFF
        self.round_timer = self.get_clock().now().nanoseconds / 1e9

    def _apply_all_pid(self):
        for i, s in enumerate(self.slots):
            if not s.active or not s.ekf.initialized:
                continue
            # EKF 추정 위치 기반 고도 PID (실제 Crazyflie go_to와 동일)
            pos = s.ekf.pos
            z_err = self.target_z - pos[2]
            cmd = Point()
            # XY: 현재 GT 위치 유지 (XY 드리프트 방지)
            cmd.x = s.gt_pos[0]
            cmd.y = s.gt_pos[1]
            # Z: EKF 기반 고도 PID — 핵심 튜닝 대상
            cmd.z = max(0.1, self.target_z + s.z_pid.compute(z_err, self.dt_ctrl))
            self.pub_cmd[i].publish(cmd)

    def _record_all(self):
        for s in self.slots:
            if not s.active or s.hover_start is None:
                continue
            elapsed = self.get_clock().now().nanoseconds / 1e9 - s.hover_start
            s.z_history.append((elapsed, s.gt_pos[2]))
            if s.ekf.initialized:
                ep = s.ekf.pos
                xy_err = math.sqrt((ep[0] - s.gt_pos[0])**2 +
                                   (ep[1] - s.gt_pos[1])**2)
                s.xy_err_history.append(xy_err)

    def _finish_round(self):
        for i, s in enumerate(self.slots):
            if not s.active:
                continue
            m = s.metrics(self.target_z)
            if m:
                self.all_results.append((s.params, m))
                self.get_logger().info(
                    f'  cf{i}: {s.label}  →  오버={m["overshoot"]:.1f}%'
                    f'  SS={m["ss_mean"]*1000:.1f}mm  XY={m["xy_err"]*100:.1f}cm')
            self.pub_land[i].publish(Empty())
        self.round_state = self.R_LANDING
        self.round_timer = self.get_clock().now().nanoseconds / 1e9

    # ── 결과 출력 ──────────────────────────────────────────

    def _print_summary(self):
        if not self.all_results:
            return

        if self.mode == 'pid':
            scored = [(p, m, m['ss_mean']*100 + m['overshoot']*0.5 + m['xy_err']*50)
                      for p, m in self.all_results]
        else:
            scored = [(p, m, m['ss_mean']*100 + m['overshoot']*0.3 + m['xy_err']*50)
                      for p, m in self.all_results]

        scored.sort(key=lambda x: x[2])

        self.get_logger().info(
            f'\n╔════════════════════════════════════════════════════════╗\n'
            f'║  {self.mode.upper()} 병렬 튜닝 최종 결과 ({len(scored)}세트)       ║\n'
            f'╠════════════════════════════════════════════════════════╣')

        for i, (p, m, sc) in enumerate(scored[:20]):
            mark = ' ★' if i < 3 else '  '
            if self.mode == 'pid':
                self.get_logger().info(
                    f'║ {i+1:2d}  Kp={p["kp"]:.3f} Ki={p["ki"]:.3f}'
                    f' Kd={p["kd"]:.3f}  오버={m["overshoot"]:5.1f}%'
                    f'  SS={m["ss_mean"]*1000:5.1f}mm'
                    f'  XY={m["xy_err"]*100:4.1f}cm{mark}')
            else:
                self.get_logger().info(
                    f'║ {i+1:2d}  Q={p["q_pos"]:.3f}/{p["q_vel"]:.2f}'
                    f'  R={p["r_uwb"]:.3f}/{p["r_baro"]:.3f}'
                    f'  오버={m["overshoot"]:5.1f}%'
                    f'  SS={m["ss_mean"]*1000:5.1f}mm'
                    f'  XY={m["xy_err"]*100:4.1f}cm{mark}')

        best_p, best_m, _ = scored[0]
        self.get_logger().info(
            f'╠════════════════════════════════════════════════════════╣')
        if self.mode == 'pid':
            self.get_logger().info(
                f'║ ★ 최적 PID: Kp={best_p["kp"]:.3f}'
                f'  Ki={best_p["ki"]:.3f}  Kd={best_p["kd"]:.3f}')
        else:
            self.get_logger().info(
                f'║ ★ 최적 EKF: Q_pos={best_p["q_pos"]:.3f}'
                f'  Q_vel={best_p["q_vel"]:.2f}'
                f'  R_uwb={best_p["r_uwb"]:.3f}'
                f'  R_baro={best_p["r_baro"]:.3f}')
        self.get_logger().info(
            f'║   SS={best_m["ss_mean"]*1000:.2f}mm'
            f'  오버슈트={best_m["overshoot"]:.1f}%'
            f'  XY={best_m["xy_err"]*100:.2f}cm')
        self.get_logger().info(
            f'╚════════════════════════════════════════════════════════╝')

    # ── 시각화 ─────────────────────────────────────────────

    def _publish_viz(self):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()
        colors = [
            ColorRGBA(r=1.0, g=0.2, b=0.2, a=0.9),
            ColorRGBA(r=0.2, g=1.0, b=0.2, a=0.9),
            ColorRGBA(r=0.3, g=0.3, b=1.0, a=0.9),
            ColorRGBA(r=1.0, g=0.6, b=0.0, a=0.9),
            ColorRGBA(r=0.8, g=0.0, b=0.8, a=0.9),
        ]
        for i, s in enumerate(self.slots):
            if not s.active:
                continue
            m = Marker()
            m.header.frame_id = 'odom'
            m.header.stamp = now
            m.ns = 'ekf_pos'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            ep = s.ekf.pos if s.ekf.initialized else s.gt_pos
            m.pose.position.x = ep[0]
            m.pose.position.y = ep[1]
            m.pose.position.z = ep[2]
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.06
            m.color = colors[i]
            ma.markers.append(m)

            t = Marker()
            t.header.frame_id = 'odom'
            t.header.stamp = now
            t.ns = 'label'
            t.id = i
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x = s.gt_pos[0]
            t.pose.position.y = s.gt_pos[1]
            t.pose.position.z = s.gt_pos[2] + 0.2
            t.pose.orientation.w = 1.0
            t.scale.z = 0.06
            t.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            t.text = f'cf{i} {s.label}'
            ma.markers.append(t)

        self.pub_markers.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = ParallelTuneNode()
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
