"""
드론 호버 테스트 (EKF + IQR + PID 튜닝).

Crazyflie 실제 비행 방식과 동일:
  UWB(±10cm) → IQR 필터 → EKF (IMU+바로미터 융합) → go_to 위치 제어

EKF 추정 위치를 기반으로 PID 제어하며 최적 게인을 탐색합니다.

사용법:
  ros2 launch q1_uwb_sim drone_hover_test.launch.py
  ros2 launch q1_uwb_sim drone_hover_test.launch.py auto_tune:=true
"""

import math
from collections import deque

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Empty, String, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import ParameterValue, ParameterType


class PIDController:
    def __init__(self, kp, ki, kd, out_min=-1.0, out_max=1.0, i_max=1.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_min, self.out_max = out_min, out_max
        self.i_max = i_max
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_d = 0.0

    def reset(self):
        self.integral = self.prev_error = self.prev_d = 0.0

    def update(self, error, dt):
        p = self.kp * error
        self.integral = max(-self.i_max, min(self.i_max,
                                              self.integral + error * dt))
        i = self.ki * self.integral
        raw_d = (error - self.prev_error) / dt if dt > 0 else 0.0
        self.prev_d = 0.2 * raw_d + 0.8 * self.prev_d
        d = self.kd * self.prev_d
        self.prev_error = error
        return max(self.out_min, min(self.out_max, p + i + d))


class DroneHoverTestNode(Node):
    IDLE, TAKEOFF, STABILIZE, HOVERING, LANDING, DONE, NEXT = range(7)
    STATE_NAMES = ['IDLE', 'TAKEOFF', 'STABILIZE', 'HOVERING',
                   'LANDING', 'DONE', 'NEXT']

    def __init__(self):
        super().__init__('drone_hover_test')

        self.declare_parameter('drone_id', 0)
        self.declare_parameter('takeoff_height', 0.5)
        self.declare_parameter('hover_duration', 15.0)
        self.declare_parameter('control_rate', 50.0)
        self.declare_parameter('pid_kp', 1.5)
        self.declare_parameter('pid_ki', 0.3)
        self.declare_parameter('pid_kd', 0.8)
        self.declare_parameter('xy_pid_kp', 1.0)
        self.declare_parameter('xy_pid_ki', 0.1)
        self.declare_parameter('xy_pid_kd', 0.5)
        self.declare_parameter('auto_tune', False)
        self.declare_parameter('tune_ekf', False)  # EKF 물리모델 튜닝 모드

        self.drone_id = self.get_parameter('drone_id').value
        self.takeoff_height = self.get_parameter('takeoff_height').value
        self.hover_duration = self.get_parameter('hover_duration').value
        control_rate = self.get_parameter('control_rate').value
        self.auto_tune = self.get_parameter('auto_tune').value
        self.tune_ekf = self.get_parameter('tune_ekf').value

        pid_kp = self.get_parameter('pid_kp').value
        pid_ki = self.get_parameter('pid_ki').value
        pid_kd = self.get_parameter('pid_kd').value
        xy_kp = self.get_parameter('xy_pid_kp').value
        xy_ki = self.get_parameter('xy_pid_ki').value
        xy_kd = self.get_parameter('xy_pid_kd').value

        self.prefix = f'cf{self.drone_id}'
        self.dt = 1.0 / control_rate

        # PID
        self.z_pid = PIDController(pid_kp, pid_ki, pid_kd, -0.3, 0.3)
        self.x_pid = PIDController(xy_kp, xy_ki, xy_kd, -0.3, 0.3)
        self.y_pid = PIDController(xy_kp, xy_ki, xy_kd, -0.3, 0.3)

        # State
        self.state = self.IDLE
        self.hover_start_time = None
        self.start_pos = [0.0, 0.0]
        self.started = False

        # EKF 추정 위치
        self.ekf_pos = [0.0, 0.0, 0.0]
        self.ekf_received = False

        # Ground truth
        self.gt_pos = [0.0, 0.0, 0.0]
        self.gt_received = False

        # 기록
        self.z_history = deque(maxlen=5000)
        self.xy_err_history = deque(maxlen=500)

        # Auto-tune: 소숫점 2자리 세밀 탐색 (최적값 Kp=1.0, Ki=0.1, Kd=0.4 근처)
        self.tune_results = []
        self.tune_idx = 0
        self.tune_gains = [
            # Phase 1: Kp 스윕 (Ki=0.10, Kd=0.40 고정)
            (0.85, 0.10, 0.40), (0.88, 0.10, 0.40), (0.91, 0.10, 0.40),
            (0.94, 0.10, 0.40), (0.97, 0.10, 0.40), (1.00, 0.10, 0.40),
            (1.03, 0.10, 0.40), (1.06, 0.10, 0.40), (1.09, 0.10, 0.40),
            (1.12, 0.10, 0.40),
            # Phase 2: Ki 스윕 (Kp=1.00, Kd=0.40 고정)
            (1.00, 0.04, 0.40), (1.00, 0.06, 0.40), (1.00, 0.08, 0.40),
            (1.00, 0.12, 0.40), (1.00, 0.14, 0.40), (1.00, 0.16, 0.40),
            (1.00, 0.18, 0.40),
            # Phase 3: Kd 스윕 (Kp=1.00, Ki=0.10 고정)
            (1.00, 0.10, 0.25), (1.00, 0.10, 0.30), (1.00, 0.10, 0.35),
            (1.00, 0.10, 0.45), (1.00, 0.10, 0.50), (1.00, 0.10, 0.55),
            # Phase 4: 유망 조합 교차 검증
            (0.94, 0.08, 0.35), (0.94, 0.10, 0.38), (0.97, 0.08, 0.38),
            (0.97, 0.10, 0.42), (0.97, 0.12, 0.40), (1.00, 0.08, 0.38),
            (1.00, 0.12, 0.42), (1.03, 0.08, 0.38), (1.03, 0.12, 0.42),
        ]

        # EKF 튜닝 세트: (Q_pos, Q_vel, R_uwb, R_baro)
        # 최적값 Q_pos=0.020, Q_vel=0.20, R_uwb=0.10, R_baro=0.02 근처 세밀 탐색
        self.ekf_tune_sets = [
            # Phase 1: Q 스윕 (R 고정)
            (0.012, 0.12, 0.10, 0.02),
            (0.015, 0.15, 0.10, 0.02),
            (0.018, 0.18, 0.10, 0.02),
            (0.020, 0.20, 0.10, 0.02),
            (0.022, 0.22, 0.10, 0.02),
            (0.025, 0.25, 0.10, 0.02),
            (0.028, 0.28, 0.10, 0.02),
            # Phase 2: R_uwb 스윕 (Q 고정)
            (0.020, 0.20, 0.06, 0.02),
            (0.020, 0.20, 0.08, 0.02),
            (0.020, 0.20, 0.09, 0.02),
            (0.020, 0.20, 0.11, 0.02),
            (0.020, 0.20, 0.12, 0.02),
            (0.020, 0.20, 0.14, 0.02),
            # Phase 3: R_baro 스윕 (Q, R_uwb 고정)
            (0.020, 0.20, 0.10, 0.010),
            (0.020, 0.20, 0.10, 0.015),
            (0.020, 0.20, 0.10, 0.025),
            (0.020, 0.20, 0.10, 0.030),
            (0.020, 0.20, 0.10, 0.040),
            # Phase 4: 유망 조합 교차
            (0.018, 0.18, 0.09, 0.02),
            (0.018, 0.18, 0.11, 0.025),
            (0.022, 0.22, 0.09, 0.015),
            (0.022, 0.22, 0.11, 0.02),
            (0.020, 0.20, 0.09, 0.015),
            (0.020, 0.20, 0.11, 0.025),
        ]
        self.ekf_tune_idx = 0
        self.ekf_tune_results = []

        # EKF 파라미터 변경 서비스 클라이언트
        self.ekf_set_params = self.create_client(
            SetParameters, '/ekf_estimator/set_parameters')
        self.pub_ekf_reset = self.create_publisher(
            Empty, f'/{self.prefix}/ekf/reset', 10)

        # Publishers
        self.pub_takeoff = self.create_publisher(
            Float32, f'/{self.prefix}/takeoff', 10)
        self.pub_land = self.create_publisher(
            Empty, f'/{self.prefix}/land', 10)
        self.pub_cmd_pos = self.create_publisher(
            Point, f'/{self.prefix}/cmd_pos', 10)
        self.pub_markers = self.create_publisher(
            MarkerArray, '/hover_test/markers', 10)

        # Subscribers — EKF 추정 위치 사용 (실제 드론과 동일)
        self.create_subscription(
            Odometry, f'/{self.prefix}/ekf/pose', self._ekf_cb, 10)
        self.create_subscription(
            Odometry, f'/{self.prefix}/odom', self._odom_cb, 10)

        self.create_timer(self.dt, self._control_loop)
        self.create_timer(0.2, self._publish_viz)
        self.create_timer(3.0, self._start_test)

        self.get_logger().info(
            f'═══ 호버 테스트 (EKF + IQR + PID) ═══\n'
            f'  드론: {self.prefix}\n'
            f'  고도: {self.takeoff_height}m  호버: {self.hover_duration}s\n'
            f'  Z-PID: Kp={pid_kp} Ki={pid_ki} Kd={pid_kd}\n'
            f'  자동 튜닝: {self.auto_tune}')

    def _ekf_cb(self, msg: Odometry):
        self.ekf_pos = [
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z]
        self.ekf_received = True

    def _odom_cb(self, msg: Odometry):
        self.gt_pos = [
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z]
        self.gt_received = True

    def _start_test(self):
        if self.started:
            return
        self.started = True
        if self.tune_ekf:
            self._start_ekf_trial()
        elif self.auto_tune:
            self._start_trial()
        else:
            self._do_takeoff()

    def _start_trial(self):
        if self.tune_idx >= len(self.tune_gains):
            self._print_summary()
            self.state = self.DONE
            return
        kp, ki, kd = self.tune_gains[self.tune_idx]
        self.z_pid = PIDController(kp, ki, kd, -0.3, 0.3)
        self.z_pid.reset()
        self.x_pid.reset()
        self.y_pid.reset()
        self.z_history.clear()
        self.xy_err_history.clear()
        # EKF 리셋 (시험 간 상태 누적 방지)
        self.pub_ekf_reset.publish(Empty())
        self.get_logger().info(
            f'\n══ PID #{self.tune_idx+1}/{len(self.tune_gains)}'
            f'  Kp={kp} Ki={ki} Kd={kd} ══')
        # EKF 수렴 대기 후 이륙
        self.create_timer(2.0, self._delayed_takeoff)

    def _delayed_takeoff(self):
        if self.state in (self.IDLE, self.NEXT):
            self._do_takeoff()

    def _do_takeoff(self):
        self.start_pos = [self.gt_pos[0], self.gt_pos[1]]
        msg = Float32()
        msg.data = self.takeoff_height
        self.pub_takeoff.publish(msg)
        self.state = self.TAKEOFF
        self.get_logger().info(f'이륙 → {self.takeoff_height}m')

    def _control_loop(self):
        if self.state in (self.IDLE, self.DONE, self.NEXT):
            return

        now = self.get_clock().now()

        if self.state == self.TAKEOFF:
            if self.gt_received and self.gt_pos[2] > self.takeoff_height * 0.7:
                self.state = self.STABILIZE
                self.hover_start_time = now
                self.z_pid.reset()
                self.x_pid.reset()
                self.y_pid.reset()
                self.get_logger().info(f'안정화 대기 (z={self.gt_pos[2]:.2f}m)')

        elif self.state == self.STABILIZE:
            # 안정화 중에는 cmd_pos 안 보냄 — 내장 컨트롤러가 호버 유지, EKF 수렴 대기
            if ((now - self.hover_start_time).nanoseconds / 1e9) >= 5.0:
                self.state = self.HOVERING
                self.hover_start_time = now
                self.z_pid.reset()
                self.z_history.clear()
                self.xy_err_history.clear()
                self.get_logger().info('호버링 시작 (EKF 수렴 완료)')

        elif self.state == self.HOVERING:
            self._apply_pid()
            self._record()
            elapsed = (now - self.hover_start_time).nanoseconds / 1e9
            if int(elapsed) > 0 and int(elapsed) % 5 == 0:
                zd = self.z_history
                if zd and abs(zd[-1][0] - int(elapsed)) < 0.1:
                    self.get_logger().info(
                        f'  [{int(elapsed)}s] ekf=({self.ekf_pos[0]:.2f},'
                        f'{self.ekf_pos[1]:.2f},{self.ekf_pos[2]:.3f})  '
                        f'gt_z={self.gt_pos[2]:.3f}')
            if elapsed >= self.hover_duration:
                m = self._metrics()
                self._print_result(m)
                if self.tune_ekf:
                    self.ekf_tune_results.append((
                        self.ekf_tune_sets[self.ekf_tune_idx], m))
                    self.ekf_tune_idx += 1
                elif self.auto_tune:
                    self.tune_results.append((
                        self.tune_gains[self.tune_idx], m))
                self._do_land()

        elif self.state == self.LANDING:
            if self.gt_received and self.gt_pos[2] < 0.05:
                if self.tune_ekf or self.auto_tune:
                    if self.auto_tune:
                        self.tune_idx += 1
                    self.state = self.NEXT
                    self.create_timer(5.0, self._next_trial_cb)
                else:
                    self.state = self.DONE
                    self.get_logger().info('테스트 완료')

    def _next_trial_cb(self):
        if self.state == self.NEXT:
            if self.gt_received and self.gt_pos[2] > 0.02:
                self.create_timer(1.0, self._next_trial_cb)
                return
            if self.tune_ekf:
                self._start_ekf_trial()
            else:
                self._start_trial()

    # ── EKF 물리모델 튜닝 ──────────────────────────────────

    def _start_ekf_trial(self):
        if self.ekf_tune_idx >= len(self.ekf_tune_sets):
            self._print_ekf_summary()
            self.state = self.DONE
            return

        q_pos, q_vel, r_uwb, r_baro = self.ekf_tune_sets[self.ekf_tune_idx]

        # EKF 파라미터 변경
        self._set_ekf_params(q_pos, q_vel, r_uwb, r_baro)

        # PID 고정 (최적값)
        self.z_pid = PIDController(1.0, 0.1, 0.4, -0.3, 0.3)
        self.x_pid.reset()
        self.y_pid.reset()
        self.z_history.clear()
        self.xy_err_history.clear()

        self.get_logger().info(
            f'\n══ EKF #{self.ekf_tune_idx+1}/{len(self.ekf_tune_sets)}'
            f'  Q_pos={q_pos} Q_vel={q_vel}'
            f'  R_uwb={r_uwb} R_baro={r_baro} ══')

        # EKF 리셋 후 이륙
        self.pub_ekf_reset.publish(Empty())
        self.create_timer(2.0, self._ekf_trial_takeoff)

    def _ekf_trial_takeoff(self):
        if self.state not in (self.IDLE, self.NEXT, self.DONE):
            return
        self._do_takeoff()

    def _set_ekf_params(self, q_pos, q_vel, r_uwb, r_baro):
        """EKF 노드의 파라미터를 동적으로 변경."""
        if not self.ekf_set_params.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('EKF set_parameters 서비스 없음')
            return

        from rcl_interfaces.msg import Parameter as ParamMsg
        req = SetParameters.Request()
        params = [
            ('process_noise_pos', q_pos),
            ('process_noise_vel', q_vel),
            ('uwb_meas_noise_xy', r_uwb),
            ('baro_meas_noise', r_baro),
        ]
        for name, val in params:
            p = ParamMsg()
            p.name = name
            p.value = ParameterValue()
            p.value.type = ParameterType.PARAMETER_DOUBLE
            p.value.double_value = val
            req.parameters.append(p)

        self.ekf_set_params.call_async(req)

    def _print_ekf_summary(self):
        if not self.ekf_tune_results:
            return
        self.get_logger().info(
            '\n'
            '╔═══════════════════════════════════════════════════════════════╗\n'
            '║            EKF 물리모델 튜닝 결과 (PID 고정)                   ║\n'
            '╠═══════════════════════════════════════════════════════════════╣\n'
            '║  #  Q_pos   Q_vel  R_uwb  R_bar │ 오버  SS오차  EKF-XY  점수 ║\n'
            '╠═══════════════════════════════════════════════════════════════╣')

        best_idx, best_score = 0, float('inf')
        for i, (params, m) in enumerate(self.ekf_tune_results):
            score = m['ss_mean']*100 + m['overshoot']*0.3 + m['xy_err']*50
            if score < best_score:
                best_score, best_idx = score, i
            mark = ' ★' if i == best_idx else '  '
            q_p, q_v, r_u, r_b = params
            self.get_logger().info(
                f'║ {i+1:2d}  {q_p:.3f}  {q_v:.2f}  {r_u:.2f}'
                f'  {r_b:.2f}  │ {m["overshoot"]:5.1f}%'
                f'  {m["ss_mean"]:.4f}  {m["xy_err"]:.4f}{mark} ║')

        bp = self.ekf_tune_results[best_idx][0]
        bm = self.ekf_tune_results[best_idx][1]
        self.get_logger().info(
            '╠═══════════════════════════════════════════════════════════════╣\n'
            f'║ ★ 최적 EKF: Q_pos={bp[0]:.3f} Q_vel={bp[1]:.2f}'
            f' R_uwb={bp[2]:.2f} R_baro={bp[3]:.2f}\n'
            f'║   SS={bm["ss_mean"]:.4f}m  오버슈트={bm["overshoot"]:.1f}%'
            f'  EKF-XY={bm["xy_err"]:.4f}m\n'
            '╚═══════════════════════════════════════════════════════════════╝')

    def _apply_pid(self):
        if not self.ekf_received:
            return
        # Z: EKF 추정 고도 기반 PID (핵심 — UWB→IQR→EKF 체인)
        z_err = self.takeoff_height - self.ekf_pos[2]
        z_corr = self.z_pid.update(z_err, self.dt)

        cmd = Point()
        # XY: GT 현재 위치 유지 (내장 컨트롤러가 XY 제어)
        cmd.x = self.gt_pos[0]
        cmd.y = self.gt_pos[1]
        # Z: EKF 기반 고도 PID
        cmd.z = max(0.1, self.takeoff_height + z_corr)
        self.pub_cmd_pos.publish(cmd)

    def _record(self):
        if not self.gt_received or not self.ekf_received:
            return
        elapsed = ((self.get_clock().now() - self.hover_start_time)
                   .nanoseconds / 1e9)
        self.z_history.append((elapsed, self.gt_pos[2]))
        xy_err = math.sqrt(
            (self.ekf_pos[0] - self.gt_pos[0])**2 +
            (self.ekf_pos[1] - self.gt_pos[1])**2)
        self.xy_err_history.append(xy_err)

    def _do_land(self):
        self.pub_land.publish(Empty())
        self.state = self.LANDING

    def _metrics(self):
        if not self.z_history:
            return {}
        zd = list(self.z_history)
        gt_z = [d[1] for d in zd]
        tgt = self.takeoff_height
        max_z = max(gt_z)
        overshoot = max(0.0, (max_z - tgt) / tgt * 100.0)
        band = tgt * 0.05
        settling = 0.0
        for i in range(len(gt_z)-1, -1, -1):
            if abs(gt_z[i] - tgt) > band:
                settling = zd[i][0]
                break
        n_ss = max(1, len(gt_z) // 2)
        ss_errs = [abs(z - tgt) for z in gt_z[-n_ss:]]
        ss_mean = float(np.mean(ss_errs))
        ss_std = float(np.std(ss_errs))
        xy_mean = float(np.mean(list(self.xy_err_history))) if self.xy_err_history else 0.0
        return {'overshoot': overshoot, 'settling': settling,
                'ss_mean': ss_mean, 'ss_std': ss_std, 'xy_err': xy_mean}

    def _print_result(self, m):
        if not m:
            return
        self.get_logger().info(
            f'\n'
            f'╔═════════════════════════════════════════╗\n'
            f'║  EKF 호버 테스트 결과                     ║\n'
            f'╠═════════════════════════════════════════╣\n'
            f'║ Z-PID: Kp={self.z_pid.kp:.2f}'
            f'  Ki={self.z_pid.ki:.2f}  Kd={self.z_pid.kd:.2f}\n'
            f'║ [고도 응답]\n'
            f'║   오버슈트:      {m["overshoot"]:.1f}%\n'
            f'║   정착 시간:     {m["settling"]:.2f}s\n'
            f'║   정상상태 오차: {m["ss_mean"]:.4f}m'
            f' (std={m["ss_std"]:.4f})\n'
            f'║ [EKF XY 추정 오차]\n'
            f'║   평균: {m["xy_err"]:.4f}m\n'
            f'╚═════════════════════════════════════════╝')

    def _print_summary(self):
        if not self.tune_results:
            return
        self.get_logger().info(
            '\n╔═══════════════════════════════════════════════════╗\n'
            '║         PID 자동 튜닝 결과 (EKF 기반)              ║\n'
            '╠═══════════════════════════════════════════════════╣\n'
            '║  #  Kp   Ki   Kd   오버   정착    SS오차  EKF-XY  ║\n'
            '╠═══════════════════════════════════════════════════╣')
        best_idx, best_score = 0, float('inf')
        for i, (g, m) in enumerate(self.tune_results):
            score = m['ss_mean']*100 + m['overshoot']*0.5 + m['settling']*0.3
            if score < best_score:
                best_score, best_idx = score, i
            mark = ' ★' if i == best_idx else '  '
            self.get_logger().info(
                f'║  {i+1}  {g[0]:.1f}  {g[1]:.1f}  {g[2]:.1f}'
                f'  {m["overshoot"]:5.1f}%  {m["settling"]:5.2f}s'
                f'  {m["ss_mean"]:.4f}  {m["xy_err"]:.4f}{mark} ║')
        bg = self.tune_results[best_idx][0]
        bm = self.tune_results[best_idx][1]
        self.get_logger().info(
            '╠═══════════════════════════════════════════════════╣\n'
            f'║ ★ 최적: Kp={bg[0]:.2f} Ki={bg[1]:.2f} Kd={bg[2]:.2f}'
            f'  SS={bm["ss_mean"]:.4f}m  XY={bm["xy_err"]:.4f}m ║\n'
            '╚═══════════════════════════════════════════════════╝')

    def _publish_viz(self):
        if not self.ekf_received:
            return
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()

        # EKF 추정 (초록)
        m = Marker()
        m.header.frame_id = 'odom'
        m.header.stamp = now
        m.ns = 'ekf_est'
        m.id = 0
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = self.ekf_pos[0]
        m.pose.position.y = self.ekf_pos[1]
        m.pose.position.z = self.ekf_pos[2]
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.08
        m.color = ColorRGBA(r=0.2, g=1.0, b=0.2, a=0.9)
        ma.markers.append(m)

        # GT (파랑)
        if self.gt_received:
            m = Marker()
            m.header.frame_id = 'odom'
            m.header.stamp = now
            m.ns = 'gt'
            m.id = 0
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = self.gt_pos[0]
            m.pose.position.y = self.gt_pos[1]
            m.pose.position.z = self.gt_pos[2]
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.05
            m.color = ColorRGBA(r=0.2, g=0.2, b=1.0, a=0.9)
            ma.markers.append(m)

        # 목표 링
        m = Marker()
        m.header.frame_id = 'odom'
        m.header.stamp = now
        m.ns = 'target'
        m.id = 0
        m.type = Marker.CYLINDER
        m.action = Marker.ADD
        m.pose.position.x = self.start_pos[0]
        m.pose.position.y = self.start_pos[1]
        m.pose.position.z = self.takeoff_height
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = 0.4
        m.scale.z = 0.005
        m.color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=0.3)
        ma.markers.append(m)

        # 상태
        m = Marker()
        m.header.frame_id = 'odom'
        m.header.stamp = now
        m.ns = 'text'
        m.id = 0
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.z = (self.gt_pos[2] if self.gt_received else 0) + 0.3
        m.pose.orientation.w = 1.0
        m.scale.z = 0.08
        m.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        m.text = (f'{self.prefix} [{self.STATE_NAMES[self.state]}] '
                  f'ekf_z={self.ekf_pos[2]:.3f}')
        ma.markers.append(m)

        self.pub_markers.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = DroneHoverTestNode()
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
