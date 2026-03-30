"""
호버링 테스트: PC-side PID + raw thrust + 바로미터 (Flow Deck 불필요).

참고: https://github.com/spakett/crazyflie-hover
PID 게인: Ziegler-Nichols 방식 (ku=16000, tu=3.116s)

사용법:
  python3 scripts/hover_test.py [URI] [target_height] [hover_sec]
  예: python3 scripts/hover_test.py radio://0/80/2M/E7E7E7E701 0.2 5
"""

import sys
import time
from collections import deque
import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig

URI = sys.argv[1] if len(sys.argv) > 1 else 'radio://0/80/2M/E7E7E7E701'
TARGET_HEIGHT = float(sys.argv[2]) if len(sys.argv) > 2 else 0.2  # m
HOVER_SEC = int(sys.argv[3]) if len(sys.argv) > 3 else 5

# PID 게인 (Ziegler-Nichols: ku=16000, tu=3.116)
KU = 16000
TU = 3.116
KP = 0.6 * KU                    # 9600
KI = 0.7 * (KU / (0.5 * TU))    # 7189
KD = 0.7 * (KU * 0.125 * TU)    # 4381
BASE_THRUST = 38250               # hover thrust feedforward
MAX_THRUST = 60000
MIN_THRUST = 0

# 이동평균 필터 크기
AVG_SIZE = 5


def main():
    cflib.crtp.init_drivers()

    cf = Crazyflie(rw_cache='./cf_cache')
    connected = [False]
    alt_history = deque([0.0] * AVG_SIZE, maxlen=AVG_SIZE)
    current_z = [0.0]
    vbat = [0.0]

    def on_connected(uri):
        print(f'연결 성공: {uri}')
        connected[0] = True

    def on_failed(uri, msg):
        print(f'연결 실패: {msg}')

    cf.connected.add_callback(on_connected)
    cf.connection_failed.add_callback(on_failed)

    print(f'연결: {URI}')
    cf.open_link(URI)

    for _ in range(50):
        if connected[0]:
            break
        time.sleep(0.1)

    if not connected[0]:
        print('연결 타임아웃')
        return

    time.sleep(1.0)

    # 고도 + 배터리 로그 (100Hz)
    log = LogConfig(name='Hover', period_in_ms=10)
    log.add_variable('stateEstimate.z', 'float')
    log.add_variable('pm.vbat', 'float')

    def on_log(ts, data, lc):
        z = data['stateEstimate.z']
        alt_history.append(z)
        current_z[0] = sum(alt_history) / len(alt_history)  # 이동평균
        vbat[0] = data['pm.vbat']

    cf.log.add_config(log)
    log.data_received_cb.add_callback(on_log)
    log.start()
    time.sleep(0.5)

    print(f'배터리: {vbat[0]:.2f}V')
    if vbat[0] < 3.7:
        print(f'⚠️  배터리 낮음! ({vbat[0]:.2f}V)')

    # Arming
    print('Arming...')
    cf.platform.send_arming_request(True)
    time.sleep(1.0)

    # Commander 언락
    cf.commander.send_setpoint(0, 0, 0, 0)
    time.sleep(0.5)

    # 초기 고도 기록
    z_base = current_z[0]
    print(f'기준 고도: {z_base:.3f}m')

    # PID 상태
    integral = 0.0
    prev_error = 0.0
    dt = 0.01  # 100Hz

    # === 이륙 ramp ===
    print(f'\n이륙 ramp...')
    for t in range(0, BASE_THRUST, 1500):
        cf.commander.send_setpoint(0, 0, 0, t)
        time.sleep(0.02)

    # === PID 호버링 ===
    total_sec = HOVER_SEC + 5  # 이륙 안정화 5초 + 호버링
    print(f'PID 호버링 시작 (목표: {TARGET_HEIGHT}m, {total_sec}초)')

    for i in range(int(total_sec / dt)):
        # 상대 고도
        rel_z = current_z[0] - z_base

        # PID
        error = TARGET_HEIGHT - rel_z
        integral += error * dt
        integral = max(-1.0, min(1.0, integral))  # anti-windup
        derivative = (error - prev_error) / dt
        prev_error = error

        thrust = int(BASE_THRUST + KP * error + KI * integral + KD * derivative)
        thrust = max(MIN_THRUST, min(MAX_THRUST, thrust))

        cf.commander.send_setpoint(0, 0, 0, thrust)

        # 1초마다 로그
        if i % 100 == 0:
            sec = i // 100
            print(f'  [{sec}s] z={rel_z:.2f}m  목표={TARGET_HEIGHT}m  thrust={thrust}  bat={vbat[0]:.2f}V')

        time.sleep(dt)

    # === 착륙 ===
    print('\n착륙...')
    thrust = BASE_THRUST
    while thrust > 20000:
        thrust -= 75
        cf.commander.send_setpoint(0, 0, 0, thrust)
        time.sleep(0.01)

    cf.commander.send_stop_setpoint()
    log.stop()
    time.sleep(0.5)
    cf.close_link()
    print('완료!')


if __name__ == '__main__':
    main()
