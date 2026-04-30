"""
Flow deck v2 호버링 스모크 테스트 (ROS 없이 cflib 단독).

펌웨어 EKF + high-level commander로 takeoff → hover → land.
드론에서 ROS 드라이버를 띄우기 전에 Flow deck/배터리/RF가 정상인지 확인.

사용법:
  python3 scripts/flow_hover_test.py [URI] [target_height] [hover_sec]
  예: python3 scripts/flow_hover_test.py radio://0/80/2M/E7E7E7E701 0.4 5

주의:
  - 텍스처 있는 바닥 (나무결, 패턴 카펫) 위에서 실행
  - 드론 주변 1m 안에 사람/물건 없도록
"""

import sys
import time
import threading

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.log import LogConfig
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

URI = sys.argv[1] if len(sys.argv) > 1 else 'radio://0/80/2M/E7E7E7E701'
TARGET_HEIGHT = float(sys.argv[2]) if len(sys.argv) > 2 else 0.4
HOVER_SEC = float(sys.argv[3]) if len(sys.argv) > 3 else 5.0


def wait_for_kalman(cf, timeout=5.0):
    """Kalman 필터 분산이 수렴할 때까지 대기."""
    cf.param.set_value('kalman.resetEstimation', '1')
    time.sleep(0.1)
    cf.param.set_value('kalman.resetEstimation', '0')

    log = LogConfig(name='Var', period_in_ms=100)
    log.add_variable('kalman.varPX', 'float')
    log.add_variable('kalman.varPY', 'float')
    log.add_variable('kalman.varPZ', 'float')

    history = {'x': [1000.0] * 10, 'y': [1000.0] * 10, 'z': [1000.0] * 10}
    converged = threading.Event()

    def cb(ts, data, lc):
        for axis, key in (('x', 'kalman.varPX'),
                          ('y', 'kalman.varPY'),
                          ('z', 'kalman.varPZ')):
            history[axis].append(data[key])
            history[axis].pop(0)
        if all(max(history[a]) - min(history[a]) < 0.001 for a in 'xyz'):
            converged.set()

    cf.log.add_config(log)
    log.data_received_cb.add_callback(cb)
    log.start()
    ok = converged.wait(timeout)
    log.stop()
    return ok


def main():
    cflib.crtp.init_drivers()
    print(f'연결: {URI}')

    with SyncCrazyflie(URI, cf=Crazyflie(rw_cache='./cf_cache')) as scf:
        cf = scf.cf

        # Flow deck 검증
        flow2 = int(cf.param.get_value('deck.bcFlow2'))
        if flow2 != 1:
            print('ERROR: Flow deck v2가 감지되지 않았습니다. 종료.')
            return
        print('Flow deck v2 OK')

        # 배터리
        bat_log = LogConfig(name='Bat', period_in_ms=500)
        bat_log.add_variable('pm.vbat', 'float')
        vbat = [0.0]
        bat_log.data_received_cb.add_callback(
            lambda ts, d, lc: vbat.__setitem__(0, d['pm.vbat']))
        cf.log.add_config(bat_log)
        bat_log.start()
        time.sleep(1.0)
        print(f'배터리: {vbat[0]:.2f}V')
        if vbat[0] < 3.7:
            print(f'경고: 배터리 낮음 ({vbat[0]:.2f}V) — 짧게 비행할 것')

        # 펌웨어 설정
        cf.param.set_value('stabilizer.estimator', '2')
        cf.param.set_value('stabilizer.controller', '1')
        cf.param.set_value('commander.enHighLevel', '1')

        # Kalman 수렴
        print('Kalman 수렴 대기...')
        if not wait_for_kalman(cf, timeout=5.0):
            print('경고: Kalman 미수렴 (지면 텍스처 확인)')

        # Arming
        cf.platform.send_arming_request(True)
        time.sleep(0.5)

        # 이륙
        print(f'이륙 → {TARGET_HEIGHT}m')
        cf.high_level_commander.takeoff(TARGET_HEIGHT, 2.5)
        time.sleep(2.5)

        # 호버링
        print(f'호버링 {HOVER_SEC}s')
        time.sleep(HOVER_SEC)

        # 착륙
        print('착륙')
        cf.high_level_commander.land(0.0, 2.5)
        time.sleep(2.5)
        cf.high_level_commander.stop()
        bat_log.stop()
        print('완료')


if __name__ == '__main__':
    main()
