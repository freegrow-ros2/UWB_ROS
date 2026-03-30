"""Crazyflie 진단: 연결 → 배터리/위치/바로미터 로그 확인."""
import time
import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.log import LogConfig

URI = 'radio://0/80/2M'

def main():
    cflib.crtp.init_drivers()
    print(f'연결 중: {URI}')

    with SyncCrazyflie(URI, cf=Crazyflie(rw_cache='./cf_cache')) as scf:
        cf = scf.cf
        print('연결 성공!')

        # 배터리 로그
        log_bat = LogConfig(name='Battery', period_in_ms=500)
        log_bat.add_variable('pm.vbat', 'float')
        log_bat.add_variable('pm.state', 'uint8_t')

        # 위치 로그
        log_pos = LogConfig(name='Position', period_in_ms=500)
        log_pos.add_variable('stateEstimate.x', 'float')
        log_pos.add_variable('stateEstimate.y', 'float')
        log_pos.add_variable('stateEstimate.z', 'float')

        # 바로미터 로그
        log_baro = LogConfig(name='Baro', period_in_ms=500)
        log_baro.add_variable('baro.asl', 'float')
        log_baro.add_variable('baro.pressure', 'float')

        def on_bat(ts, data, lc):
            print(f'  [배터리] vbat={data["pm.vbat"]:.2f}V  state={data["pm.state"]}')

        def on_pos(ts, data, lc):
            print(f'  [위치]   x={data["stateEstimate.x"]:.3f}  y={data["stateEstimate.y"]:.3f}  z={data["stateEstimate.z"]:.3f}')

        def on_baro(ts, data, lc):
            print(f'  [바로]   asl={data["baro.asl"]:.2f}m  pressure={data["baro.pressure"]:.1f}Pa')

        cf.log.add_config(log_bat)
        log_bat.data_received_cb.add_callback(on_bat)
        log_bat.start()

        cf.log.add_config(log_pos)
        log_pos.data_received_cb.add_callback(on_pos)
        log_pos.start()

        cf.log.add_config(log_baro)
        log_baro.data_received_cb.add_callback(on_baro)
        log_baro.start()

        print('\n=== 5초간 데이터 수신 ===')
        time.sleep(5)

        # Kalman 리셋 후 확인
        print('\n=== Kalman 리셋 ===')
        cf.param.set_value('kalman.resetEstimation', '1')
        time.sleep(0.1)
        cf.param.set_value('kalman.resetEstimation', '0')
        print('리셋 완료, 2초 대기...')
        time.sleep(2)

        print('\n=== 리셋 후 데이터 ===')
        time.sleep(3)

        log_bat.stop()
        log_pos.stop()
        log_baro.stop()
        print('\n진단 완료')


if __name__ == '__main__':
    main()
