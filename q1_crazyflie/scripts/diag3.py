"""posEstAlt와 kalman.stateZ 값 확인."""
import time
import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.crazyflie.log import LogConfig

URI = 'radio://0/80/2M'

def main():
    cflib.crtp.init_drivers()
    with SyncCrazyflie(URI, cf=Crazyflie(rw_cache='./cf_cache')) as scf:
        cf = scf.cf
        print('연결 성공!')

        log = LogConfig(name='AltCheck', period_in_ms=200)
        log.add_variable('posEstAlt.estimatedZ', 'float')
        log.add_variable('kalman.stateZ', 'float')
        log.add_variable('baro.asl', 'float')
        log.add_variable('pm.vbat', 'float')

        def on_data(ts, data, lc):
            print(f'  posEstAlt.Z={data["posEstAlt.estimatedZ"]:.3f}  '
                  f'kalman.Z={data["kalman.stateZ"]:.3f}  '
                  f'baro.asl={data["baro.asl"]:.2f}  '
                  f'vbat={data["pm.vbat"]:.2f}V')

        cf.log.add_config(log)
        log.data_received_cb.add_callback(on_data)
        log.start()

        print('\n=== Kalman 리셋 전 (3초) ===')
        time.sleep(3)

        cf.param.set_value('kalman.resetEstimation', '1')
        time.sleep(0.1)
        cf.param.set_value('kalman.resetEstimation', '0')
        print('\n=== Kalman 리셋 후 (3초) ===')
        time.sleep(3)

        # 드론을 손으로 들어올려 보세요 테스트
        print('\n=== 드론을 손으로 10cm 들어올려보세요 (5초) ===')
        time.sleep(5)

        log.stop()
        print('완료')

if __name__ == '__main__':
    main()
