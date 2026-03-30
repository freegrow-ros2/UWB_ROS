"""Crazyflie TOC 확인 - 사용 가능한 로그 변수 목록."""
import time
import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

URI = 'radio://0/80/2M'

def main():
    cflib.crtp.init_drivers()
    print(f'연결 중: {URI}')

    with SyncCrazyflie(URI, cf=Crazyflie(rw_cache='./cf_cache')) as scf:
        cf = scf.cf
        print('연결 성공!\n')

        # 로그 TOC에서 baro, state, pm 관련 변수 검색
        log_toc = cf.log.toc.toc
        keywords = ['baro', 'alt', 'height', 'asl', 'pressure', 'range', 'z']

        print('=== 고도/바로미터 관련 변수 ===')
        for group in sorted(log_toc.keys()):
            for name in sorted(log_toc[group].keys()):
                full = f'{group}.{name}'
                if any(k in full.lower() for k in keywords):
                    elem = log_toc[group][name]
                    print(f'  {full} (type: {elem.ctype})')

        print('\n=== stateEstimate 전체 ===')
        if 'stateEstimate' in log_toc:
            for name in sorted(log_toc['stateEstimate'].keys()):
                elem = log_toc['stateEstimate'][name]
                print(f'  stateEstimate.{name} (type: {elem.ctype})')

        print('\n=== pm (전원) 전체 ===')
        if 'pm' in log_toc:
            for name in sorted(log_toc['pm'].keys()):
                elem = log_toc['pm'][name]
                print(f'  pm.{name} (type: {elem.ctype})')

        print('\n=== 펌웨어 버전 ===')
        param_toc = cf.param.toc.toc
        if 'firmware' in param_toc:
            for name in param_toc['firmware']:
                print(f'  firmware.{name}')


if __name__ == '__main__':
    main()
