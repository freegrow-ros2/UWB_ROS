"""Crazyradio PA 스캔 노드 - 주변 Crazyflie 드론을 검색합니다."""

import rclpy
from rclpy.node import Node

import cflib.crtp


class CrazyflieScanNode(Node):

    def __init__(self):
        super().__init__('crazyflie_scan')
        self.get_logger().info('Crazyradio PA 초기화 중...')
        cflib.crtp.init_drivers()
        self.get_logger().info('초기화 완료. 드론 스캔 시작...')
        self._scan()

    def _scan(self):
        self.get_logger().info('채널 스캔 중 (약 5초 소요)...')
        available = cflib.crtp.scan_interfaces()

        if not available:
            self.get_logger().warn('발견된 Crazyflie가 없습니다.')
            self.get_logger().info('확인 사항:')
            self.get_logger().info('  1. Crazyflie 전원이 켜져 있는지')
            self.get_logger().info('  2. Crazyradio PA가 USB에 연결되어 있는지')
            self.get_logger().info('  3. udev 규칙이 설정되어 있는지')
        else:
            self.get_logger().info(f'=== {len(available)}대의 Crazyflie 발견 ===')
            for i, iface in enumerate(available):
                self.get_logger().info(f'  [{i}] URI: {iface[0]}')


def main(args=None):
    rclpy.init(args=args)
    node = CrazyflieScanNode()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
