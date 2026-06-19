"""RViz Publish Point → Crazyflie cmd_pos / TurtleBot goto 브리지.

흐름 (드론 모드, prompt_altitude=true):
  1. RViz 좌측 상단 'Publish Point' 도구로 박스 내 임의 지점 클릭
     → /clicked_point (PointStamped, frame=world) 발행됨
  2. 본 노드가 (x, y) 캐시 후 터미널에 "고도(m) 입력:" 프롬프트
  3. 사용자가 숫자 입력 → Point(x, y, z) 발행
     - Enter만 누르면 직전 고도 재사용
     - 'c' 또는 'cancel' 입력 시 폐기

흐름 (로봇 모드, prompt_altitude=false):
  클릭 즉시 Point(x, y, default_z) 발행 — z는 보통 무시됨.

파라미터:
  target_topic     (str)   /cf1/cmd_pos              발행할 토픽
  prompt_altitude  (bool)  True                       클릭 후 고도 입력 받을지
  default_z        (float) 0.5                        초기 고도 / 로봇 모드 z
  expected_frame   (str)   world                      프레임 검증 (빈 문자열이면 검증 끔)
  min_z, max_z     (float) 0.1, 1.5                   드론 안전 클램프
  click_topic      (str)   /clicked_point             RViz 발행 토픽

사용:
  # 드론 (별도 터미널에서 stdin 입력 가능해야 함 → ros2 run, launch 아님)
  ros2 run q1_gateway click_bridge \
    --ros-args -p target_topic:=/cf1/cmd_pos -p prompt_altitude:=true

  # TurtleBot goto
  ros2 run q1_gateway click_bridge \
    --ros-args -p target_topic:=/goal_pos -p prompt_altitude:=false
"""

import sys
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, PointStamped


class ClickToCmdPosBridge(Node):
    def __init__(self):
        super().__init__('click_to_cmdpos_bridge')

        self.declare_parameter('target_topic', '/cf1/cmd_pos')
        self.declare_parameter('click_topic', '/clicked_point')
        self.declare_parameter('prompt_altitude', True)
        self.declare_parameter('default_z', 0.5)
        self.declare_parameter('expected_frame', 'world')
        self.declare_parameter('min_z', 0.1)
        self.declare_parameter('max_z', 1.5)

        self.target_topic = self.get_parameter('target_topic').value
        self.click_topic = self.get_parameter('click_topic').value
        self.prompt = bool(self.get_parameter('prompt_altitude').value)
        self.default_z = float(self.get_parameter('default_z').value)
        self.expected_frame = self.get_parameter('expected_frame').value
        self.min_z = float(self.get_parameter('min_z').value)
        self.max_z = float(self.get_parameter('max_z').value)

        self.last_z = self.default_z
        self.pending_xy = None
        self._lock = threading.Lock()

        self.pub = self.create_publisher(Point, self.target_topic, 10)
        self.create_subscription(
            PointStamped, self.click_topic, self._on_click, 10)

        self.get_logger().info(
            f'click_bridge 시작 — click={self.click_topic} → {self.target_topic} '
            f'mode={"DRONE(prompt z)" if self.prompt else "ROBOT(z=default)"} '
            f'default_z={self.default_z:.2f} '
            f'frame={self.expected_frame or "(any)"}'
        )

        if self.prompt:
            threading.Thread(target=self._stdin_loop, daemon=True).start()
            self.get_logger().info(
                '클릭 후 이 터미널에 고도 입력하세요. '
                'Enter=직전값 / c=취소 / 숫자=새 고도'
            )

    # ---------------- 클릭 콜백 ----------------
    def _on_click(self, msg: PointStamped):
        if self.expected_frame and msg.header.frame_id != self.expected_frame:
            self.get_logger().warn(
                f'프레임 불일치: 받음="{msg.header.frame_id}" '
                f'기대="{self.expected_frame}" → 무시. '
                'RViz Fixed Frame을 world로 설정하세요.'
            )
            return

        x, y = msg.point.x, msg.point.y

        if not self.prompt:
            # 로봇 모드 — 즉시 발행
            cmd = Point(x=x, y=y, z=self.default_z)
            self.pub.publish(cmd)
            self.get_logger().info(
                f'클릭 → {self.target_topic} ({x:.2f}, {y:.2f})'
            )
            return

        # 드론 모드 — (x, y) 캐시 후 프롬프트
        with self._lock:
            self.pending_xy = (x, y)
        sys.stdout.write(
            f'\n[클릭] ({x:.2f}, {y:.2f})  '
            f'고도(m) 입력 [Enter={self.last_z:.2f} / c=취소]: '
        )
        sys.stdout.flush()

    # ---------------- stdin 루프 ----------------
    def _stdin_loop(self):
        while rclpy.ok():
            try:
                line = sys.stdin.readline()
            except (EOFError, KeyboardInterrupt):
                return
            if not line:  # EOF
                return
            line = line.strip()

            with self._lock:
                if self.pending_xy is None:
                    if line:
                        self.get_logger().warn(
                            '대기 중인 클릭이 없습니다. RViz에서 먼저 클릭하세요.'
                        )
                    continue

                x, y = self.pending_xy

                if line.lower() in ('c', 'cancel'):
                    self.pending_xy = None
                    self.get_logger().info('클릭 폐기')
                    continue

                if line == '':
                    z = self.last_z
                else:
                    try:
                        z = float(line)
                    except ValueError:
                        self.get_logger().warn(
                            f'숫자 아님: "{line}" — 다시 입력하세요.'
                        )
                        sys.stdout.write(
                            f'고도(m) [Enter={self.last_z:.2f} / c=취소]: '
                        )
                        sys.stdout.flush()
                        continue

                # 클램프
                if z < self.min_z or z > self.max_z:
                    clamped = max(self.min_z, min(self.max_z, z))
                    self.get_logger().warn(
                        f'고도 {z:.2f} → [{self.min_z:.2f}, {self.max_z:.2f}] '
                        f'클램프 = {clamped:.2f}'
                    )
                    z = clamped

                self.last_z = z
                self.pending_xy = None

            cmd = Point(x=x, y=y, z=z)
            self.pub.publish(cmd)
            self.get_logger().info(
                f'발행 → {self.target_topic} ({x:.2f}, {y:.2f}, {z:.2f})'
            )


def main():
    rclpy.init()
    node = ClickToCmdPosBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
