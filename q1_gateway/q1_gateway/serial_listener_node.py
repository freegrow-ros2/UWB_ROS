"""
Serial Listener Node for GrowSpace UWB Q1 Listener.

Reads multiple UWB tag positions from Listener via USB serial
and publishes as TagArray on q1/tags topic.

Serial data format (lep):
  POS,<idx>,<tagID>,<x>,<y>,<z>,<qf>,<flags>

On startup also runs a one-shot `la` query and publishes the anchor
list once on q1/anchors (latched) for debugging.
"""

import math
import re
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PointStamped

from q1_gateway_msgs.msg import Anchor, AnchorArray, Tag, TagArray

try:
    import serial
except ImportError:
    raise ImportError(
        "pyserial is required. Install with: pip3 install pyserial"
    )


class SerialListenerNode(Node):

    def __init__(self):
        super().__init__('q1_listener')

        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('frame_id', 'uwb_link')
        # 알려진 태그 ID(4-hex, 대문자) 화이트리스트. 비어 있으면 필터 없음.
        # 미상 태그(예: 0E5F)를 무시하려면 드론 + 인적 태그 ID를 모두 채워라.
        self.declare_parameter('known_tag_ids', [''])
        # 노이즈 필터: 로우패스 + 이상치 제거
        # filtered = prev * (1-alpha) + new * alpha  (alpha=0.1 → prev*0.9 + new*0.1)
        self.declare_parameter('lpf_alpha', 0.1)      # 로우패스 계수 (0=고정, 1=필터없음)
        self.declare_parameter('outlier_m', 0.5)      # 이상치 제거 임계 (m), 0이면 비활성

        self.port = self.get_parameter('serial_port').value
        self.baud = self.get_parameter('baud_rate').value
        self.frame_id = self.get_parameter('frame_id').value
        raw_known = list(
            self.get_parameter('known_tag_ids').get_parameter_value().string_array_value)
        self.known_tag_ids = {t.strip().upper() for t in raw_known if t.strip()}
        if self.known_tag_ids:
            self.get_logger().info(
                f'Tag whitelist active: {sorted(self.known_tag_ids)} '
                '(other tag IDs will be ignored)')
        else:
            self.get_logger().info('No tag whitelist — publishing all observed tags')
        self._lpf_alpha = float(self.get_parameter('lpf_alpha').value)
        self._outlier_m = float(self.get_parameter('outlier_m').value)
        # 태그별 로우패스 필터 상태: {tag_id: [x, y, z]}
        self._lpf_state: dict[str, list[float]] = {}

        # Publishers
        self.pub_tags = self.create_publisher(TagArray, 'q1/tags', 10)
        self.pub_point = self.create_publisher(PointStamped, 'q1/tag/point', 10)
        # Latched so late subscribers still see the one-shot anchor list
        latched_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_anchors = self.create_publisher(
            AnchorArray, 'q1/anchors', latched_qos)

        # Tag buffer: collect tags then publish as array
        self._tag_buffer = {}
        self._lock = threading.Lock()

        # Publish TagArray at 10Hz
        self.create_timer(0.1, self._publish_tags)

        # Serial connection
        self.ser = None
        self._running = True
        self._connect_serial()

    def _connect_serial(self):
        try:
            self.ser = serial.Serial(
                port=self.port,
                baudrate=self.baud,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=1.0,
            )
            self.get_logger().info(
                f'Listener connected: {self.port} @ {self.baud} baud')

            self.ser.write(b'\r')
            time.sleep(0.3)
            self.ser.reset_input_buffer()

            # One-shot anchor query for debugging at startup
            self._query_anchors_once()

            self.ser.write(b'lep\r')
            time.sleep(0.3)
            self.ser.reset_input_buffer()

            self._read_thread = threading.Thread(
                target=self._read_loop, daemon=True)
            self._read_thread.start()

        except serial.SerialException as e:
            self.get_logger().error(f'Serial connection failed: {e}')

    def _query_anchors_once(self):
        """Send `la`, parse anchor list, log + publish once on q1/anchors."""
        # `la` lines look like:
        #   [000166.130 INF]    0) id=000000000000DC08 seat=0 seens=120 rssi=-83 cl=00000000 nbr=00000000 pos=0.00:0.00:0.00
        pattern = re.compile(
            r'\d+\)\s+id=([0-9A-Fa-f]+)\s+.*?pos=(-?[\d.]+):(-?[\d.]+):(-?[\d.]+)')

        self.ser.reset_input_buffer()
        self.ser.write(b'la\r')

        deadline = time.time() + 1.5
        anchors = []
        while time.time() < deadline:
            raw = self.ser.readline().decode('utf-8', errors='ignore').strip()
            if not raw:
                continue
            m = pattern.search(raw)
            if not m:
                continue
            full_id, ax, ay, az = m.groups()
            a = Anchor()
            a.id = full_id[-4:].upper()  # match POS line short-ID format
            a.pan_id = ''
            a.initiator = False
            a.x = float(ax)
            a.y = float(ay)
            a.z = float(az)
            anchors.append(a)

        if not anchors:
            self.get_logger().warn('Anchor query returned no anchors')
            return

        msg = AnchorArray()
        msg.gateway_id = 'listener'
        msg.stamp = self.get_clock().now().to_msg()
        msg.anchors = anchors
        self.pub_anchors.publish(msg)

        self.get_logger().info(f'Anchors detected ({len(anchors)}):')
        for a in anchors:
            self.get_logger().info(
                f'  {a.id}  pos=({a.x:.2f}, {a.y:.2f}, {a.z:.2f})')

    def _read_loop(self):
        while self._running and self.ser and self.ser.is_open:
            try:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                if not line:
                    continue
                if line.startswith('POS'):
                    self._parse_pos(line)
            except serial.SerialException as e:
                self.get_logger().error(f'Serial read error: {e}')
                break
            except Exception as e:
                self.get_logger().warn(f'Parse error: {e}')

    def _parse_pos(self, line: str):
        """Parse: POS,<idx>,<tagID>,<x>,<y>,<z>,<qf>[,<flags>]"""
        parts = line.split(',')
        if len(parts) < 7:
            return

        try:
            tag_id = parts[2].strip().upper()
            x = float(parts[3])
            y = float(parts[4])
            z = float(parts[5])
            qf = int(parts[6])
        except (ValueError, IndexError):
            return

        if self.known_tag_ids and tag_id not in self.known_tag_ids:
            return

        # 이상치 제거 + 로우패스 필터 (센서값 수신 시에만 계산)
        prev = self._lpf_state.get(tag_id)
        if prev is not None:
            if self._outlier_m > 0.0 and math.hypot(x - prev[0], y - prev[1]) > self._outlier_m:
                return  # 이상치 버림
            x = prev[0] * (1.0 - self._lpf_alpha) + x * self._lpf_alpha
            y = prev[1] * (1.0 - self._lpf_alpha) + y * self._lpf_alpha
            z = prev[2] * (1.0 - self._lpf_alpha) + z * self._lpf_alpha
        self._lpf_state[tag_id] = [x, y, z]

        now = self.get_clock().now().to_msg()

        tag_msg = Tag()
        tag_msg.stamp = now
        tag_msg.id = tag_id
        tag_msg.x = x
        tag_msg.y = y
        tag_msg.z = z
        tag_msg.quality = qf

        with self._lock:
            self._tag_buffer[tag_id] = tag_msg

        # PointStamped for RViz
        pt = PointStamped()
        pt.header.stamp = now
        pt.header.frame_id = self.frame_id
        pt.point.x = x
        pt.point.y = y
        pt.point.z = z
        self.pub_point.publish(pt)

        self.get_logger().debug(
            f'TAG {tag_id}: ({x:.2f}, {y:.2f}, {z:.2f}) qf={qf}')

    def _publish_tags(self):
        with self._lock:
            if not self._tag_buffer:
                return
            msg = TagArray()
            msg.stamp = self.get_clock().now().to_msg()
            msg.gateway_id = 'listener'
            msg.tags = list(self._tag_buffer.values())
            self.pub_tags.publish(msg)

    def destroy_node(self):
        self._running = False
        if self.ser and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SerialListenerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
