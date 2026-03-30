"""
Serial Listener Node for GrowSpace UWB Q1 Listener.

Reads multiple UWB tag positions from Listener via USB serial
and publishes as TagArray on q1/tags topic.

Serial data format (lep):
  POS,<idx>,<tagID>,<x>,<y>,<z>,<qf>,<flags>
"""

import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped

from q1_gateway_msgs.msg import Tag, TagArray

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

        self.port = self.get_parameter('serial_port').value
        self.baud = self.get_parameter('baud_rate').value
        self.frame_id = self.get_parameter('frame_id').value

        # Publishers
        self.pub_tags = self.create_publisher(TagArray, 'q1/tags', 10)
        self.pub_point = self.create_publisher(PointStamped, 'q1/tag/point', 10)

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

            import time
            self.ser.write(b'\r')
            time.sleep(0.3)
            self.ser.write(b'lep\r')
            time.sleep(0.3)
            self.ser.reset_input_buffer()

            self._read_thread = threading.Thread(
                target=self._read_loop, daemon=True)
            self._read_thread.start()

        except serial.SerialException as e:
            self.get_logger().error(f'Serial connection failed: {e}')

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
            tag_id = parts[2].strip()
            x = float(parts[3])
            y = float(parts[4])
            z = float(parts[5])
            qf = int(parts[6])
        except (ValueError, IndexError):
            return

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
