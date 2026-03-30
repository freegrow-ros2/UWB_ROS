"""
Serial Tag Node for GrowSpace UWB Developer Tag.

Reads UWB position data directly from Developer Tag via USB serial
and publishes as ROS2 topics. No gateway needed.

Serial data formats:
  lep: POS,0,<tagID>,<x>,<y>,<z>,<qf>
  lec: DIST,<n>,AN0,<id>,<ax>,<ay>,<az>,<dist>,...,POS,<x>,<y>,<z>,<qf>
"""

import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped

from q1_gateway_msgs.msg import Tag, TagFullData, AnchorDistance

try:
    import serial
except ImportError:
    raise ImportError(
        "pyserial is required. Install with: pip3 install pyserial"
    )


class SerialTagNode(Node):
    """Reads UWB tag position from serial and publishes ROS2 topics."""

    def __init__(self):
        super().__init__('q1_serial_tag')

        # Declare parameters
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('mode', 'lep')  # 'lep' or 'lec'
        self.declare_parameter('frame_id', 'uwb_link')
        self.declare_parameter('update_rate_normal', 1)   # x100ms
        self.declare_parameter('update_rate_static', 10)  # x100ms
        self.declare_parameter('device_type', 'tag')  # 'tag' or 'listener'

        self.port = self.get_parameter('serial_port').value
        self.baud = self.get_parameter('baud_rate').value
        self.mode = self.get_parameter('mode').value
        self.frame_id = self.get_parameter('frame_id').value
        self.rate_normal = self.get_parameter('update_rate_normal').value
        self.rate_static = self.get_parameter('update_rate_static').value
        self.device_type = self.get_parameter('device_type').value

        # Publishers
        self.pub_tag = self.create_publisher(Tag, 'q1/tag/pose', 10)
        self.pub_point = self.create_publisher(
            PointStamped, 'q1/tag/point', 10)
        self.pub_full = self.create_publisher(
            TagFullData, 'q1/tag/full', 10)

        # Serial connection
        self.ser = None
        self._running = True
        self._connect_serial()

    def _connect_serial(self):
        """Open serial port and start reading thread."""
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
                f'Connected to {self.port} at {self.baud} baud')

            import time

            if self.device_type == 'listener':
                # Listener: les로 리스너 활성화 후 lep로 위치 출력
                self.get_logger().info('Listener 모드 초기화...')
                self._send_command('\r')
                time.sleep(0.5)
                self._send_command('les')
                time.sleep(0.5)
                self._send_command(self.mode)
            else:
                # Tag: reset → update rate → mode
                self._send_command('reset')
                time.sleep(2.0)
                self._send_command(
                    f'aurs {self.rate_normal} {self.rate_static}')
                time.sleep(0.5)
                self._send_command(self.mode)

            # Start reading thread
            self._read_thread = threading.Thread(
                target=self._read_loop, daemon=True)
            self._read_thread.start()

        except serial.SerialException as e:
            self.get_logger().error(f'Serial connection failed: {e}')
            self.get_logger().error(
                f'Check: 1) Device connected  2) Port={self.port}  '
                f'3) Permission: sudo chmod 666 {self.port}')

    def _send_command(self, cmd: str):
        """Send a command string to the tag."""
        if self.ser and self.ser.is_open:
            self.ser.write(f'{cmd}\r'.encode('utf-8'))
            self.get_logger().info(f'Sent command: {cmd}')

    def _read_loop(self):
        """Continuously read serial data and parse."""
        while self._running and self.ser and self.ser.is_open:
            try:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                if not line:
                    continue

                if line.startswith('POS'):
                    self._parse_lep(line)
                elif line.startswith('DIST'):
                    self._parse_lec(line)

            except serial.SerialException as e:
                self.get_logger().error(f'Serial read error: {e}')
                break
            except Exception as e:
                self.get_logger().warn(f'Parse error: {e} | line: {line}')

    def _parse_lep(self, line: str):
        """Parse lep format: POS,0,<tagID>,<x>,<y>,<z>,<qf>"""
        parts = line.split(',')
        if len(parts) < 7:
            return

        try:
            tag_id = parts[2].strip()
            x = float(parts[3])
            y = float(parts[4])
            z = float(parts[5])
            qf = int(parts[6])
        except (ValueError, IndexError) as e:
            self.get_logger().debug(f'lep parse skip: {e}')
            return

        now = self.get_clock().now().to_msg()

        # Publish Tag message
        tag_msg = Tag()
        tag_msg.stamp = now
        tag_msg.id = tag_id
        tag_msg.x = x
        tag_msg.y = y
        tag_msg.z = z
        tag_msg.quality = qf
        self.pub_tag.publish(tag_msg)

        # Publish PointStamped (for rviz)
        pt_msg = PointStamped()
        pt_msg.header.stamp = now
        pt_msg.header.frame_id = self.frame_id
        pt_msg.point.x = x
        pt_msg.point.y = y
        pt_msg.point.z = z
        self.pub_point.publish(pt_msg)

        self.get_logger().debug(
            f'TAG {tag_id}: ({x:.2f}, {y:.2f}, {z:.2f}) qf={qf}')

    def _parse_lec(self, line: str):
        """Parse lec format:
        DIST,<n>,AN0,<id>,<ax>,<ay>,<az>,<dist>,...,POS,<x>,<y>,<z>,<qf>
        """
        parts = line.split(',')
        if len(parts) < 3:
            return

        try:
            anchor_count = int(parts[1])
        except ValueError:
            return

        now = self.get_clock().now().to_msg()
        full_msg = TagFullData()
        full_msg.stamp = now
        full_msg.anchor_count = anchor_count

        # Parse anchor distances: each anchor has 5 fields (ANx, id, x, y, z, dist)
        idx = 2
        for _ in range(anchor_count):
            if idx + 5 >= len(parts):
                break
            try:
                # ANx label
                # anchor_label = parts[idx]  # AN0, AN1, ...
                anchor_id = parts[idx + 1].strip()
                ax = float(parts[idx + 2])
                ay = float(parts[idx + 3])
                az = float(parts[idx + 4])
                dist = float(parts[idx + 5])

                ad = AnchorDistance()
                ad.id = anchor_id
                ad.x = ax
                ad.y = ay
                ad.z = az
                ad.distance = dist
                full_msg.anchors.append(ad)

                idx += 6
            except (ValueError, IndexError):
                idx += 6
                continue

        # Find POS section
        try:
            pos_idx = parts.index('POS')
            x = float(parts[pos_idx + 1])
            y = float(parts[pos_idx + 2])
            z = float(parts[pos_idx + 3])
            qf = int(parts[pos_idx + 4])
        except (ValueError, IndexError):
            return

        full_msg.tag_id = full_msg.anchors[0].id if full_msg.anchors else ''
        full_msg.x = x
        full_msg.y = y
        full_msg.z = z
        full_msg.quality = qf

        self.pub_full.publish(full_msg)

        # Also publish simple Tag + PointStamped
        tag_msg = Tag()
        tag_msg.stamp = now
        tag_msg.x = x
        tag_msg.y = y
        tag_msg.z = z
        tag_msg.quality = qf
        self.pub_tag.publish(tag_msg)

        pt_msg = PointStamped()
        pt_msg.header.stamp = now
        pt_msg.header.frame_id = self.frame_id
        pt_msg.point.x = x
        pt_msg.point.y = y
        pt_msg.point.z = z
        self.pub_point.publish(pt_msg)

        self.get_logger().debug(
            f'TAG: ({x:.2f}, {y:.2f}, {z:.2f}) qf={qf} anchors={anchor_count}')

    def destroy_node(self):
        """Cleanup serial connection."""
        self._running = False
        if self.ser and self.ser.is_open:
            self.get_logger().info('Closing serial port...')
            self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SerialTagNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
