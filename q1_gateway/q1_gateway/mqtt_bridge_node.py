"""
MQTT Bridge Node for GrowSpace UWB Creator Kit Q1 Gateway.

Subscribes to MQTT topics from the Q1 Gateway and republishes
the UWB positioning data as ROS2 messages.

MQTT Topics:
  - uwb/gateway/start/#   : Gateway boot message (once)
  - uwb/gateway/config/#  : Heartbeat (every ~10s)
  - uwb/gateway/devices/# : Anchor and Tag position data
"""

import json
import threading

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from builtin_interfaces.msg import Time as TimeMsg

from q1_gateway_msgs.msg import (
    GatewayStatus,
    Anchor,
    AnchorArray,
    Tag,
    TagArray,
)

try:
    import paho.mqtt.client as mqtt
except ImportError:
    raise ImportError(
        "paho-mqtt is required. Install with: pip3 install paho-mqtt"
    )


class MqttBridgeNode(Node):
    """ROS2 node that bridges MQTT data from Q1 Gateway to ROS2 topics."""

    def __init__(self):
        super().__init__('q1_mqtt_bridge')

        # Declare parameters
        self.declare_parameter('mqtt_broker_ip', '127.0.0.1')
        self.declare_parameter('mqtt_broker_port', 1883)
        self.declare_parameter('mqtt_username', '')
        self.declare_parameter('mqtt_password', '')
        self.declare_parameter('mqtt_client_id', 'q1_ros2_bridge')
        self.declare_parameter('project_id', '')

        # Read parameters
        self.broker_ip = self.get_parameter('mqtt_broker_ip').value
        self.broker_port = self.get_parameter('mqtt_broker_port').value
        self.mqtt_username = self.get_parameter('mqtt_username').value
        self.mqtt_password = self.get_parameter('mqtt_password').value
        self.client_id = self.get_parameter('mqtt_client_id').value
        self.project_id = self.get_parameter('project_id').value

        # Create publishers
        self.pub_gateway_status = self.create_publisher(
            GatewayStatus, 'q1/gateway/status', 10)
        self.pub_anchors = self.create_publisher(
            AnchorArray, 'q1/anchors', 10)
        self.pub_tags = self.create_publisher(
            TagArray, 'q1/tags', 10)

        # Setup MQTT client (paho-mqtt v2.x API)
        self.mqtt_client = mqtt.Client(
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            client_id=self.client_id,
            protocol=mqtt.MQTTv311,
        )
        if self.mqtt_username:
            self.mqtt_client.username_pw_set(
                self.mqtt_username, self.mqtt_password)

        self.mqtt_client.on_connect = self._on_connect
        self.mqtt_client.on_disconnect = self._on_disconnect
        self.mqtt_client.on_message = self._on_message

        # Connect to MQTT broker in a separate thread
        self._connect_mqtt()

        self.get_logger().info(
            f'Q1 MQTT Bridge started - broker: {self.broker_ip}:{self.broker_port}'
        )

    def _connect_mqtt(self):
        """Connect to MQTT broker (non-blocking)."""
        def connect_thread():
            try:
                self.mqtt_client.connect(
                    self.broker_ip, self.broker_port, keepalive=60)
                self.mqtt_client.loop_start()
            except Exception as e:
                self.get_logger().error(f'MQTT connection failed: {e}')

        thread = threading.Thread(target=connect_thread, daemon=True)
        thread.start()

    def _on_connect(self, client, userdata, flags, reason_code, properties):
        """Callback when MQTT connection is established."""
        if reason_code == 0:
            self.get_logger().info('Connected to MQTT broker')
            # Subscribe to all Q1 gateway topics
            topics = [
                ('uwb/gateway/start/#', 0),
                ('uwb/gateway/config/#', 0),
                ('uwb/gateway/devices/#', 0),
            ]
            client.subscribe(topics)
            self.get_logger().info(
                'Subscribed to uwb/gateway/start/#, config/#, devices/#')
        else:
            self.get_logger().error(
                f'MQTT connection failed with code: {reason_code}')

    def _on_disconnect(self, client, userdata, flags, reason_code, properties):
        """Callback when MQTT connection is lost."""
        if reason_code != 0:
            self.get_logger().warn(
                f'MQTT disconnected unexpectedly (rc={reason_code}), will auto-reconnect')

    def _on_message(self, client, userdata, msg):
        """Callback when MQTT message is received."""
        try:
            payload = json.loads(msg.payload.decode('utf-8'))
            topic = msg.topic

            if 'uwb/gateway/start' in topic:
                self._handle_gateway_status(payload)
            elif 'uwb/gateway/config' in topic:
                self._handle_gateway_status(payload)
            elif 'uwb/gateway/devices' in topic:
                self._handle_devices(payload)
            else:
                self.get_logger().debug(f'Unknown topic: {topic}')

        except json.JSONDecodeError as e:
            self.get_logger().warn(f'Invalid JSON on {msg.topic}: {e}')
        except Exception as e:
            self.get_logger().error(
                f'Error processing message on {msg.topic}: {e}')

    def _now_stamp(self) -> TimeMsg:
        """Get current ROS time as a Time message."""
        now = self.get_clock().now()
        return now.to_msg()

    def _handle_gateway_status(self, data: dict):
        """Publish gateway start/config data as GatewayStatus."""
        msg = GatewayStatus()
        msg.uwb_id = str(data.get('uwbID', ''))
        msg.pan_id = str(data.get('panID', ''))
        msg.ip = str(data.get('ip', ''))
        msg.stamp = self._now_stamp()

        self.pub_gateway_status.publish(msg)
        self.get_logger().debug(
            f'Gateway status: uwbID={msg.uwb_id}, ip={msg.ip}')

    def _handle_devices(self, data: dict):
        """Parse and publish anchor/tag data from devices topic."""
        gateway_id = str(data.get('gatewayID', ''))

        # Handle anchors
        if 'anchors' in data:
            anchor_msg = AnchorArray()
            anchor_msg.gateway_id = gateway_id
            anchor_msg.stamp = self._now_stamp()

            for a in data['anchors']:
                anchor = Anchor()
                anchor.id = str(a.get('id', ''))
                anchor.pan_id = str(a.get('panID', ''))
                anchor.initiator = bool(a.get('initiator', False))
                anchor.x = float(a.get('x', 0.0))
                anchor.y = float(a.get('y', 0.0))
                anchor.z = float(a.get('z', 0.0))
                anchor_msg.anchors.append(anchor)

            self.pub_anchors.publish(anchor_msg)
            self.get_logger().debug(
                f'Published {len(anchor_msg.anchors)} anchors from {gateway_id}')

        # Handle tags
        if 'tags' in data:
            tag_msg = TagArray()
            tag_msg.gateway_id = gateway_id
            tag_msg.stamp = self._now_stamp()

            for t in data['tags']:
                tag = Tag()
                tag.id = str(t.get('id', ''))
                tag.pan_id = str(t.get('panID', ''))
                tag.x = float(t.get('x', 0.0))
                tag.y = float(t.get('y', 0.0))
                tag.z = float(t.get('z', 0.0))
                tag_msg.tags.append(tag)

            self.pub_tags.publish(tag_msg)
            self.get_logger().debug(
                f'Published {len(tag_msg.tags)} tags from {gateway_id}')

    def destroy_node(self):
        """Cleanup MQTT connection on shutdown."""
        self.get_logger().info('Shutting down MQTT bridge...')
        self.mqtt_client.loop_stop()
        self.mqtt_client.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MqttBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
