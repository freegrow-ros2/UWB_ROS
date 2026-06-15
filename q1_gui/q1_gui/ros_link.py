"""Mission Control GUI ↔ ROS2 브리지 노드.

GUI(Qt)와 분리된 rclpy 노드. 모든 publisher/subscriber를 보유하고,
구독한 최신 상태를 thread-safe 캐시에 저장한다. GUI는 QTimer로 이 캐시를
폴링해 위젯을 갱신하고(ROS→GUI), 명령은 publisher 헬퍼를 직접 호출한다
(GUI→ROS). rclpy.spin 은 별도 스레드에서 돈다.

기존 crazyflie_driver / drone_follow_me 토픽 인터페이스를 그대로 사용한다.
"""

import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy

from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from sensor_msgs.msg import BatteryState, Imu
from std_msgs.msg import Bool, ColorRGBA, Empty, Float32, Float32MultiArray, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from q1_gateway_msgs.msg import Anchor, AnchorArray

from q1_gui.anchor_viz import build_anchor_markers

# 드라이버의 latched ready/anchor 토픽과 맞춘 QoS
LATCHED_QOS = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class DroneState:
    """드론 1대의 최신 상태 스냅샷 (GUI가 폴링해 읽음)."""

    def __init__(self):
        self.pos = (0.0, 0.0, 0.0)
        self.vel = (0.0, 0.0, 0.0)
        self.yaw = 0.0
        self.battery = 0.0
        self.ready = False
        self.follow_status = ''
        self.last_odom_t = 0.0       # monotonic, 신선도 판정용
        # 기체 정보 (cfclient 풍)
        self.gyro = (0.0, 0.0, 0.0)          # rad/s
        self.accel = (0.0, 0.0, 0.0)         # m/s²
        self.attitude = (0.0, 0.0, 0.0)      # roll, pitch, yaw (rad)
        self.battery_pct = 0.0               # 0..1
        self.charge_status = 0               # BatteryState.power_supply_status
        self.link_quality = 0.0              # 0..100 %
        self.rssi = 0.0
        self.last_imu_t = 0.0

    @property
    def odom_fresh(self):
        return self.last_odom_t > 0.0 and (time.monotonic() - self.last_odom_t) < 1.5


class RosLink(Node):

    def __init__(self):
        super().__init__('mission_control_gui')

        self.declare_parameter('cf_names', ['cf1', 'cf2', 'cf3', 'cf4'])
        self.cf_names = [n for n in self.get_parameter('cf_names')
                         .get_parameter_value().string_array_value if n.strip()]
        if not self.cf_names:
            self.cf_names = ['cf1']

        self._lock = threading.Lock()
        self.states = {n: DroneState() for n in self.cf_names}
        self.live_anchors = None        # q1/anchors 로 받은 최신 앵커 리스트
        self._param_clients = {}        # node_name -> SetParameters client (캐시)
        self._trigger_clients = {}      # service_name -> Trigger client (캐시)
        # 터틀봇 GoTo 상태
        self.tb = {'pos': (0.0, 0.0), 'status': '', 'last_t': 0.0}

        # 드론별 publisher
        self._takeoff_pub = {}
        self._land_pub = {}
        self._cmd_pos_pub = {}
        self._cmd_rel_pub = {}
        for n in self.cf_names:
            self._takeoff_pub[n] = self.create_publisher(Float32, f'/{n}/takeoff', 10)
            self._land_pub[n] = self.create_publisher(Empty, f'/{n}/land', 10)
            self._cmd_pos_pub[n] = self.create_publisher(Point, f'/{n}/cmd_pos', 10)
            self._cmd_rel_pub[n] = self.create_publisher(Point, f'/{n}/cmd_rel', 10)

            self.create_subscription(
                Odometry, f'/{n}/odom',
                lambda msg, name=n: self._odom_cb(msg, name), 10)
            self.create_subscription(
                Float32, f'/{n}/battery',
                lambda msg, name=n: self._battery_cb(msg, name), 10)
            self.create_subscription(
                Bool, f'/{n}/ready',
                lambda msg, name=n: self._ready_cb(msg, name), LATCHED_QOS)
            self.create_subscription(
                String, f'/{n}/follow_status',
                lambda msg, name=n: self._follow_cb(msg, name), 10)
            self.create_subscription(
                Imu, f'/{n}/imu',
                lambda msg, name=n: self._imu_cb(msg, name), 10)
            self.create_subscription(
                BatteryState, f'/{n}/battery_state',
                lambda msg, name=n: self._battery_state_cb(msg, name), 10)
            self.create_subscription(
                Float32MultiArray, f'/{n}/radio',
                lambda msg, name=n: self._radio_cb(msg, name), 10)

        # 전역 publisher
        self._estop_pub = self.create_publisher(Empty, '/emergency_stop', 1)
        self._anchor_pub = self.create_publisher(AnchorArray, 'q1/anchors', LATCHED_QOS)
        self._anchor_marker_pub = self.create_publisher(
            MarkerArray, '/q1/anchors/markers', LATCHED_QOS)

        # 라이브 앵커 구독 (Anchors 탭 "라이브 채우기"용)
        self.create_subscription(
            AnchorArray, 'q1/anchors', self._anchors_cb, LATCHED_QOS)

        # 터틀봇 GoTo (q1_turtlebot/goto_node): /goal_pos 발행, /goto/status·/odom 구독
        self._goal_pos_pub = self.create_publisher(Point, '/goal_pos', 10)
        self._goal_marker_pub = self.create_publisher(Marker, '/goto/goal_marker', 10)
        self.create_subscription(String, '/goto/status', self._goto_status_cb, 10)
        self.create_subscription(Odometry, '/odom', self._tb_odom_cb, 10)

    # ------------------------------------------------------------------
    # 구독 콜백 → 캐시
    # ------------------------------------------------------------------

    def _odom_cb(self, msg: Odometry, name: str):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            s = self.states[name]
            s.pos = (p.x, p.y, p.z)
            s.vel = (v.x, v.y, v.z)
            s.yaw = yaw
            s.last_odom_t = time.monotonic()

    def _battery_cb(self, msg: Float32, name: str):
        with self._lock:
            self.states[name].battery = float(msg.data)

    def _ready_cb(self, msg: Bool, name: str):
        with self._lock:
            self.states[name].ready = bool(msg.data)

    def _follow_cb(self, msg: String, name: str):
        with self._lock:
            self.states[name].follow_status = msg.data

    def _imu_cb(self, msg: Imu, name: str):
        q = msg.orientation
        # quaternion → roll/pitch/yaw
        sinr = 2.0 * (q.w * q.x + q.y * q.z)
        cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr, cosr)
        sinp = 2.0 * (q.w * q.y - q.z * q.x)
        pitch = math.asin(max(-1.0, min(1.0, sinp)))
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        with self._lock:
            s = self.states[name]
            s.gyro = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
            s.accel = (msg.linear_acceleration.x, msg.linear_acceleration.y,
                       msg.linear_acceleration.z)
            s.attitude = (roll, pitch, yaw)
            s.last_imu_t = time.monotonic()

    def _battery_state_cb(self, msg: BatteryState, name: str):
        with self._lock:
            s = self.states[name]
            s.battery = float(msg.voltage)
            s.battery_pct = float(msg.percentage)
            s.charge_status = int(msg.power_supply_status)

    def _radio_cb(self, msg: Float32MultiArray, name: str):
        if not msg.data:
            return
        with self._lock:
            s = self.states[name]
            s.link_quality = float(msg.data[0])
            if len(msg.data) > 1:
                s.rssi = float(msg.data[1])

    def _anchors_cb(self, msg: AnchorArray):
        anchors = [{'id': a.id, 'x': a.x, 'y': a.y, 'z': a.z} for a in msg.anchors]
        with self._lock:
            self.live_anchors = anchors

    def _goto_status_cb(self, msg: String):
        with self._lock:
            self.tb['status'] = msg.data
            self.tb['last_t'] = time.monotonic()

    def _tb_odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        with self._lock:
            self.tb['pos'] = (p.x, p.y)
            self.tb['last_t'] = time.monotonic()

    # ------------------------------------------------------------------
    # GUI가 읽는 스냅샷
    # ------------------------------------------------------------------

    def snapshot(self):
        """GUI 폴링용 — 락 안에서 얕은 복사."""
        with self._lock:
            out = {}
            for n, s in self.states.items():
                out[n] = {
                    'pos': s.pos, 'vel': s.vel, 'yaw': s.yaw,
                    'battery': s.battery, 'ready': s.ready,
                    'follow_status': s.follow_status, 'odom_fresh': s.odom_fresh,
                    'gyro': s.gyro, 'accel': s.accel, 'attitude': s.attitude,
                    'battery_pct': s.battery_pct, 'charge_status': s.charge_status,
                    'link_quality': s.link_quality, 'rssi': s.rssi,
                    'imu_fresh': (s.last_imu_t > 0.0
                                  and (time.monotonic() - s.last_imu_t) < 1.5),
                }
            return out

    def take_live_anchors(self):
        with self._lock:
            return list(self.live_anchors) if self.live_anchors else None

    def tb_snapshot(self):
        with self._lock:
            fresh = (self.tb['last_t'] > 0.0
                     and (time.monotonic() - self.tb['last_t']) < 3.0)
            return {'pos': self.tb['pos'], 'status': self.tb['status'], 'fresh': fresh}

    def goto_goal(self, x, y):
        """터틀봇 목표 좌표 발행 (/goal_pos) + RViz 마커."""
        self._goal_pos_pub.publish(Point(x=float(x), y=float(y), z=0.0))
        m = Marker()
        m.header.frame_id = 'world'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'goto_goal'
        m.id = 0
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.position.z = 0.1
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.3
        m.color = ColorRGBA(r=0.1, g=0.9, b=0.3, a=0.9)
        self._goal_marker_pub.publish(m)

    # ------------------------------------------------------------------
    # 명령 헬퍼 (GUI 스레드에서 호출)
    # ------------------------------------------------------------------

    def takeoff(self, name, height):
        if name in self._takeoff_pub:
            self._takeoff_pub[name].publish(Float32(data=float(height)))

    def land(self, name):
        if name in self._land_pub:
            self._land_pub[name].publish(Empty())

    def cmd_pos(self, name, x, y, z):
        if name in self._cmd_pos_pub:
            self._cmd_pos_pub[name].publish(
                Point(x=float(x), y=float(y), z=float(z)))

    def cmd_rel(self, name, dx, dy, dz):
        if name in self._cmd_rel_pub:
            self._cmd_rel_pub[name].publish(
                Point(x=float(dx), y=float(dy), z=float(dz)))

    def estop(self):
        self._estop_pub.publish(Empty())

    def publish_anchors(self, anchors, gateway_id='gui'):
        """anchors: [{'id','pan_id'?,'x','y','z'}, ...] → q1/anchors + 마커 발행."""
        msg = AnchorArray()
        msg.gateway_id = gateway_id
        msg.stamp = self.get_clock().now().to_msg()
        for a in anchors:
            am = Anchor()
            am.id = str(a.get('id', ''))
            am.pan_id = str(a.get('pan_id', ''))
            am.initiator = bool(a.get('initiator', False))
            am.x = float(a.get('x', 0.0))
            am.y = float(a.get('y', 0.0))
            am.z = float(a.get('z', 0.0))
            msg.anchors.append(am)
        self._anchor_pub.publish(msg)
        self._anchor_marker_pub.publish(build_anchor_markers(anchors))

    # ------------------------------------------------------------------
    # 원격 노드 파라미터 런타임 설정 (Settings 탭 "런타임 적용")
    # ------------------------------------------------------------------

    def _to_param_value(self, value):
        """파이썬 값 → rcl_interfaces ParameterValue (타입 자동 판별)."""
        pv = ParameterValue()
        if isinstance(value, bool):
            pv.type = ParameterType.PARAMETER_BOOL
            pv.bool_value = value
        elif isinstance(value, int):
            pv.type = ParameterType.PARAMETER_INTEGER
            pv.integer_value = value
        elif isinstance(value, float):
            pv.type = ParameterType.PARAMETER_DOUBLE
            pv.double_value = value
        elif isinstance(value, (list, tuple)):
            if any(isinstance(v, str) for v in value):
                pv.type = ParameterType.PARAMETER_STRING_ARRAY
                pv.string_array_value = [str(v) for v in value]
            else:
                pv.type = ParameterType.PARAMETER_DOUBLE_ARRAY
                pv.double_array_value = [float(v) for v in value]
        else:
            pv.type = ParameterType.PARAMETER_STRING
            pv.string_value = str(value)
        return pv

    def set_remote_params(self, node_name, params, timeout=3.0):
        """params: {key: typed_value} 를 실행 중인 node_name 에 적용.

        반환: (성공여부, 메시지). 백그라운드 executor 가 future 를 resolve 한다.
        """
        cli = self._param_clients.get(node_name)
        if cli is None:
            cli = self.create_client(SetParameters, f'/{node_name}/set_parameters')
            self._param_clients[node_name] = cli
        if not cli.wait_for_service(timeout_sec=2.0):
            return False, f'/{node_name} 파라미터 서비스 없음 (노드 실행 중?)'

        req = SetParameters.Request()
        for k, v in params.items():
            req.parameters.append(Parameter(name=k, value=self._to_param_value(v)))

        fut = cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and (time.monotonic() - t0) < timeout:
            time.sleep(0.02)
        if not fut.done():
            return False, '응답 타임아웃'
        res = fut.result()
        fails = [(p.name, r.reason)
                 for p, r in zip(req.parameters, res.results) if not r.successful]
        if fails:
            return False, '; '.join(f'{n}: {why}' for n, why in fails)
        return True, f'{len(params)}개 적용됨'

    def get_remote_params(self, node_name, names, timeout=3.0):
        """node_name 에서 names 파라미터를 읽는다. 반환: {name: value} 또는 None."""
        cli = self.create_client(GetParameters, f'/{node_name}/get_parameters')
        if not cli.wait_for_service(timeout_sec=2.0):
            return None
        req = GetParameters.Request()
        req.names = list(names)
        fut = cli.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and (time.monotonic() - t0) < timeout:
            time.sleep(0.02)
        if not fut.done():
            return None
        out = {}
        for name, pv in zip(req.names, fut.result().values):
            out[name] = self._from_param_value(pv)
        return out

    @staticmethod
    def _from_param_value(pv):
        t = pv.type
        if t == ParameterType.PARAMETER_BOOL:
            return pv.bool_value
        if t == ParameterType.PARAMETER_INTEGER:
            return pv.integer_value
        if t == ParameterType.PARAMETER_DOUBLE:
            return pv.double_value
        if t == ParameterType.PARAMETER_STRING:
            return pv.string_value
        if t == ParameterType.PARAMETER_STRING_ARRAY:
            return list(pv.string_array_value)
        if t == ParameterType.PARAMETER_DOUBLE_ARRAY:
            return list(pv.double_array_value)
        if t == ParameterType.PARAMETER_INTEGER_ARRAY:
            return list(pv.integer_array_value)
        return None

    # ------------------------------------------------------------------
    # Trigger 서비스 호출 (연결/해제)
    # ------------------------------------------------------------------

    def call_trigger(self, service_name, timeout=5.0):
        """std_srvs/Trigger 서비스 호출. 반환: (성공여부, 메시지)."""
        cli = self._trigger_clients.get(service_name)
        if cli is None:
            cli = self.create_client(Trigger, service_name)
            self._trigger_clients[service_name] = cli
        if not cli.wait_for_service(timeout_sec=2.0):
            return False, f'{service_name} 서비스 없음 (드라이버 실행 중?)'
        fut = cli.call_async(Trigger.Request())
        t0 = time.monotonic()
        while not fut.done() and (time.monotonic() - t0) < timeout:
            time.sleep(0.02)
        if not fut.done():
            return False, '응답 타임아웃'
        res = fut.result()
        return res.success, res.message


def start_ros_link():
    """rclpy 초기화 + RosLink 노드 + 백그라운드 spin 스레드.

    반환: (node, spin_thread). 종료 시 rclpy.shutdown() 후 thread.join().
    """
    rclpy.init()
    node = RosLink()

    def _spin():
        try:
            rclpy.spin(node)
        except Exception:
            pass

    t = threading.Thread(target=_spin, daemon=True)
    t.start()
    return node, t
