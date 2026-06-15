"""앵커 + 비행 박스(boundary box)를 RViz MarkerArray로 변환.

기존 RViz config(q1_gateway/config/click_to_go.rviz, 본 패키지 mission_control.rviz)는
`/q1/anchors/markers` 토픽을 구독하지만, 현재 워크스페이스에서 이 토픽을 발행하는
노드가 없다. 본 모듈이 그 공백을 채운다.

앵커는 center-origin 좌표계(박스 중앙 = (0,0))를 가정한다. 박스 외곽선은 4 앵커의
min/max x·y로부터 자동 계산한다.
"""

from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

# 앵커별 색(uwb_sim_params.yaml 주석의 red/green/yellow/blue 순서를 따름)
_ANCHOR_COLORS = [
    (0.9, 0.1, 0.1),   # red
    (0.1, 0.8, 0.1),   # green
    (0.9, 0.9, 0.1),   # yellow
    (0.1, 0.4, 0.9),   # blue
]


def _color(i, a=1.0):
    r, g, b = _ANCHOR_COLORS[i % len(_ANCHOR_COLORS)]
    return ColorRGBA(r=r, g=g, b=b, a=a)


def build_anchor_markers(anchors, frame_id='world'):
    """anchors: [{'id','x','y','z'}, ...] → MarkerArray.

    각 앵커마다 기둥(CYLINDER) + ID 라벨(TEXT)을, 그리고 앵커들을 잇는
    박스 외곽선(LINE_STRIP)을 추가한다.
    """
    ma = MarkerArray()
    mid = 0

    for i, a in enumerate(anchors):
        x = float(a.get('x', 0.0))
        y = float(a.get('y', 0.0))
        z = float(a.get('z', 0.0))

        m = Marker()
        m.header.frame_id = frame_id
        m.ns = 'anchors'
        m.id = mid; mid += 1
        m.type = Marker.CYLINDER
        m.action = Marker.ADD
        m.pose.position.x = x
        m.pose.position.y = y
        m.pose.position.z = z + 0.1
        m.pose.orientation.w = 1.0
        m.scale.x = 0.12
        m.scale.y = 0.12
        m.scale.z = 0.2
        m.color = _color(i)
        ma.markers.append(m)

        t = Marker()
        t.header.frame_id = frame_id
        t.ns = 'anchor_labels'
        t.id = mid; mid += 1
        t.type = Marker.TEXT_VIEW_FACING
        t.action = Marker.ADD
        t.pose.position.x = x
        t.pose.position.y = y
        t.pose.position.z = z + 0.35
        t.pose.orientation.w = 1.0
        t.scale.z = 0.25
        t.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        t.text = str(a.get('id', f'A{i}'))
        ma.markers.append(t)

    # 박스 외곽선 — 4개 이상일 때만
    if len(anchors) >= 4:
        xs = [float(a.get('x', 0.0)) for a in anchors]
        ys = [float(a.get('y', 0.0)) for a in anchors]
        x0, x1 = min(xs), max(xs)
        y0, y1 = min(ys), max(ys)
        corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]

        box = Marker()
        box.header.frame_id = frame_id
        box.ns = 'flight_box'
        box.id = mid; mid += 1
        box.type = Marker.LINE_STRIP
        box.action = Marker.ADD
        box.pose.orientation.w = 1.0
        box.scale.x = 0.03
        box.color = ColorRGBA(r=0.5, g=0.5, b=0.5, a=0.8)
        for cx, cy in corners:
            box.points.append(Point(x=cx, y=cy, z=0.02))
        ma.markers.append(box)

    return ma
