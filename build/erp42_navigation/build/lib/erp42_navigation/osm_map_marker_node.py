import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
from geometry_msgs.msg import Point
import xml.etree.ElementTree as ET
import os, math

def deg2rad(d):
    return d * math.pi / 180.0

class OsmMapMarkerNode(Node):
    def __init__(self):
        super().__init__('osm_map_marker_node')
        osm_path = self.declare_parameter('osm_path', '').get_parameter_value().string_value
        frame_id = self.declare_parameter('frame_id', 'map_centered').get_parameter_value().string_value
        color = self.declare_parameter('rgba', [0.0, 0.8, 0.2, 1.0]).get_parameter_value().double_array_value
        scale = self.declare_parameter('scale', 0.8).get_parameter_value().double_value

        # 좌표 재중심화 옵션
        centerize = self.declare_parameter('centerize', True).get_parameter_value().bool_value
        origin_mode = self.declare_parameter('origin_mode', 'mean').get_parameter_value().string_value  # 'mean' or 'first'
        tx = self.declare_parameter('tx', 0.0).get_parameter_value().double_value
        ty = self.declare_parameter('ty', 0.0).get_parameter_value().double_value

        if not os.path.exists(osm_path):
            raise FileNotFoundError(osm_path)

        tree = ET.parse(osm_path)
        root = tree.getroot()

        # 1) 노드 읽기: x/y, local_x/local_y, lat/lon(도 또는 미터) 지원
        nodes_raw = []
        for n in root.findall('node'):
            nid = int(n.attrib['id'])
            x = n.attrib.get('x'); y = n.attrib.get('y')
            lx = n.attrib.get('local_x'); ly = n.attrib.get('local_y')
            lat = n.attrib.get('lat'); lon = n.attrib.get('lon')
            if x is not None and y is not None:
                nodes_raw.append((nid, float(x), float(y), 'xy'))
            elif lx is not None and ly is not None:
                nodes_raw.append((nid, float(lx), float(ly), 'local'))
            elif lat is not None and lon is not None:
                nodes_raw.append((nid, float(lon), float(lat), 'll'))  # lon,lat 순

        # 2) lat/lon이 '도'인지 '미터'인지 감지
        def ll_looks_meter():
            vals = [(lon, lat) for _,lon,lat,t in nodes_raw if t=='ll']
            if not vals:
                return False
            return any(abs(lat) > 90.0 or abs(lon) > 180.0 for lon, lat in vals)

        has_ll = any(t == 'll' for *_, t in nodes_raw)
        nodes_xy = {}

        if has_ll:
            if ll_looks_meter():
                # lon,lat에 미터 값이 들어온 케이스 → 그대로 사용
                for nid, lon, lat, t in nodes_raw:
                    if t == 'll':
                        nodes_xy[nid] = (lon, lat)
                    elif t in ('xy', 'local'):
                        nodes_xy[nid] = (lon, lat)
            else:
                # 정상 위경도 → 중심 위도 기준 단순 투영
                R = 6378137.0
                lats = [lat for _, lon, lat, t in nodes_raw if t == 'll']
                lons = [lon for _, lon, lat, t in nodes_raw if t == 'll']
                lat0 = sum(lats) / len(lats)
                lon0 = sum(lons) / len(lons)
                clat = math.cos(deg2rad(lat0))
                for nid, lon, lat, t in nodes_raw:
                    if t == 'll':
                        x = R * deg2rad(lon - lon0) * clat
                        y = R * deg2rad(lat - lat0)
                        nodes_xy[nid] = (x, y)
                    elif t in ('xy', 'local'):
                        nodes_xy[nid] = (lon, lat)
        else:
            for nid, x, y, t in nodes_raw:
                nodes_xy[nid] = (x, y)

        # 3) 재중심화(로컬 원점으로 이동)
        if nodes_xy:
            xs = [p[0] for p in nodes_xy.values()]
            ys = [p[1] for p in nodes_xy.values()]
            if origin_mode == 'first':
                # 첫 노드를 원점으로
                first_id = next(iter(nodes_xy.keys()))
                ox, oy = nodes_xy[first_id]
            else:
                # 평균 중심을 원점으로
                ox = sum(xs) / len(xs)
                oy = sum(ys) / len(ys)
        else:
            ox = oy = 0.0

        # 사용자 보정 tx,ty 적용
        ox -= tx
        oy -= ty

        # 4) 마커 생성
        markers = MarkerArray()
        mid = 0
        ways_cnt = 0
        pts_cnt = 0

        for w in root.findall('way'):
            pts = []
            for nd in w.findall('nd'):
                ref = int(nd.attrib['ref'])
                if ref in nodes_xy:
                    x, y = nodes_xy[ref]
                    p = Point()
                    p.x = x - ox
                    p.y = y - oy
                    p.z = 0.0
                    pts.append(p)
            if len(pts) >= 2:
                m = Marker()
                m.header.frame_id = frame_id
                m.ns = 'osm_map'; m.id = mid
                m.type = Marker.LINE_STRIP; m.action = Marker.ADD
                m.scale.x = scale
                m.color = ColorRGBA(r=float(color[0]), g=float(color[1]), b=float(color[2]), a=float(color[3]))
                m.points = pts
                markers.markers.append(m)
                mid += 1
                ways_cnt += 1
                pts_cnt += len(pts)

        self._markers = markers
        self._pub = self.create_publisher(MarkerArray, 'map_markers', 1)
        self._timer = self.create_timer(0.5, lambda: self._pub.publish(self._markers))

        # 디버그 로그
        if nodes_xy:
            xmin, xmax = min(xs), max(xs)
            ymin, ymax = min(ys), max(ys)
            self.get_logger().info(
                f'Parsed nodes={len(nodes_xy)} ways={ways_cnt} total_pts={pts_cnt} '
                f'raw_bounds=[({xmin:.1f},{ymin:.1f})~({xmax:.1f},{ymax:.1f})] '
                f'origin_mode={origin_mode} centerize={centerize} tx={tx} ty={ty} '
                f'(frame_id={frame_id}) from {osm_path}'
            )
        else:
            self.get_logger().warn('No nodes parsed.')

def main(args=None):
    rclpy.init(args=args)
    node = OsmMapMarkerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node(); rclpy.shutdown()

