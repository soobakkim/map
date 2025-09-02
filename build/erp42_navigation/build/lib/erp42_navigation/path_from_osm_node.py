import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
from geometry_msgs.msg import Point
import xml.etree.ElementTree as ET
import math, os

def deg2rad(d): return d * math.pi / 180.0

class PathFromOsmNode(Node):
    def __init__(self):
        super().__init__('path_from_osm_node')

        # 입력 파라미터
        self.osm_path = self.declare_parameter('osm_path', '').get_parameter_value().string_value
        self.frame_id = self.declare_parameter('frame_id', 'map_centered').get_parameter_value().string_value
        self.way_id = self.declare_parameter('way_id', 0).get_parameter_value().integer_value  # 0이면 자동 선택(가장 긴 way)
        self.direction = self.declare_parameter('direction', 'forward').get_parameter_value().string_value  # forward|reverse
        self.downsample = self.declare_parameter('downsample', 1).get_parameter_value().integer_value  # 1이면 전체, 2면 1/2로 간격샘플
        self.scale = self.declare_parameter('scale', 0.8).get_parameter_value().double_value
        self.show_markers = self.declare_parameter('show_markers', True).get_parameter_value().bool_value
        self.centerize = self.declare_parameter('centerize', True).get_parameter_value().bool_value
        self.origin_mode = self.declare_parameter('origin_mode', 'mean').get_parameter_value().string_value  # mean|first
        self.tx = self.declare_parameter('tx', 0.0).get_parameter_value().double_value
        self.ty = self.declare_parameter('ty', 0.0).get_parameter_value().double_value

        if not os.path.exists(self.osm_path):
            raise FileNotFoundError(self.osm_path)

        # OSM 파싱
        tree = ET.parse(self.osm_path)
        root = tree.getroot()

        # 노드 좌표 읽기: x/y, local_x/local_y, lat/lon(도/미터) 지원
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
                nodes_raw.append((nid, float(lon), float(lat), 'll'))

        def ll_looks_meter():
            vals = [(lon, lat) for _,lon,lat,t in nodes_raw if t=='ll']
            if not vals: return False
            return any(abs(lat) > 90.0 or abs(lon) > 180.0 for lon, lat in vals)

        has_ll = any(t == 'll' for *_, t in nodes_raw)
        nodes_xy = {}
        if has_ll:
            if ll_looks_meter():
                for nid, lon, lat, t in nodes_raw:
                    if t == 'll':
                        nodes_xy[nid] = (lon, lat)
                    elif t in ('xy','local'):
                        nodes_xy[nid] = (lon, lat)
            else:
                R = 6378137.0
                lats = [lat for _,lon,lat,t in nodes_raw if t=='ll']
                lons = [lon for _,lon,lat,t in nodes_raw if t=='ll']
                lat0 = sum(lats)/len(lats)
                lon0 = sum(lons)/len(lons)
                clat = math.cos(deg2rad(lat0))
                for nid, lon, lat, t in nodes_raw:
                    if t == 'll':
                        x = R * deg2rad(lon - lon0) * clat
                        y = R * deg2rad(lat - lat0)
                        nodes_xy[nid] = (x, y)
                    elif t in ('xy','local'):
                        nodes_xy[nid] = (lon, lat)
        else:
            for nid, x, y, t in nodes_raw:
                nodes_xy[nid] = (x, y)

        # 재중심화(원점 이동)
        if nodes_xy:
            xs = [p[0] for p in nodes_xy.values()]
            ys = [p[1] for p in nodes_xy.values()]
            if self.origin_mode == 'first':
                first_id = next(iter(nodes_xy.keys()))
                ox, oy = nodes_xy[first_id]
            else:
                ox = sum(xs)/len(xs); oy = sum(ys)/len(ys)
        else:
            ox = oy = 0.0
        ox -= self.tx; oy -= self.ty

        # way 목록과 후보 선정
        self.ways = []
        for w in root.findall('way'):
            wid = int(w.attrib['id'])
            pts = []
            for nd in w.findall('nd'):
                ref = int(nd.attrib['ref'])
                if ref in nodes_xy:
                    x,y = nodes_xy[ref]
                    pts.append((x-ox, y-oy))
            if len(pts) >= 2:
                self.ways.append((wid, pts))

        if not self.ways:
            raise RuntimeError('No usable ways in OSM.')

        if self.way_id == 0:
            # 가장 긴 way(포인트 수 최대) 선택
            wid, pts = max(self.ways, key=lambda it: len(it[1]))
        else:
            found = [it for it in self.ways if it[0] == self.way_id]
            if not found:
                raise RuntimeError(f'way_id={self.way_id} not found in OSM.')
            wid, pts = found[0]

        if self.direction == 'reverse':
            pts = list(reversed(pts))

        if self.downsample > 1:
            pts = pts[::self.downsample]

        # Path 메시지 생성
        self.path_msg = Path()
        self.path_msg.header.frame_id = self.frame_id
        for x, y in pts:
            ps = PoseStamped()
            ps.header.frame_id = self.frame_id
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.orientation.w = 1.0
            self.path_msg.poses.append(ps)

        # 시각화용 라인도 옵션으로 퍼블리시
        self.markers = MarkerArray()
        if self.show_markers:
            m = Marker()
            m.header.frame_id = self.frame_id
            m.ns = 'plan_demo'; m.id = 0
            m.type = Marker.LINE_STRIP; m.action = Marker.ADD
            m.scale.x = self.scale
            m.color = ColorRGBA(r=0.1, g=0.8, b=0.9, a=1.0)
            for x, y in pts:
                p = Point(); p.x = x; p.y = y; p.z = 0.0
                m.points.append(p)
            self.markers.markers.append(m)

        self.plan_pub = self.create_publisher(Path, 'plan', 1)
        self.mark_pub = self.create_publisher(MarkerArray, 'plan_markers', 1)

        self.timer = self.create_timer(0.5, self.on_timer)

        self.get_logger().info(
            f'Loaded way_id={wid} points={len(pts)} from {self.osm_path} '
            f'(frame_id={self.frame_id}, downsample={self.downsample}, dir={self.direction})'
        )

    def on_timer(self):
        self.path_msg.header.stamp = self.get_clock().now().to_msg()
        for ps in self.path_msg.poses:
            ps.header.stamp = self.path_msg.header.stamp
        self.plan_pub.publish(self.path_msg)
        if self.markers.markers:
            for m in self.markers.markers:
                m.header.stamp = self.path_msg.header.stamp
            self.mark_pub.publish(self.markers)

def main(args=None):
    rclpy.init(args=args)
    node = PathFromOsmNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node(); rclpy.shutdown()
