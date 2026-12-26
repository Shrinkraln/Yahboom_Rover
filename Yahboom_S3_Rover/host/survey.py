"""Dashboard survey mode. Check both SLAM and start-relative odometry at every command."""
import math
import time

from calibrate import scan_stats, stamp
from arena import START, SIDE, GRID_SIZES, survey_pose
from control import RosBus, ZERO, offline


def clearance_mm(radius, margin):
    if radius < 185 or margin < 50 or radius+margin >= round(START*1000):
        raise ValueError("外廓半径至少 185 mm，停车和误差余量至少 50 mm，合计须小于 800 mm")
    return (radius+margin)/1000.


def survey_plan(text):
    plan = offline(text)
    if plan["ms"] > 1000:
        raise ValueError("限域建图单步最多 1000 毫秒")
    return plan


def xy_heading(msg, frame):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    if (msg.header.frame_id != frame or not all(map(math.isfinite, (p.x,p.y,q.z,q.w)))
            or abs(math.hypot(q.z,q.w)-1) > .01):
        raise ValueError("位姿或坐标系无效")
    return p.x, p.y, 2*math.atan2(q.z, q.w)


def segment(x, y, yaw, velocity, clearance):
    vx, vy, wz = velocity
    if not (math.hypot(vx,vy) <= .08 and abs(wz) <= .30):
        raise ValueError("超出限域建图速度")
    # One second is the largest allowed pulse. Repeat this conservative lookahead
    # on each frame. A circumscribed disc covers the entire rotation.
    ex = x + vx*math.cos(yaw) - vy*math.sin(yaw)
    ey = y + vy*math.cos(yaw) + vx*math.sin(yaw)
    if not all(clearance < z < SIDE-clearance for z in (x,y,ex,ey)):
        raise ValueError("接近 2 m 边界，车体或预计行程侵入预留区")
    return ex, ey


def check_path(area, pose, odom, scan, velocity, clearance):
    i = area.info
    if (area.header.frame_id != "map" or i.width not in GRID_SIZES or i.height != i.width
            or len(area.data) != i.width**2 or not abs(i.resolution-SIDE/i.width) < 1e-6
            or not abs(i.origin.orientation.w-1) < 1e-5
            or not math.hypot(i.origin.position.x,i.origin.position.y) < 1e-6):
        raise ValueError("缺少固定 2 m 建图区域")
    size, res = i.width, SIDE/i.width
    x, y, a = xy_heading(pose, "map")
    u, v, b = survey_pose(*xy_heading(odom, "odom"))
    if math.hypot(x-u,y-v) > .12 or math.cos(a-b) < math.cos(math.radians(15)):
        raise ValueError("SLAM 与起点里程计偏差过大，停止复核")
    segment(u,v,b,velocity,clearance)
    ex, ey = segment(x,y,a,velocity,clearance)
    ok, nearest = scan_stats(scan)
    if not ok or nearest <= clearance+math.hypot(ex-x,ey-y):
        raise ValueError("全周雷达覆盖异常或净空不足")
    for j in range(6):
        px, py = x+(ex-x)*j/5, y+(ey-y)*j/5
        cell = math.floor(py/res)*size + math.floor(px/res)
        if not 0 <= area.data[cell] <= 25:
            raise ValueError("预计中心路径尚未探明或已占据")
    # Distance from each mapped obstacle to the swept centre line, including
    # half a cell diagonal for rasterization.
    dx, dy = ex-x, ey-y
    d2 = dx*dx+dy*dy
    for k, value in enumerate(area.data):
        if value < 65:
            continue
        ox, oy = (k%size+.5)*res-x, (k//size+.5)*res-y
        t = min(1., max(0., (ox*dx+oy*dy)/d2)) if d2 else 0.
        if math.hypot(ox-t*dx, oy-t*dy) <= clearance+res/math.sqrt(2):
            raise ValueError("底图障碍距预计路径过近")


def require_source(node, latest, topic, limit):
    count = node.count_publishers(topic)
    if count == 0:
        raise ValueError(f"{topic} 无发布者，请检查建图进程和 ROS_DOMAIN_ID")
    if count != 1:
        raise ValueError(f"{topic} 有 {count} 个发布者，请检查重复建图进程")
    if topic not in latest:
        hint = "，查看建图终端的 TF 和里程计提示" if topic == "/mapping_pose" else ""
        raise ValueError(f"{topic} 有 1 个发布者，本节点尚未收到首帧{hint}")
    at, msg = latest[topic]
    age = node.get_clock().now().nanoseconds/1e9 - stamp(msg)
    silence = time.monotonic()-at
    if silence > limit or not -.1 <= age <= limit:
        raise ValueError(f"{topic} 数据过期或时钟异常，帧龄 {age:.3f}s，"
                         f"距接收 {silence:.3f}s，上限 {limit:.2f}s")
    return msg


class SurveyBus(RosBus):
    survey_guard = True

    def __init__(self, clearance):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from nav_msgs.msg import OccupancyGrid
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import qos_profile_sensor_data
        self.clearance = clearance
        self.latest = {}
        self.sources = (("/survey/map", OccupancyGrid, 2.5),
                        ("/mapping_pose", PoseWithCovarianceStamped, .35),
                        ("/survey/odom", PoseWithCovarianceStamped, .30),
                        ("/mapping_scan", LaserScan, .45))
        super().__init__()
        for name, cls, _ in self.sources:
            def update(msg, topic=name):
                self.latest[topic] = (time.monotonic(), msg)
            self.node.create_subscription(cls, name, update, qos_profile_sensor_data)

    def send(self, v):
        if tuple(v) != ZERO:
            if not self.state()["four"]:
                raise ValueError("需要四轮模式")
            messages = [require_source(self.node, self.latest, topic, limit)
                        for topic, _, limit in self.sources]
            check_path(*messages, v, self.clearance)
        super().send(v)
