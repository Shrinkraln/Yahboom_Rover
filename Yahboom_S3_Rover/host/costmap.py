"""手推建图的代价预览、静态快照与地点索引。没有控制输出。"""
import argparse
import json
import math
import os
import time
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt

TOPIC = "/global_costmap/costmap"


def cells(x, y, origin):
    ox, oy, yaw, res = origin
    dx, dy = x-ox, y-oy
    c, s = math.cos(yaw), math.sin(yaw)
    return (np.floor((dx*c+dy*s)/res).astype(int),
            np.floor((dy*c-dx*s)/res).astype(int))


def costs(grid, origin, hits, radius):
    occupied = grid >= 65
    h, w = grid.shape
    for points in hits:
        x, y = cells(*points, origin)
        keep = (x >= 0) & (x < w) & (y >= 0) & (y < h)
        occupied[y[keep], x[keep]] = True
    out = np.zeros_like(grid)
    if occupied.any():
        metres = distance_transform_edt(~occupied) * origin[3]
        out[:] = np.rint(99*np.maximum(0, 1-metres/radius))
        out[occupied] = 100
    out[grid < 0] = -1
    return out


def snapshot(folder, grid, origin):
    tmp = folder / "pending.npz"
    np.savez_compressed(tmp, grid=grid, origin=origin)
    os.replace(tmp, folder / "map.npz")


def read_map(folder):
    with np.load(folder / "map.npz", allow_pickle=False) as f:
        return f["grid"], f["origin"]


def places(folder):
    path = folder / "places.json"
    return json.loads(path.read_text()) if path.exists() else []


def mark(folder, name, x, y, aliases, radius):
    grid, origin = read_map(folder)
    if not all(map(math.isfinite, (x, y))):
        raise ValueError("无效坐标")
    i, j = cells(x, y, origin)
    if not (0 <= i < grid.shape[1] and 0 <= j < grid.shape[0]
            and costs(grid, origin, [], radius)[j, i] == 0 and grid[j, i] <= 25):
        raise ValueError("请选择已探索且在静态膨胀区外的空地")
    data = places(folder)
    names = [name, *aliases]
    used = {a for p in data for a in [p["name"], *p["aliases"]]}
    if used.intersection(names) or len(set(names)) != len(names) or any(not a.strip() for a in names):
        raise ValueError("地点名和别名需非空且唯一")
    data.append(dict(name=name, aliases=aliases, x=x, y=y, frame="map"))
    tmp = folder / "places.tmp"
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2))
    os.replace(tmp, folder / "places.json")


def resolve(folder, text):
    found = [p for p in places(folder) if any(a in text for a in [p["name"], *p["aliases"]])]
    if len(found) != 1:
        raise ValueError("没有唯一匹配地点，请明确目标")
    return found[0]


class Layer:
    def __init__(self):
        self.frames = []
        self.last = None
        self.elapsed = 0.

    def observe(self, stamp, points):
        if self.last is not None:
            dt = stamp-self.last
            if dt <= 0:
                return
            if dt <= .55:
                self.elapsed += dt
        self.last = stamp
        self.frames.append((self.elapsed, points))
        self.frames = [(t, p) for t, p in self.frames if self.elapsed-t < 5.][-128:]


def run(args):
    os.environ.setdefault("ROS_DOMAIN_ID", "20")
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from tf2_ros import Buffer, TransformListener, TransformException

    rclpy.init(args=[])
    node = rclpy.create_node("rover_costmap")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(OccupancyGrid, TOPIC, qos)
    labels = node.create_publisher(String, "/mapping_places", qos)
    layer = Layer()
    grid = origin = None
    dirty = False
    saved = -math.inf
    folder = args.folder
    print("地图目录", folder.resolve(), flush=True)

    def base(msg):
        nonlocal grid, origin, dirty
        i = msg.info
        if msg.header.frame_id != "map" or not i.width or not i.height or i.resolution <= 0:
            return
        q, p = i.origin.orientation, i.origin.position
        geometry = (p.x, p.y, 2*math.atan2(q.z, q.w), i.resolution)
        data = np.asarray(msg.data, dtype=np.int8).reshape(i.height, i.width)
        if geometry != origin or not np.array_equal(data, grid):
            grid, origin, dirty = data.copy(), geometry, True

    def scan(msg):
        ts = Time.from_msg(msg.header.stamp)
        if not -.1 <= (node.get_clock().now()-ts).nanoseconds/1e9 <= .55:
            return
        try:
            tf = buffer.lookup_transform("map", msg.header.frame_id, ts).transform
        except TransformException:
            return
        r = np.asarray(msg.ranges)
        valid = np.isfinite(r) & (r >= msg.range_min) & (r < min(8., msg.range_max))
        if not valid.any():
            return
        a = msg.angle_min + np.flatnonzero(valid)*msg.angle_increment + 2*math.atan2(tf.rotation.z, tf.rotation.w)
        layer.observe(ts.nanoseconds/1e9, (tf.translation.x+r[valid]*np.cos(a),
                                         tf.translation.y+r[valid]*np.sin(a)))

    def clear(request, response):
        layer.frames.clear()
        response.success, response.message = True, "已清空临时观测，后续回波会重新标记"
        return response

    def save():
        nonlocal dirty, saved
        if dirty:
            snapshot(folder, grid, origin)
            dirty, saved = False, time.monotonic()

    def publish():
        if grid is None:
            return
        if time.monotonic()-saved >= 10:
            save()
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp = node.get_clock().now().to_msg()
        i = msg.info
        i.height, i.width = grid.shape
        x, y, yaw, res = map(float, origin)
        i.resolution = res
        i.origin.position.x, i.origin.position.y = x, y
        i.origin.orientation.z, i.origin.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        msg.data.frombytes(costs(grid, origin, (p for _, p in layer.frames), args.radius).tobytes())
        pub.publish(msg)
        labels.publish(String(data=json.dumps(places(folder), ensure_ascii=False)))

    if args.action == "replay":
        grid, origin = read_map(folder)
    else:
        folder.mkdir(parents=True, exist_ok=False)
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        node.create_subscription(OccupancyGrid, "/map", base, qos)
        node.create_subscription(LaserScan, "/mapping_scan", scan, qos_profile_sensor_data)
        node.create_service(Trigger, "/rover/clear_dynamic", clear)
    node.create_timer(.5, publish)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    for action in ("record", "replay", "mark", "resolve"):
        p = sub.add_parser(action)
        p.add_argument("folder", type=Path)
        if action == "mark":
            p.add_argument("name")
            p.add_argument("x", type=float)
            p.add_argument("y", type=float)
            p.add_argument("aliases", nargs="*")
        if action == "resolve":
            p.add_argument("text")
        p.add_argument("--radius", type=float, default=.30)
    args = parser.parse_args()
    if not 0 < args.radius <= 5:
        parser.error("膨胀半径需在 (0, 5] 米")
    try:
        if args.action == "mark":
            mark(args.folder, args.name, args.x, args.y, args.aliases, args.radius)
        elif args.action == "resolve":
            print(json.dumps(resolve(args.folder, args.text), ensure_ascii=False))
        else:
            run(args)
    except (ValueError, OSError) as e:
        parser.error(str(e))
