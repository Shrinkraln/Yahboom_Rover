"""起点固定 2 m 方形代价图、静态快照与地点索引。没有控制输出。"""
import argparse
import json
import math
import os
import time
import signal
import tempfile
from pathlib import Path

import numpy as np
from arena import START, SIDE, SIZE, RES, transform_origin


TOPIC = "/global_costmap/costmap"


def cells(x, y, origin):
    ox, oy, yaw, res = origin
    dx, dy = x-ox, y-oy
    c, s = math.cos(yaw), math.sin(yaw)
    return (np.floor((dx*c+dy*s)/res).astype(int),
            np.floor((dy*c-dx*s)/res).astype(int))


def crop(data, geometry, origin):
    """Sample the full SLAM map at fixed world cell centres, even after expansion."""
    res = origin[3]
    n = round(SIDE/res)
    row, col = np.indices((n,n))
    x, y = cells(origin[0]+(col+.5)*res, origin[1]+(row+.5)*res, geometry)
    keep = (x >= 0) & (y >= 0) & (x < data.shape[1]) & (y < data.shape[0])
    result = np.full((n,n), -1, dtype=np.int8)
    result[keep] = data[y[keep], x[keep]]
    return result


def in_square(x, y, origin):
    return (x >= origin[0]) & (x < origin[0]+2) & (y >= origin[1]) & (y < origin[1]+2)


def costs(grid, origin, hits, radius):
    occupied = grid >= 65
    h, w = grid.shape
    for points in hits:
        x, y = cells(*points, origin)
        keep = (x >= 0) & (x < w) & (y >= 0) & (y < h)
        occupied[y[keep], x[keep]] = True
    out = np.zeros_like(grid)
    if occupied.any():
        if max(h,w) <= SIZE:
            # Exact separable squared distances for the small survey grid.
            # Avoid an ABI dependency on system SciPy for this path.
            xs, ys = np.arange(w), np.arange(h)
            dx = (xs[:,None]-xs)**2
            dy = (ys[:,None]-ys)**2
            row = np.where(occupied[:,None,:], dx, np.inf).min(axis=2)
            metres = np.sqrt((row[None,:,:]+dy[:,:,None]).min(axis=1))*origin[3]
        else:
            from scipy.ndimage import distance_transform_edt
            metres = distance_transform_edt(~occupied) * origin[3]
        out[:] = np.rint(99*np.maximum(0, 1-metres/radius))
        out[occupied] = 100
    out[grid < 0] = -1
    return out


def snapshot(folder, grid, origin, cost=None, radius=.30):
    tmp = folder / "pending.npz"
    if cost is None:
        cost = costs(grid, origin, [], radius)
    np.savez_compressed(tmp, grid=grid, origin=origin, cost=cost, radius=radius,
                        saved_unix=time.time())
    os.replace(tmp, folder / "map.npz")


def save_result(folder, grid, origin, cost, radius):
    """Commit the three files together, never replace an earlier run."""
    if grid is None or not np.any(grid >= 0):
        return False
    folder = Path(folder)
    folder.parent.mkdir(parents=True, exist_ok=True)
    if folder.exists():
        raise FileExistsError(f"保留已有地图，拒绝覆盖 {folder}")
    # ROS row 0 is at the bottom. PGM row 0 is at the top.
    pixels = np.full(grid.shape, 205, dtype=np.uint8)
    pixels[(grid >= 0) & (grid <= 25)] = 254
    pixels[grid >= 65] = 0
    h, w = grid.shape
    x, y, yaw, res = map(float, origin)
    with tempfile.TemporaryDirectory(dir=folder.parent, prefix=".saving-") as d:
        tmp = Path(d)
        snapshot(tmp, grid, origin, cost, radius)
        (tmp/"map.pgm").write_bytes(f"P5\n{w} {h}\n255\n".encode()+pixels[::-1].tobytes())
        (tmp/"map.yaml").write_text(
            f"image: map.pgm\nmode: trinary\nresolution: {res}\norigin: [{x}, {y}, {yaw}]\n"
            "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n", encoding="utf-8")
        tmp.rename(folder)
    return True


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
    recorded = None
    session = node.get_clock().now().to_msg()
    slam_topic = os.getenv("ROVER_SLAM_TOPIC", "/slam/full_map")
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    # Finish the current callback before exporting. Repeated Ctrl+C / SIGTERM
    # only set a flag and cannot interrupt a write in progress.
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    folder = args.folder
    print("地图目录", folder.resolve(), flush=True)

    def message(data, geometry=None):
        msg = OccupancyGrid()
        msg.header.frame_id = "map"
        msg.header.stamp = node.get_clock().now().to_msg()
        i = msg.info
        i.map_load_time = session
        i.height, i.width = data.shape
        x, y, yaw, res = map(float, geometry if geometry is not None else origin)
        i.resolution = res
        i.origin.position.x, i.origin.position.y = x, y
        i.origin.orientation.z, i.origin.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        msg.data.frombytes(data.tobytes())
        return msg

    def base(msg):
        nonlocal grid, origin
        i = msg.info
        if (node.count_publishers(slam_topic) != 1 or msg.header.frame_id != "slam_map"
                or not i.width or not i.height or i.resolution <= 0):
            return
        try:
            tf = buffer.lookup_transform("map", "slam_map", Time()).transform
        except TransformException:
            return
        v, r = tf.translation, tf.rotation
        q, p = i.origin.orientation, i.origin.position
        geometry = transform_origin((v.x,v.y,2*math.atan2(r.z,r.w)),
                                    (p.x,p.y,2*math.atan2(q.z,q.w),i.resolution))
        msg.header.frame_id = "map"
        p.x, p.y = geometry[:2]
        q.z, q.w = math.sin(geometry[2]/2), math.cos(geometry[2]/2)
        full.publish(msg)
        data = np.asarray(msg.data, dtype=np.int8).reshape(i.height, i.width)
        if origin is None:
            origin = (0., 0., 0., RES)
            print(f"锁定起点 map ({START:.2f}, {START:.2f})，{SIZE} × {SIZE} 格，{RES:.3f} m/格", flush=True)
        cropped = crop(data, geometry, origin)
        if not np.any(cropped >= 0):
            return
        grid = cropped
        area.publish(message(grid))

    def scan(msg, display_only=False):
        if origin is None:
            return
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
        x = tf.translation.x+r[valid]*np.cos(a)
        y = tf.translation.y+r[valid]*np.sin(a)
        keep = in_square(x, y, origin)
        if not display_only:
            layer.observe(ts.nanoseconds/1e9, (x[keep], y[keep]))
        # Retain only the latest projected sweep for the Dashboard.
        points = np.column_stack((x[keep], y[keep], r[valid][keep]))
        hits.publish(String(data=json.dumps(points.round(4).tolist())))

    def clear(request, response):
        layer.frames.clear()
        response.success, response.message = True, "已清空临时观测，后续回波会重新标记"
        return response

    def render():
        if recorded is not None:
            return recorded
        return costs(grid, origin, (p for _, p in layer.frames), args.radius)

    def checkpoint(request, response):
        target = folder.with_name(f"{folder.name}-saved-{time.time_ns()}")
        try:
            response.success = grid is not None and save_result(target, grid, origin, render(), args.radius)
            response.message = str(target.resolve()) if response.success else "尚无有效地图"
        except OSError as exc:
            response.success, response.message = False, str(exc)
        return response

    def publish():
        if grid is None:
            return
        data = render()
        pub.publish(message(data))
        labels.publish(String(data=json.dumps(places(folder), ensure_ascii=False)))

    if args.action == "replay":
        grid, origin = read_map(folder)
        if args.recorded:
            with np.load(folder / "map.npz", allow_pickle=False) as archive:
                if "cost" not in archive:
                    raise ValueError("旧快照没有代价层，请去掉 --recorded")
                recorded = archive["cost"]
    else:
        full = node.create_publisher(OccupancyGrid, "/map", qos)
        area = node.create_publisher(OccupancyGrid, "/survey/map", qos)
        hits = node.create_publisher(String, "/survey/hits", qos_profile_sensor_data)
        node.create_service(Trigger, "/rover/save_survey", checkpoint)
        if folder.exists():
            raise FileExistsError(f"已有地图目录，请指定新目录 {folder}")
        # An empty display grid clears cached and pinned browser frames immediately.
        # Never put this placeholder on /survey/map (motion guard input).
        pub.publish(message(np.full((SIZE,SIZE), -1, dtype=np.int8), (0.,0.,0.,RES)))
        labels.publish(String(data="[]"))
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        node.create_subscription(OccupancyGrid, slam_topic, base, qos)
        node.create_subscription(LaserScan, "/mapping_scan", scan, qos_profile_sensor_data)
        node.create_subscription(LaserScan, "/survey/partial_scan",
                                 lambda m: scan(m, display_only=True), qos_profile_sensor_data)
        node.create_service(Trigger, "/rover/clear_dynamic", clear)
    node.create_timer(.5, publish)
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            if args.action == "record":
                if grid is None:
                    print("未收到有效底图，跳过空图保存。", flush=True)
                else:
                    save_result(folder, grid, origin, render(), args.radius)
                    print("已写入 map.npz、map.pgm 和 map.yaml", flush=True)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    for action in ("record", "replay", "mark", "resolve"):
        p = sub.add_parser(action)
        p.add_argument("folder", type=Path)
        if action == "replay":
            p.add_argument("--recorded", action="store_true", help="原样回放含临时障碍的代价图")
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
