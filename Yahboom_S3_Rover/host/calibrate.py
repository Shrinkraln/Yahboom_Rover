#!/usr/bin/env python3
"""麦克纳姆底盘手测校准。只订阅，不创建电机发布者。"""
import argparse
import json
import math
import os
import re
import statistics
import struct
import sys
import threading
import time
from collections import deque
from pathlib import Path

from control import REASONS

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "calibration_local"
ACTIONS = {"x+": "前进", "x-": "后退", "y+": "左移", "y-": "右移",
           "w+": "左转", "w-": "右转"}
AXES = "xyw"
LIMITS = {"odom": .35, "scan": .45, "status": .45}
TARGET_MM = 200
NEAR_M = .2
# KEEP_LAST is for short transport bursts. These histories only hold summaries.
DEPTH = {"odom": 8, "scan": 5, "status": 6}
CAPACITY = {"odom": 3600, "scan": 1800, "status": 1800}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def pose(msg):
    p = msg.pose.pose
    q = p.orientation
    if (msg.header.frame_id != "odom" or msg.child_frame_id != "base_footprint"
            or not all(map(math.isfinite, (p.position.x, p.position.y, q.z, q.w)))
            or abs(math.hypot(q.z, q.w) - 1) > .01):
        raise ValueError("里程计坐标系或姿态无效")
    return p.position.x, p.position.y, 2 * math.atan2(q.z, q.w)


def delta(start, end, mid=False):
    dx, dy = end[0] - start[0], end[1] - start[1]
    dw = wrap(end[2] - start[2])
    a = start[2] + (dw / 2 if mid else 0)
    c, s = math.cos(a), math.sin(a)
    return c*dx + s*dy, -s*dx + c*dy, dw


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def scan_stats(msg):
    valid = [(i, r) for i, r in enumerate(msg.ranges) if .05 <= r <= 12]
    complete = (msg.header.frame_id == "laser_frame" and len(msg.ranges) in (361, 721)
                and len(valid) >= 90 and len({(i % (len(msg.ranges)-1))*12//(len(msg.ranges)-1) for i, _ in valid}) == 12
                and .06 <= msg.scan_time <= .32)
    return complete, min((r for _, r in valid), default=math.inf)


def wheel_counts(first, last, wheel, turns=5):
    if len(first) != 4 or len(last) != 4 or wheel not in range(4) or turns <= 0:
        raise ValueError("请按 M1～M4 顺序输入四个计数")
    change = [b-a for a,b in zip(first, last)]
    if change[wheel] <= 0 or any(abs(x) > 5 for i,x in enumerate(change) if i != wheel):
        raise ValueError(f"M{wheel+1} 方向或对应关系异常，增量 {change}")
    return change[wheel] / turns


def wheels():
    print("架空车轮、断开电机驱动电源。保持主控上电，读串口 counts= 后的四个数。")
    def read(prompt):
        return [int(v) for v in input(prompt).replace(",", " ").split()]
    first = read("静止计数 > ")
    values = []
    for i, name in enumerate(("左前", "左后", "右前", "右后")):
        last = read(f"只将 M{i+1} {name} 按车体前进方向转 5 圈，等新计数 > ")
        values.append(wheel_counts(first, last, i))
        first = last
        print(f"M{i+1} 每圈 {values[-1]:.1f} 计数")
    print(f"四轮中位数 {statistics.median(values):.1f}，预设 1040。仅记录，地面对比期间请保持固件参数一致。")


def evaluate(action, odom, actual):
    """Both triples in start frame, mm / mm / deg. Never use command duration as truth."""
    idx = AXES.index(action[0])
    sign = 1 if action[1] == "+" else -1
    if not all(math.isfinite(x) for x in (*odom, *actual)):
        raise ValueError("测量必须为有限数")
    wheel, ground = sign * odom[idx], sign * actual[idx]
    if idx == 2:
        if min(wheel, ground) < 20:
            raise ValueError("方向不符或转角不足 20°")
    elif wheel < .90 * TARGET_MM or ground < .60 * TARGET_MM:
        raise ValueError("方向不符或距离不足。目标 200 mm，轮算至少 180 mm，实测至少 120 mm")
    for x, y, yaw in (odom, actual):
        if idx == 2:
            if abs(yaw) > 120 or math.hypot(x, y) > 40:
                raise ValueError("旋转超过 120° 或中心漂移超过 40 mm")
        elif abs(yaw) > 5 or abs((x, y)[1-idx]) > .1 * abs((x, y)[idx]):
            raise ValueError("转向漂移超过 5° 或串轴超过 10%，先查轮向、压轮和地面")
    return actual[idx] / odom[idx]


def direction_issues(key, values):
    issues = []
    if len(values) < 3:
        issues.append(f"{key} 缺 {3-len(values)} 次")
    if values:
        center = statistics.median(values)
        if max(values) - min(values) > .1 * center:
            issues.append(key + " 极差超过中位数的 10%")
        if not .6 <= center <= 1.4:
            issues.append(key + " 比例异常，先复核机械参数")
    return issues


def summarize(rows):
    groups = {a: [] for a in ACTIONS}
    for row in rows:
        a = row["action"]
        if a not in groups:
            raise ValueError("样本方向无效")
        groups[a].append(evaluate(a, row["odom"], row["actual"]))
    scales, issues = [], []
    for key, values in groups.items():
        issues.extend(direction_issues(key, values))
    for axis in AXES:
        pair = [statistics.median(groups[k]) for k in (axis+"+", axis+"-") if groups[k]]
        scales.append(statistics.mean(pair) if pair else None)
        if len(pair) == 2 and abs(pair[0] - pair[1]) > .1 * scales[-1]:
            issues.append(axis + " 正反向差异超过 10%")
    return groups, scales, issues


def read_runs(folder, name="runs.jsonl"):
    path = folder / name
    return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []


def record_trial(folder, key, observed, actual):
    row = dict(time=time.time(), action=key, odom=observed, actual=actual)
    try:
        row["ratio"] = evaluate(key, observed, actual)
    except ValueError as exc:
        # Retain measured outliers separately. Never feed them to map_tf.
        if all(math.isfinite(v) for v in (*observed, *actual)):
            row["reason"] = str(exc)
            with (folder / "rejected.jsonl").open("a", encoding="utf8") as f:
                f.write(json.dumps(row, ensure_ascii=False)+"\n")
        raise
    with (folder / "runs.jsonl").open("a", encoding="utf8") as f:
        f.write(json.dumps(row)+"\n")
    return row["ratio"]


def drift_summary(key, rows):
    actual = [r["actual"] for r in rows if r["action"] == key]
    if key[0] == "w":
        shifts = [math.hypot(x,y) for x,y,_ in actual]
        return f"中心漂移中位/最大 {statistics.median(shifts):.1f}/{max(shifts):.1f} mm"
    axis = 1 if key[0] == "x" else 0
    label = "左偏" if axis else "前偏"
    cross = [p[axis] for p in actual]
    yaw = [p[2] for p in actual]
    return (f"{label}中位 {statistics.median(cross):+.1f} mm "
            f"左转中位 {statistics.median(yaw):+.1f}° "
            f"最大绝对偏移 {max(map(abs,cross)):.1f} mm / {max(map(abs,yaw)):.1f}°")


def compare(reference, target):
    # Compare the same direction only. Do not create or update a TF profile.
    base, other = [summarize(read_runs(p))[0] for p in (reference, target)]
    print(f"基准 {reference.name} → 待测 {target.name}。同方向实测/里程计的中位数，负变化表示同等轮算行程下实测更小。")
    compared = False
    for key, label in ACTIONS.items():
        a, b = base[key], other[key]
        if not a and not b:
            continue
        reasons = [f"{p.name} {issue}" for p, v in ((reference,a),(target,b))
                   for issue in direction_issues(key,v)]
        if reasons:
            print(label, "暂不比较，" + "，".join(reasons))
            continue
        x, y = statistics.median(a), statistics.median(b)
        print(f"{label} {x:.4f} → {y:.4f} 相对变化 {(y/x-1)*100:+.1f}% "
              f"有效样本 {len(a)}/{len(b)}")
        compared = True
    for p in (reference, target):
        print(p.name, "未纳入的实测记录", len(read_runs(p, "rejected.jsonl")), "次")
    if not compared:
        print("没有可比较的方向。请核对地面标签，每个待比方向在两组中各测至少 3 次。")
    return compared


def report(folder, *, progress=False):
    rows = read_runs(folder)
    rejected = read_runs(folder, "rejected.jsonl")
    groups, scales, issues = summarize(rows)
    if progress and issues:
        print("采样进度（每方向至少 3 次）", "  ".join(f"{k} {len(v)}/3" for k,v in groups.items()))
        if any(len(v) > 0 for v in groups.values()):
            for issue in issues:
                if " 缺 " not in issue:
                    print("需复核", issue)
        return False
    print(f"地面 {folder.name}，已采纳 {len(rows)} 次，另存未采纳实测 {len(rejected)} 次")
    for key, values in groups.items():
        extra = ""
        if values:
            r = statistics.median(values)
            extra = (f" 实测/里程计={r:.4f} 等效损失={(1-r)*100:+.1f}% "
                     f"比例极差={max(values)-min(values):.4f} " + drift_summary(key, rows))
        print(key, ACTIONS[key], len(values), "次", extra)
    profile = folder / "scales.json"
    if issues:
        print("暂不输出修正系数，" + "，".join(issues))
        return False
    payload = dict(floor=folder.name, scale=dict(zip(AXES, scales)), samples=len(rows))
    tmp = profile.with_suffix(".tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2)+"\n")
    tmp.replace(profile)
    print("已生成", profile, payload["scale"])
    return True


class History(deque):
    """Remember the last eviction so a truncated trial can never pass as complete."""
    def __init__(self, capacity):
        super().__init__(maxlen=capacity)
        self.evicted = -math.inf
        self.error = ""

    def append(self, record):
        if len(self) == self.maxlen:
            self.evicted = self[0][0]
        super().append(record)


def check_scan_cdr(raw):
    """Check both float32 sequences in a Humble plain CDR LaserScan before decoding."""
    if len(raw) < 16 or raw[:2] not in (b"\x00\x00", b"\x00\x01"):
        raise ValueError(f"CDR 头不完整或格式不支持，收到 {len(raw)} B")
    u32 = struct.Struct("<I" if raw[1] else ">I")
    # Encapsulation, stamp, aligned frame_id (length includes NUL), seven floats.
    size = u32.unpack_from(raw, 12)[0]
    if size != len(b"laser_frame\0") or raw[16:16+size] != b"laser_frame\0":
        raise ValueError("CDR frame_id 长度或名称异常")
    pos = 16 + ((size+3) & ~3) + 7*4
    count = 0
    for name in ("ranges", "intensities"):
        allowed = (361, 721) if name == "ranges" else (0, count)
        if pos+4 > len(raw):
            raise ValueError(f"CDR 缺 {name} 长度，收到 {len(raw)} B")
        count = u32.unpack_from(raw, pos)[0]
        pos += 4
        if count not in allowed or count*4 > len(raw)-pos:
            raise ValueError(f"CDR {name} 声明 {count} 个 float，剩余 {len(raw)-pos} B")
        pos += count*4
    if len(raw) != pos:
        raise ValueError(f"CDR 帧尾多出 {len(raw)-pos} B")


class Monitor:
    def __init__(self, node):
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import UInt32
        from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy
        from rclpy.serialization import deserialize_message
        self.node = node
        self.lock = threading.Lock()
        self.data = {k: History(CAPACITY[k]) for k in LIMITS}
        self.topics = {"odom": "/odom", "scan": "/scan", "status": "/car/status"}
        for key, cls, read in (("odom", Odometry, pose), ("scan", LaserScan, scan_stats),
                               ("status", UInt32, lambda m: int(m.data))):
            def callback(msg, k=key, fn=read):
                arrived = time.monotonic()
                clock = node.get_clock().now().nanoseconds * 1e-9
                timestamp = age = None
                error = ""
                try:
                    if k == "scan":
                        check_scan_cdr(msg)
                        msg = deserialize_message(msg, LaserScan)
                    if k != "status":
                        timestamp = stamp(msg)
                        age = clock - timestamp
                    value = fn(msg)
                    if k == "scan":
                        value = (*value, msg.scan_time)
                except (ValueError, RuntimeError, OverflowError, struct.error) as exc:
                    value = None
                    error = str(exc)[:180]
                with self.lock:
                    if error:
                        self.data[k].error = error
                    self.data[k].append((arrived, timestamp, value, age))
            qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=DEPTH[key],
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
            node.create_subscription(cls, self.topics[key], callback, qos, raw=(key=="scan"))

    def begin(self):
        # Discard pre-trial history only after the previous window was checked.
        with self.lock:
            self.data = {k: History(CAPACITY[k]) for k in LIMITS}
            return time.monotonic()

    def snapshot(self, start, verbose=False):
        with self.lock:
            now = time.monotonic()
            clock = self.node.get_clock().now().nanoseconds * 1e-9
            data = {k: [r for r in v if r[0] >= start] for k, v in self.data.items()}
            issues = [f"{self.topics[k]} 本轮缓存已覆盖，请缩短单次采样并重测"
                      for k,v in self.data.items() if getattr(v, "evicted", -math.inf) >= start]
            errors = {k: getattr(v, "error", "") for k,v in self.data.items()}
        for k, events in data.items():
            topic = self.topics[k]
            count = self.node.count_publishers(topic)
            times = [start] + [e[0] for e in events] + [now]
            gap = max(b-a for a, b in zip(times, times[1:]))
            if verbose:
                hz = len(events)/max(now-start, 1e-6)
                print(f"{topic} publishers={count} frames={len(events)} "
                      f"{hz:.1f} Hz 最大间隔 {gap:.3f} s")
                try:
                    endpoints = self.node.get_publishers_info_by_topic(topic)
                except (NotImplementedError, RuntimeError) as exc:
                    print("  无法读取端点明细", exc)
                else:
                    if len(endpoints) != count:
                        issues.append(f"{topic} 查询期间发布端点数变化 {count}→{len(endpoints)}")
                    for ep in endpoints:
                        name = ep.node_namespace.rstrip("/") + "/" + ep.node_name
                        print(f"  {name} {ep.topic_type} gid={bytes(ep.endpoint_gid).hex()}")
            if count != 1:
                hint = "检查 Agent、域或断线重连" if count == 0 else "排查重复节点或残留会话"
                issues.append(f"{topic} 发布者={count}，要求 1，{hint}")
            invalid = sum(e[2] is None for e in events)
            if invalid:
                issues.append(f"{topic} 无效数据 {invalid} 帧，{errors[k]}")
            if len(events) < 2:
                issues.append(f"{topic} 仅收到 {len(events)} 帧，检查数据流")
                continue
            if gap > LIMITS[k]:
                issues.append(f"{topic} 接收中断 {gap:.3f}s，限值 {LIMITS[k]:.2f}s")
            if k == "scan":
                scans = [e[2] for e in events if e[2] is not None]
                bad = sum(not v[0] for v in scans)
                nearest = min((v[1] for v in scans), default=math.inf)
                if nearest <= NEAR_M + 1e-6:
                    issues.append(f"/scan 近障 {nearest:.4f} m ≤ 0.200 m，本轮不采纳")
                if bad:
                    issues.append(f"{topic} 雷达覆盖、格式或周期异常 {bad} 帧")
                if verbose and scans:
                    print(f"  单圈周期中位数 {statistics.median(v[2] for v in scans):.3f} s，"
                          f"异常 {bad} 帧")
            if k != "status" and not invalid:
                ts = [e[1] for e in events]
                steps = [b-a for a, b in zip(ts, ts[1:])]
                if min(steps) < 0:
                    issues.append(f"{topic} 时间戳回退 {-min(steps):.3f}s")
                if max(steps) > LIMITS[k]:
                    issues.append(f"{topic} 相邻帧时间戳前跳 {max(steps):.3f}s")
                age = clock - ts[-1]
                if verbose:
                    ages = [e[3] for e in events]
                    print(f"  最大时间戳间隔 {max(steps):.3f} s，"
                          f"接收时帧龄 中位数 {statistics.median(ages):.3f} s 最大 {max(ages):.3f} s，"
                          f"末帧接收时 {ages[-1]:.3f} s，之后等待 {now-events[-1][0]:.3f} s")
                if not -.1 <= age <= .6:
                    issues.append(f"{topic} 结束时末帧帧龄 {age:.3f}s 超出 [-0.1, 0.6]s")
        if issues:
            raise ValueError("；".join(issues))
        statuses = [e[2] for e in data["status"]]
        for code in statuses:
            reason = code & 255
            if not code & 512 or reason not in (0, 6):
                name = REASONS[reason] if reason < len(REASONS) else str(reason)
                raise ValueError("非四轮或保护触发 " + name)
        odom = [e[2] for e in data["odom"]]
        if verbose:
            print(f"最近回波 {min(e[2][1] for e in data['scan']):.3f} m，静止漂移",
                  units(delta(odom[0], odom[-1])), "mm / mm / °")
        tail = [p for t, _, p, _ in data["odom"] if t >= now - .5]
        if (len(tail) < 3 or any(c & 256 for t, _, c, _ in data["status"] if t >= now-.5)
                or any(math.dist(p[:2], odom[-1][:2]) > .002 or
                       abs(wrap(p[2]-odom[-1][2])) > .01 for p in tail)):
            raise ValueError("车还未停稳，静止一秒后再采样")
        return odom, any(c & 256 for c in statuses)


def units(p):
    return [round(v, 3) for v in (1000*p[0], 1000*p[1], math.degrees(p[2]))]


def measure(monitor, folder):
    folder.mkdir(parents=True, exist_ok=True)
    print("仅记录，按 x+ 前进、x- 后退、y+ 左移、y- 右移、w+ 左转、w- 右转。")
    report(folder, progress=True)
    while True:
        key = input("标好车体中心和朝向，静止后输入方向，q 退出 > ").strip()
        if key == "q":
            return
        if key not in ACTIONS:
            continue
        try:
            _, active = monitor.snapshot(time.monotonic()-1)
            if active:
                raise ValueError("起点尚未静止")
            start = monitor.begin()
            target = "45～90°" if key[0]=="w" else f"约 {TARGET_MM} mm（0.20 m）"
            input(f"等待一秒，用看板逐步{ACTIONS[key]}，目标{target}。停稳一秒，回车结束记录 > ")
            odom, active = monitor.snapshot(start)
            if not active:
                raise ValueError("未观测到电机输出")
            total = sum(abs(wrap(b[2]-a[2])) for a, b in zip(odom, odom[1:]))
            if total > math.radians(145):
                raise ValueError("累计转动过大，请缩短行程")
            observed = units(delta(odom[0], odom[-1]))
            print("里程计", observed)
            actual = list(map(float, input("实测 前移mm 左移mm 左转度，反向写负数，空格分隔 > ").split()))
            if len(actual) != 3:
                raise ValueError("需要三个数")
            ratio = record_trial(folder, key, observed, actual)
            print(f"本次等效损失 {(1-ratio)*100:+.1f}%")
            report(folder, progress=True)
        except ValueError as e:
            print("未采纳，", e)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("mode", choices=("wheels", "check", "measure", "report", "compare", "probe"))
    ap.add_argument("floor", nargs="?", help="本轮地面和配置标签，例如 tile01")
    ap.add_argument("target", nargs="?", help="compare 的第二个地面标签")
    args = ap.parse_args()
    if args.mode == "compare":
        if not all(re.fullmatch(r"[\w-]{1,48}", v or "") for v in (args.floor, args.target)):
            ap.error("示例：compare tile01 carpet01，请使用两个合法的地面标签")
        if args.floor == args.target:
            ap.error("请选择两个不同的地面标签")
        return 0 if compare(DATA / args.floor, DATA / args.target) else 1
    if args.target is not None:
        ap.error("只有 compare 需要第二个地面标签")
    if args.mode == "wheels":
        try:
            wheels()
            return 0
        except (ValueError, EOFError, KeyboardInterrupt) as e:
            print("未完成", e)
            return 1
    if args.mode not in ("check", "probe") and not re.fullmatch(r"[\w-]{1,48}", args.floor or ""):
        ap.error("请给出地面标签，只用字母、数字、汉字、下划线或连字符")
    folder = DATA / (args.floor or "default")
    if args.mode == "report":
        return 0 if report(folder) else 1
    os.environ.setdefault("ROS_DOMAIN_ID", "20")
    # Keep wheels/report usable without ROS. Humble imports NumPy lazily in create_node.
    node = None
    initialized = False
    try:
        import numpy
        import rclpy
        rclpy.init(args=[])
        initialized = True
        node = rclpy.create_node("rover_measure")
        if args.mode != "probe":
            monitor = Monitor(node)
    except ImportError as exc:
        if node is not None:
            node.destroy_node()
        if initialized and rclpy.ok():
            rclpy.shutdown()
        print(f"校准环境加载失败，当前解释器 {sys.executable}，{exc}", file=sys.stderr)
        if exc.name == "numpy" or (exc.name or "").startswith("numpy."):
            print("先尝试使用系统 Python。若系统 Python 也缺少 NumPy，执行 sudo apt install python3-numpy。",
                  file=sys.stderr)
        print("在新的 Ubuntu 终端进入本工程，执行以下命令。", file=sys.stderr)
        print("source /opt/ros/humble/setup.bash\n"
              "export ROS_DOMAIN_ID=20\n"
              "/usr/bin/python3 -s host/calibrate.py check", file=sys.stderr)
        return 2
    print(f"Python {sys.executable}，NumPy {numpy.__version__}，ROS 域 {os.environ['ROS_DOMAIN_ID']}")
    worker = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    worker.start()
    try:
        if args.mode == "probe":
            print("不订阅小车话题，观察 10 秒。若仍有 sequence 警告，先排查同域节点和 ROS 版本。",flush=True)
            time.sleep(10)
            print("发现的节点", sorted(node.get_node_names()))
            return 0
        print("只读检查。请让车静止 10 秒，勿发运动指令。")
        time.sleep(1.5)
        start = monitor.begin()
        time.sleep(10)
        points, active = monitor.snapshot(start, True)
        if active or any(math.dist(p[:2],points[0][:2]) > .003 or
                         abs(wrap(p[2]-points[0][2])) > .02 for p in points):
            raise ValueError("检测到运动或编码器漂移")
        print("静态检查通过。仍需实测车体外廓、制动距离和雷达朝向。")
        if args.mode == "measure":
            measure(monitor, folder)
    except ValueError as exc:
        print("检查未通过，", exc)
        return 1
    except (KeyboardInterrupt, EOFError):
        return 130
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        worker.join(2)
        node.destroy_node()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
