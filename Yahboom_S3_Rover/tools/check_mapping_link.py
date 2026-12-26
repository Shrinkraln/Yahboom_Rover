#!/usr/bin/env python3
"""Read-only: compare stream gaps in one common observation window."""
import argparse
from collections import Counter
import struct
import math
import os
import time


def scan_layout(data, fields=None):
    """Inspect the CDR1 LaserScan envelope, never allocate from wire lengths."""
    if len(data) < 4:
        return "short_header", None
    endian = {b"\x00\x00": ">", b"\x00\x01": "<"}.get(data[:2])
    if not endian:
        return "unsupported_cdr", None
    if len(data) < 16:
        return "short_header", None
    sec, ns, size = struct.unpack_from(endian + "iII", data, 4)
    if ns >= 10**9 or not 1 <= size <= len(data)-16 or data[15+size] != 0:
        return "invalid_header", None
    stamp = sec*10**9 + ns
    # frame_id (including NUL), 4-byte alignment, then 7 float32 scalars.
    offset = ((16+size+3) & ~3) + 7*4
    lengths = []
    for name in ("ranges", "intensities"):
        if len(data)-offset < 4:
            return "missing_" + name + "_length", stamp
        count, = struct.unpack_from(endian + "I", data, offset)
        offset += 4
        if fields is not None:
            fields.append(f"{name}={count} @byte{offset-4} remaining={len(data)-offset}B")
        if count > (len(data)-offset)//4:
            return "short_" + name, stamp
        lengths.append(count)
        offset += count*4
    if len(data)-offset > 3:
        return "trailing_bytes", stamp
    if data[16:15+size] != b"laser_frame" or lengths != [361, 0]:
        return "other_layout", stamp
    return "expected", stamp


class Detail:
    def __init__(self):
        self.stamps = {name: set() for name in ("/odom", "/imu", "/scan", "raw_scan")}
        self.layouts = Counter()
        self.sizes = Counter()
        self.examples = []
        self.bad_stamps = set()

    def raw(self, data, elapsed):
        fields = []
        layout, stamp = scan_layout(data, fields)
        self.layouts[layout] += 1
        self.sizes[len(data)] += 1
        if stamp is not None:
            self.stamps["raw_scan"].add(stamp)
        if layout in ("short_ranges", "short_intensities"):
            self.bad_stamps.add(stamp)
        if layout != "expected" and len(self.examples) < 5:
            self.examples.append(f"+{elapsed:.3f}s {layout} {len(data)}B stamp_ns={stamp} "
                                 + " ".join(fields))

    def pairs(self, a, b):
        left, right = self.stamps[a], self.stamps[b]
        return len(left & right), len(left-right), len(right-left)

    def report(self):
        print("=== 同时间戳配对（唯一时间戳，未配对不等于网络丢包）===")
        for a, b in (("/odom", "/imu"), ("raw_scan", "/scan")):
            both, only_a, only_b = self.pairs(a, b)
            print(f"{a} 与 {b} 配对 {both}，仅 {a} {only_a}，仅 {b} {only_b}")
        print("原始 /scan CDR 布局", dict(self.layouts), "常见长度(B, 帧数)", self.sizes.most_common(5))
        print("数组长度越界的唯一时间戳", len(self.bad_stamps),
              "其中普通 /scan 未收到", len(self.bad_stamps - self.stamps["/scan"]))
        for example in self.examples:
            print(example)


class Stats:
    def __init__(self, start, limit):
        self.last = start
        self.stamp = None
        self.limit = limit
        self.count = self.late = self.early = self.backwards = 0
        self.max_gap = self.max_step = 0.
        self.max_age = -math.inf

    def record(self, at, stamp=None, now=None):
        self.max_gap = max(self.max_gap, at-self.last)
        self.last = at
        self.count += 1
        if stamp is None:
            return
        age = now-stamp
        self.max_age = max(self.max_age, age)
        self.late += age > self.limit
        self.early += age < -.10
        if self.stamp is not None:
            step = stamp-self.stamp
            self.max_step = max(self.max_step, step)
            self.backwards += step <= 0
        self.stamp = stamp

    def summary(self, end, seconds):
        gap = max(self.max_gap, end-self.last)
        text = f"{self.count} 帧，{self.count/seconds:.1f} Hz，最长接收空档 {gap:.3f}s"
        if self.stamp is not None:
            text += (f"，最大源间隔 {self.max_step:.3f}s，最大帧龄 {self.max_age:.3f}s"
                     f"，过期 {self.late}，超前 {self.early}，重复/乱序 {self.backwards}")
        return text


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--detail", action="store_true",
                        help="按源时间戳配对，另订阅原始 /scan 检查 CDR1 长度")
    args = parser.parse_args()
    if args.detail and args.seconds > 600:
        parser.error("详细配对最多采集 600 秒")
    if args.seconds < 1:
        parser.error("--seconds 应为正整数")
    os.environ.setdefault("ROS_DOMAIN_ID", "20")
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan, Imu
    from std_msgs.msg import UInt32

    rclpy.init(args=[])
    node = rclpy.create_node("mapping_link_check", enable_rosout=False)
    # Ignore DDS discovery in the first two seconds. Include silence at either end.
    start = time.monotonic()+2.
    stats = {}
    detail = Detail() if args.detail else None
    for topic, cls, limit in (("/odom", Odometry, .5), ("/scan", LaserScan, .55),
                              ("/imu", Imu, .5), ("/car/status", UInt32, None)):
        stats[topic] = Stats(start, limit)

        def receive(msg, name=topic):
            at = time.monotonic()
            if at < start:
                return
            stat = stats[name]
            gap = at-stat.last
            if gap > .5:
                print(f"+{at-start:.2f}s {name} 接收中断 {gap:.3f}s 后恢复", flush=True)
            if stat.limit is None:
                stat.record(at)
            else:
                ts = msg.header.stamp
                if detail:
                    detail.stamps[name].add(ts.sec*10**9 + ts.nanosec)
                stat.record(at, ts.sec + ts.nanosec*1e-9, node.get_clock().now().nanoseconds*1e-9)

        node.create_subscription(cls, topic, receive, qos_profile_sensor_data)

    if detail:
        def raw_scan(data):
            t = time.monotonic()-start
            if t >= 0:
                detail.raw(data, t)

        node.create_subscription(LaserScan, "/scan", raw_scan, qos_profile_sensor_data, raw=True)

    print(f"只读检查，等待发现 2s 后采集 {args.seconds}s，无需发运动指令", flush=True)
    try:
        while rclpy.ok() and time.monotonic() < start+args.seconds:
            rclpy.spin_once(node, timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        end = time.monotonic()
        if end > start:
            for topic, stat in stats.items():
                print(topic, stat.summary(end, end-start))
            if detail:
                detail.report()
                if rclpy.ok():
                    for topic in stats:
                        pubs = node.get_publishers_info_by_topic(topic)
                        print(topic, "结束时发布者", len(pubs),
                              [(p.node_name, p.topic_type, p.qos_profile.reliability.name) for p in pubs])
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
