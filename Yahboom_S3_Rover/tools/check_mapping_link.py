#!/usr/bin/env python3
"""Read-only: compare stream gaps in one common observation window."""
import argparse
import math
import os
import time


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
    args = parser.parse_args()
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
                stat.record(at, ts.sec + ts.nanosec*1e-9, node.get_clock().now().nanoseconds*1e-9)

        node.create_subscription(cls, topic, receive, qos_profile_sensor_data)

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
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
