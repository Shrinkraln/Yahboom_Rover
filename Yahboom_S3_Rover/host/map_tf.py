#!/usr/bin/env python3
"""使用测得的底盘系数和雷达安装位姿发布 TF。保持 MCU 话题原样。"""
import argparse
import json
import math
import os
import time
from pathlib import Path

from calibrate import check_scan_cdr, delta, pose, stamp, summarize, wrap
from arena import anchor, add_scan_direction, reverse_x3


def load_scales(profile):
    path = Path(profile)
    data = json.loads(path.read_text())
    runs = [json.loads(line) for line in path.with_name("runs.jsonl").read_text().splitlines()]
    _, values, issues = summarize(runs)
    if (issues or data["samples"] != len(runs)
            or any(data["scale"][k] != v for k, v in zip("xyw", values))):
        raise ValueError("校准数据不完整或已更新，重新执行 calibrate.py report")
    return values


def integrate(current, previous, raw, scales):
    x, y, w = current
    dx, dy, dw = (v*s for v, s in zip(delta(previous, raw, mid=True), scales))
    a = w + dw/2
    return (x + dx*math.cos(a) - dy*math.sin(a),
            y + dx*math.sin(a) + dy*math.cos(a), wrap(w + dw))


class OdomStream:
    """Reject late samples before integration. Never invent travel across a gap."""

    def __init__(self, scales):
        self.scales = scales
        self.current = (0., 0., 0.)
        self.last = self.ts = self.received = None
        self.segment_start = None
        self.stable = 0
        self.pause_from = None
        self.manual = False
        self.fault = None
        self.dropped = 0
        self.note = "等待 /odom"

    def ready(self, now, received):
        return (self.ts is not None and self.fault is None
                and self.pause_from is None and not self.manual
                and -.10 <= now-self.ts <= .5 and received-self.received <= .5)

    def scan_ok(self, ts, now, received):
        return (self.ready(now, received) and ts >= self.segment_start
                and -.10 <= now-ts <= .55)

    def reject(self, reason):
        self.dropped += 1
        self.note = reason
        if self.pause_from is not None:
            self.stable = 0

    def push(self, raw, ts, now, received):
        if self.fault:
            return None
        age = now-ts
        if not -.10 <= age <= .5:
            self.reject(f"丢弃 /odom，帧龄 {age:.3f}s，检查 Agent 对时与传输积压")
            return None
        if self.last is None:
            self.segment_start = ts
        else:
            dt = ts-self.ts
            elapsed = received-self.received
            if dt < -.5:
                self.fault = "里程计时间大幅回退。请停车，Ctrl+C 保存并重新建图"
                return None
            if dt <= 0:
                self.reject(f"丢弃重复或乱序 /odom，时间戳差 {dt:.3f}s")
                return None
            gap = max(dt, elapsed)
            distance = math.dist(raw[:2], self.last[:2])
            turn = abs(wrap(raw[2]-self.last[2]))
            if gap > .5 or self.pause_from is not None:
                if self.pause_from is None:
                    self.pause_from = self.received
                if gap > 2. or received-self.pause_from > 2.:
                    self.manual = True
                # No bridging unknown motion, even if the apparent speed is small.
                if distance > 1e-6 or turn > 1e-6:
                    self.fault = "里程计中断期间位姿改变，无法确认路径。请停车，Ctrl+C 保存并重新建图"
                    return None
                if gap > .5:
                    self.stable = int(age <= .15)
                    self.note = f"/odom 中断，源间隔 {dt:.3f}s，接收间隔 {elapsed:.3f}s，等待静止确认"
                elif age <= .15 and dt <= .2 and elapsed <= .2:
                    self.stable = min(3, self.stable+1)
                else:
                    self.stable = int(age <= .15)
                if self.stable >= 3:
                    if self.manual:
                        self.note = "长时间中断，核对实车未移动后调用 /rover/resume_mapping"
                    else:
                        self.stable = 0
                        self.pause_from = None
                        self.segment_start = ts
                        self.note = "连续静止帧已确认，恢复建图"
            elif distance > .01 + .5*dt or turn > .04 + 1.5*dt:
                self.fault = "里程计复位或跳变。请停车，Ctrl+C 保存并重新建图"
                return None
            else:
                self.current = integrate(self.current, self.last, raw, self.scales)
        if self.pause_from is None:
            self.last = raw
        self.ts, self.received = ts, received
        return self.current if self.ready(now, received) else None

    def resume(self, now, received):
        if self.fault:
            return False, self.fault
        if not self.manual or self.stable < 3:
            return False, "不在可确认状态，请等待连续静止帧"
        if not -.10 <= now-self.ts <= .15 or received-self.received > .2:
            return False, "里程计不够新，继续暂停"
        # Only the next valid, unchanged odometry sample can reopen the stream.
        self.manual = False
        self.pause_from = received
        self.note = "已确认，等待下一帧静止里程计"
        return True, self.note


class CheckedScan:
    """Reject malformed rover frames before passing sequence lengths to ROS."""

    def __init__(self, decode, message_type, on_scan, warn):
        self.decode = decode
        self.message_type = message_type
        self.on_scan = on_scan
        self.warn = warn
        self.dropped = 0

    def __call__(self, data):
        try:
            check_scan_cdr(data)
            msg = self.decode(data, self.message_type)
        except (ValueError, RuntimeError, OverflowError) as exc:
            self.dropped += 1
            self.warn("scan_cdr", f"丢弃 /scan 坏帧，累计 {self.dropped}，{len(data)} B，{exc}")
            return
        # Application / publication errors must not be disguised as wire errors.
        self.on_scan(msg)


def orient_scan(msg, reverse=True):
    if reverse_x3(msg, reverse):
        msg.ranges = msg.ranges[::-1]
        if len(msg.intensities):
            msg.intensities = msg.intensities[::-1]


def usable_for_mapping(msg):
    # A sector with no returns stays unknown. Motion still requires scan_stats()
    # and the independent MCU interlock, including all twelve sectors.
    return (msg.header.frame_id == "laser_frame" and len(msg.ranges) == 361
            and .06 <= msg.scan_time <= .32 and .017 < msg.angle_increment < .018
            and sum(.05 <= r <= 12 for r in msg.ranges) >= 90)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("profile", help="calibration_local/地面标签/scales.json")
    ap.add_argument("--laser", type=float, nargs=4, required=True, metavar=("X_MM", "Y_MM", "Z_MM", "YAW_DEG"))
    add_scan_direction(ap)
    args = ap.parse_args()
    if not all(map(math.isfinite, args.laser)):
        ap.error("雷达参数无效")
    scales = (1., 1., 1.) if args.profile == "preview" else load_scales(args.profile)
    os.environ.setdefault("ROS_DOMAIN_ID", "20")
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from rclpy.serialization import deserialize_message
    from std_srvs.srv import Trigger
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped
    from tf2_ros import (Buffer, TransformListener, TransformBroadcaster,
                         StaticTransformBroadcaster, TransformException)
    rclpy.init(args=[])
    node = rclpy.create_node("rover_mapping_tf")
    dynamic = TransformBroadcaster(node)
    static = StaticTransformBroadcaster(node)
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    scans = node.create_publisher(LaserScan, "/mapping_scan", qos_profile_sensor_data)
    partial = node.create_publisher(LaserScan, "/survey/partial_scan", qos_profile_sensor_data)
    local = node.create_publisher(PoseWithCovarianceStamped, "/survey/odom", 1)
    poses = node.create_publisher(PoseWithCovarianceStamped, "/mapping_pose", 1)

    def tf(parent, child, at, x, y, z, yaw):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id, t.header.stamp = parent, child, at
        v, q = t.transform.translation, t.transform.rotation
        v.x, v.y, v.z = x, y, z
        q.z, q.w = math.sin(yaw/2), math.cos(yaw/2)
        return t

    x, y, z, a = args.laser
    at = node.get_clock().now().to_msg()
    mounts = [tf("base_footprint", "base_link", at, 0., 0., 0., 0.),
                          tf("base_link", "laser_frame", at, x/1000, y/1000, z/1000, math.radians(a))]
    static.sendTransform(mounts)
    stream = OdomStream(scales)
    warnings = {}
    last_scan = None

    def now():
        return node.get_clock().now().nanoseconds / 1e9

    def warn(key, reason):
        at = time.monotonic()
        if at-warnings.get(key, -math.inf) >= 3.:
            node.get_logger().warning(reason)
            warnings[key] = at

    def resume(request, response):
        response.success, response.message = stream.resume(now(), time.monotonic())
        return response

    node.create_service(Trigger, "/rover/resume_mapping", resume)

    def odometry(msg):
        try:
            raw = pose(msg)
        except ValueError as exc:
            stream.reject(str(exc))
            warn("invalid", str(exc))
            return
        recovering = stream.pause_from is not None
        current = stream.push(raw, stamp(msg), now(), time.monotonic())
        if current is None:
            warn("fault" if stream.fault else "odom", stream.fault or
                 f"{stream.note}，累计丢弃 {stream.dropped} 帧")
            return
        if recovering:
            node.get_logger().info(stream.note)
        t = tf("odom", "base_footprint", msg.header.stamp, current[0], current[1], 0., current[2])
        dynamic.sendTransform(t)
        m = PoseWithCovarianceStamped()
        m.header = t.header
        m.pose.pose.position.x, m.pose.pose.position.y = current[:2]
        m.pose.pose.orientation = t.transform.rotation
        local.publish(m)

    def laser(msg):
        nonlocal last_scan
        ts, at = stamp(msg), now()
        if not stream.scan_ok(ts, at, time.monotonic()):
            if not -.10 <= at-ts <= .55:
                warn("scan_age", f"丢弃 /scan，帧龄 {at-ts:.3f}s")
            return
        if (msg.header.frame_id != "laser_frame" or len(msg.ranges) != 361
                or not .017 < msg.angle_increment < .018
                or (last_scan is not None and ts <= last_scan)):
            warn("scan", f"丢弃无效或乱序 /scan，帧龄 {at-ts:.3f}s，点数 {len(msg.ranges)}")
            return
        last_scan = ts
        orient_scan(msg, args.reverse_scan)
        if usable_for_mapping(msg):
            scans.publish(msg)
        else:
            # Display only. Never make sparse or mistimed frames motion inputs.
            partial.publish(msg)

    locked = False
    published = False

    def show_pose():
        nonlocal locked, published
        if not stream.ready(now(), time.monotonic()):
            reason = stream.fault or (
                stream.note if stream.pause_from is not None else "无新鲜 /odom")
            warn("hold", f"暂停建图位姿与雷达转发：{reason}")
            return
        try:
            if not locked:
                initial = buffer.lookup_transform("slam_map", "odom", Time())
                age = now()-stamp(initial)
                if not -.6 <= age <= .5:
                    warn("initial_age", f"/mapping_pose 等待 slam_map → odom，TF 帧龄 {age:.3f}s 超出 [-0.60, 0.50]s")
                    return
                v, q = initial.transform.translation, initial.transform.rotation
                x0, y0, yaw0 = anchor(v.x, v.y, 2*math.atan2(q.z, q.w))
                static.sendTransform(mounts+[tf("map", "slam_map", initial.header.stamp, x0, y0, 0., yaw0)])
                locked = True
                return
            t = buffer.lookup_transform("map", "base_footprint", Time())
        except TransformException as exc:
            edge = "map → base_footprint" if locked else "slam_map → odom"
            warn("tf_"+edge, f"/mapping_pose 等待 TF {edge}，{exc}")
            return
        ts = stamp(t)
        if ts < stream.segment_start:
            warn("old_segment", f"/mapping_pose 等待本段 TF，当前 TF 早于本段起点 {stream.segment_start-ts:.3f}s")
            return
        age = now()-ts
        if not -.10 <= age <= .4:
            warn("pose_age", f"/mapping_pose 暂停，map → base_footprint 的 TF 帧龄 {age:.3f}s 超出 [-0.10, 0.40]s")
            return
        m = PoseWithCovarianceStamped()
        m.header = t.header
        m.pose.pose.position.x = t.transform.translation.x
        m.pose.pose.position.y = t.transform.translation.y
        m.pose.pose.orientation = t.transform.rotation
        poses.publish(m)
        if not published:
            published = True
            v = t.transform.translation
            node.get_logger().info(f"/mapping_pose 已发布首帧，map ({v.x:.3f}, {v.y:.3f})，帧龄 {age:.3f}s")

    node.create_subscription(Odometry, "/odom", odometry, qos_profile_sensor_data)
    checked = CheckedScan(deserialize_message, LaserScan, laser, warn)
    node.create_subscription(LaserScan, "/scan", checked, qos_profile_sensor_data, raw=True)
    node.create_timer(.1, show_pose)
    print("TF 和雷达转发已启动，系数", scales, "雷达安装位姿", args.laser, flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
