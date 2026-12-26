#!/usr/bin/env python3
"""使用测得的底盘系数和雷达安装位姿发布 TF。保持 MCU 话题原样。"""
import argparse
import json
import math
import os
from pathlib import Path

from calibrate import delta, pose, stamp, summarize, wrap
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
    current = (0., 0., 0.)
    last = None
    last_time = None

    def now():
        return node.get_clock().now().nanoseconds / 1e9

    def odometry(msg):
        nonlocal current, last, last_time
        raw, ts = pose(msg), stamp(msg)
        if not -.10 <= now()-ts <= .5:
            raise ValueError("里程计时间与系统不一致，检查 Agent 对时")
        if last is not None:
            dt = ts-last_time
            if dt == 0:
                return
            if (not 0 < dt <= .5 or math.dist(raw[:2], last[:2]) > .01 + .5*dt
                    or abs(wrap(raw[2]-last[2])) > .04 + 1.5*dt):
                raise ValueError("里程计中断、复位或跳变，请停车检查后重新建图")
            current = integrate(current, last, raw, scales)
        last, last_time = raw, ts
        t = tf("odom", "base_footprint", msg.header.stamp, current[0], current[1], 0., current[2])
        dynamic.sendTransform(t)
        m = PoseWithCovarianceStamped()
        m.header = t.header
        m.pose.pose.position.x, m.pose.pose.position.y = current[:2]
        m.pose.pose.orientation = t.transform.rotation
        local.publish(m)

    def laser(msg):
        if (msg.header.frame_id!="laser_frame" or len(msg.ranges)!=361
                or not .017 < msg.angle_increment < .018 or not -.1 <= now()-stamp(msg) <= .55):
            return
        orient_scan(msg, args.reverse_scan)
        if usable_for_mapping(msg):
            scans.publish(msg)
        else:
            # Display only. Never make sparse or mistimed frames motion inputs.
            partial.publish(msg)

    locked = False

    def show_pose():
        nonlocal locked
        try:
            if not locked:
                initial = buffer.lookup_transform("slam_map", "odom", Time())
                if not -.6 <= now()-stamp(initial) <= .5:
                    return
                v, q = initial.transform.translation, initial.transform.rotation
                x0, y0, yaw0 = anchor(v.x, v.y, 2*math.atan2(q.z, q.w))
                static.sendTransform(mounts+[tf("map", "slam_map", initial.header.stamp, x0, y0, 0., yaw0)])
                locked = True
                return
            t = buffer.lookup_transform("map", "base_footprint", Time())
        except TransformException:
            return
        if not -.10 <= now()-stamp(t) <= .4:
            return
        m = PoseWithCovarianceStamped()
        m.header = t.header
        m.pose.pose.position.x = t.transform.translation.x
        m.pose.pose.position.y = t.transform.translation.y
        m.pose.pose.orientation = t.transform.rotation
        poses.publish(m)

    node.create_subscription(Odometry, "/odom", odometry, qos_profile_sensor_data)
    node.create_subscription(LaserScan, "/scan", laser, qos_profile_sensor_data)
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
