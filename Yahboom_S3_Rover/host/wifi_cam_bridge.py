#!/usr/bin/env python3
"""Lab5 WiFi 图传接口。--check 只验帧，默认发布 /image_raw 和 /camera_info。"""
from array import array
import argparse
import io
import math
import os
import time
from pathlib import Path

from PIL import Image as PillowImage

TOPIC = "/espRos/esp32camera"


def decode(data, flip):
    if not 4 <= len(data) <= 2_000_000:
        raise ValueError("帧长度异常")
    jpeg = bytes(data)
    if not (jpeg.startswith(b"\xff\xd8") and jpeg.endswith(b"\xff\xd9")):
        raise ValueError("JPEG 不完整")
    with PillowImage.open(io.BytesIO(jpeg), formats=["JPEG"]) as src:
        if src.width * src.height > 4096 * 2160:
            raise ValueError("图像尺寸超限")
        frame = src.convert("RGB")
    transpose = getattr(PillowImage, "Transpose", PillowImage)
    if flip == -1:
        frame = frame.transpose(transpose.ROTATE_180)
    elif flip == 1:
        frame = frame.transpose(transpose.FLIP_LEFT_RIGHT)
    elif flip != 0:
        raise ValueError("flip 仅支持 -1、0、1")
    return frame.width, frame.height, frame.tobytes("raw", "BGR")


def calibration(path):
    if not path:
        return None
    import yaml
    cfg = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if "camera_matrix" in cfg:
        k = cfg["camera_matrix"]["data"]
        d = cfg.get("distortion_coefficients", {}).get("data", [0.] * 5)
    else:
        k = [cfg["fx"], 0, cfg["cx"], 0, cfg.get("fy", cfg["fx"]), cfg["cy"], 0, 0, 1]
        d = cfg.get("dist", [0.] * 5)
    k, d = list(map(float, k)), list(map(float, d))
    if (len(k) != 9 or k[0] <= 0 or k[4] <= 0 or k[8] != 1
            or not all(math.isfinite(x) for x in k + d)):
        raise ValueError("标定参数无效")
    return (cfg.get("image_width"), cfg.get("image_height"), k, d,
            cfg.get("distortion_model", "plumb_bob"))


def messages(frame, stamp, frame_id, calib, image, info):
    width, height, pixels = frame
    image.header.stamp = stamp
    image.header.frame_id = frame_id
    image.width, image.height = width, height
    image.encoding, image.step, image.data = "bgr8", width * 3, array("B", pixels)
    info.header, info.width, info.height = image.header, width, height
    if calib:
        w, h, k, d, model = calib
        if w not in (None, width) or h not in (None, height):
            raise ValueError("标定分辨率与相机不符，请用当前输出重新标定")
        info.k, info.d, info.distortion_model = k, d, model
    # 未标定时保留 CameraInfo 默认的零矩阵，避免伪造内参。
    return image, info


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="10 秒内验证连续三帧后退出")
    args, ros_args = parser.parse_known_args()
    os.environ.setdefault("ROS_DOMAIN_ID", "20")
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from sensor_msgs.msg import CompressedImage, Image, CameraInfo

    rclpy.init(args=ros_args)
    node = rclpy.create_node("wifi_cam_check" if args.check else "wifi_cam_bridge")
    try:
        topic = node.declare_parameter("sub_topic", os.getenv("JPEG_TOPIC", TOPIC)).value
        frame_id = node.declare_parameter("frame_id", "camera_optical").value
        flip = node.declare_parameter("flip", -1).value
        if flip not in (-1, 0, 1):
            parser.error("flip 仅支持 -1、0、1")
        calib = calibration(node.declare_parameter("calib", "").value)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        if not args.check:
            images = node.create_publisher(Image, "/image_raw", 1)
            infos = node.create_publisher(CameraInfo, "/camera_info", 1)
        good = bad = consecutive = 0
        log = node.get_logger()

        def receive(msg):
            nonlocal good, bad, consecutive
            try:
                frame = decode(msg.data, flip)
                image, info = messages(frame, msg.header.stamp, frame_id, calib, Image(), CameraInfo())
            except (ValueError, OSError, PillowImage.DecompressionBombError) as exc:
                bad += 1
                consecutive = 0
                if bad == 1 or bad % 20 == 0:
                    log.warning(f"丢弃帧 {bad}，{exc}")
                return
            if not args.check:
                images.publish(image)
                infos.publish(info)
            good += 1
            consecutive += 1
            if good == 1:
                log.info(f"首帧 {image.width}x{image.height}，JPEG {len(msg.data)} 字节")

        node.create_subscription(CompressedImage, topic, receive, qos)
        log.info(f"domain={os.environ['ROS_DOMAIN_ID']} {topic} BEST_EFFORT flip={flip}")
        if not args.check:
            log.info("发布 /image_raw 和 /camera_info" + ("，已加载内参" if calib else "，未标定"))
            rclpy.spin(node)
            return 0
        deadline = time.monotonic() + 10
        while rclpy.ok() and consecutive < 3 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        print(f"publishers={node.count_publishers(topic)} good={good} bad={bad}")
        if consecutive < 3:
            log.error("未连续收到三帧。检查相机供电、热点、ros2_ip、Agent、域和话题。")
            return 1
        print("验帧通过，连续三帧 JPEG 可解码。")
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
