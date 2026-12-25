#!/usr/bin/env python3
"""只读检查 /scan 的覆盖、近点和方向。angle_min = -pi, index 180 = front."""
import argparse
import math
import os
import time

def summarize(ranges):
    points=[(i,r) for i,r in enumerate(ranges) if math.isfinite(r) and .05<=r<=12]
    sectors={(i%360)//30 for i,r in points}
    missing=[(i*30-180,i*30-150) for i in range(12) if i not in sectors]
    return points,missing

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--mm',type=int,default=200)
    args=ap.parse_args()
    os.environ.setdefault('ROS_DOMAIN_ID','20')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init(args=[])
    node=rclpy.create_node('scan_readonly')
    last=time.monotonic()
    def scan(msg):
        nonlocal last
        last=time.monotonic()
        if len(msg.ranges)!=361:
            print('非 361 点，检查是否有其他雷达驱动',flush=True)
            return
        pts,gaps=summarize(msg.ranges)
        near=[i-180 for i,r in pts if r*1000<=args.mm+.001]
        closest=min(pts,key=lambda item:item[1],default=None)
        print(f'有效格 {len(pts)} | 缺失扇区 {gaps} | 最近点 '+
              (f'{closest[1]:.3f}m @ {closest[0]-180}°' if closest else '无')+
              f' | 近点角度 {near[:12]} | 周期 {msg.scan_time:.3f}s',flush=True)
    node.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data)
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.5)
            if time.monotonic()-last>1:
                print('超过 1 s 未收到扫描，请查 Agent、域和串口',flush=True)
                last=time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__':
    main()
