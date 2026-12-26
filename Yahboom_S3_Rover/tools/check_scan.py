#!/usr/bin/env python3
"""只读检查 /scan 的覆盖、近点和方向。angle_min = -pi, middle ray = front."""
import argparse
import math
import os
import time

def summarize(ranges):
    points=[(i,r) for i,r in enumerate(ranges) if math.isfinite(r) and .05<=r<=12]
    sectors={(i%(len(ranges)-1))*12//(len(ranges)-1) for i,r in points}
    missing=[(i*30-180,i*30-150) for i in range(12) if i not in sectors]
    return points,missing

def spread(frames):
    """Compare repeated samples of each fixed X3 angle, excluding missing returns."""
    rows=[]
    for i, values in enumerate(zip(*frames)):
        valid=sorted(x for x in values if math.isfinite(x) and .05<=x<=12)
        n=len(valid)
        if n<max(10,len(frames)*.5):
            continue
        lo,hi=valid[round(.1*(n-1))],valid[round(.9*(n-1))]
        rows.append((hi-lo,i*(.5 if len(frames[0])==721 else 1)-180,n,lo,valid[n//2],hi))
    return sorted(rows,reverse=True)


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--mm',type=int,default=200)
    ap.add_argument("--static",type=int,default=0,metavar="FRAMES",
                    help="静止采集 20～500 帧，比较固定角度的距离波动")
    args=ap.parse_args()
    if args.static and not 20<=args.static<=500:
        ap.error("静止采样需要 20～500 帧")
    frames=[]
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
        if len(msg.ranges) not in (361,721):
            print('非 361 或 721 点，检查是否有其他雷达驱动',flush=True)
            return
        if args.static:
            if node.count_publishers("/scan")!=1:
                frames.clear()
                return
            frames.append(list(msg.ranges))
            return
        pts,gaps=summarize(msg.ranges)
        unit=360/(len(msg.ranges)-1)
        near=[i*unit-180 for i,r in pts if r*1000<=args.mm+.001]
        closest=min(pts,key=lambda item:item[1],default=None)
        print(f'有效格 {len(pts)} | 缺失扇区 {gaps} | 最近点 '+
              (f'{closest[1]:.3f}m @ {closest[0]*unit-180}°' if closest else '无')+
              f' | 近点角度 {near[:12]} | 周期 {msg.scan_time:.3f}s',flush=True)
    node.create_subscription(LaserScan,'/scan',scan,qos_profile_sensor_data)
    try:
        start=time.monotonic()
        if args.static:
            print("保持静止、周围物体不动，采集原始 /scan",flush=True)
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.5)
            if args.static and len(frames)>=args.static:
                rows=spread(frames)
                if not rows:
                    raise SystemExit("有效回波不足")
                print(f"{len(frames)} 帧，可比较角度 {len(rows)}，按 P90-P10 波动从大到小")
                for width,deg,n,lo,mid,hi in rows[:10]:
                    print(f"{deg:+6.1f}° 有效 {n}/{len(frames)}  P10/50/90 {lo:.3f}/{mid:.3f}/{hi:.3f} m  波动 {width*1000:.0f} mm")
                break
            if args.static and time.monotonic()-start>10+args.static*.4:
                raise SystemExit("采样超时，检查是否只有一个 /scan 发布者且持续有 361 或 721 点数据")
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
