#!/usr/bin/env python3
"""在膨胀后的已知自由区搜索可达探索边界。默认仅读取和预览。"""
import argparse
from collections import deque
import math
import os
import time

import numpy as np
from scipy.ndimage import distance_transform_edt

from calibrate import scan_stats, stamp
from survey import SurveyBus, clearance_mm
from control import RosBus, Controller, offline, ZERO

# Match the Dashboard's offline translation speed. A single pulse is 60 mm nominal.
STEP = .06
DIRECTIONS = (("前进", 0.), ("左移", math.pi/2), ("后退", math.pi), ("右移", -math.pi/2))


def frontier(grid, res, start, yaw, clearance):
    """Return first body-axis action toward a reachable standoff cell, never an unknown cell."""
    h, w = grid.shape
    if not .01 <= res <= .15 or not .05 < clearance < 3:
        raise ValueError("地图分辨率或外廓余量无效")
    col, row = start
    free = (grid >= 0) & (grid <= 20)
    unknown = grid == -1
    if not unknown.any():
        return None
    safe = distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1] * res > clearance + res*.71
    if not (0 <= col < w and 0 <= row < h and safe[row, col]):
        raise ValueError("当前位置未知或可用空间不足")
    # Allow viewpoints just inside the safe band. Avoid choosing points behind walls.
    dist, indices = distance_transform_edt(~unknown, return_indices=True)
    candidates = safe & (dist * res < clearance + 3*res)
    queue = deque([(col, row)])
    parent = {(col, row): None}
    target = None
    while queue:
        x, y = queue.popleft()
        if candidates[y, x] and math.hypot(x-col, y-row)*res >= .16:
            ey, ex = indices[:, y, x]
            n = max(abs(int(ex)-x), abs(int(ey)-y))
            if n and all(free[round(y+(ey-y)*j/n), round(x+(ex-x)*j/n)] for j in range(n)):
                target = (x, y)
                break
        for nx, ny in ((x+1,y), (x,y+1), (x-1,y), (x,y-1)):
            if 0 <= nx < w and 0 <= ny < h and safe[ny,nx] and (nx, ny) not in parent:
                parent[nx, ny] = (x, y)
                queue.append((nx, ny))
    if target is None:
        return None
    path = []
    while target != start:
        path.append(target)
        target = parent[target]
    x, y = path[-min(len(path), max(1, round(.12/res)))]
    angle = math.atan2(y-row, x-col)
    action, offset = max(DIRECTIONS, key=lambda pair: math.cos(yaw+pair[1]-angle))
    vec = (math.cos(yaw+offset), math.sin(yaw+offset))
    count = math.ceil(2*STEP/res)
    for j in range(1, count+1):
        i = round(col+vec[0]*STEP*j/(res*count))
        k = round(row+vec[1]*STEP*j/(res*count))
        if not (0 <= i < w and 0 <= k < h and safe[k,i]):
            raise ValueError("首步路径余量不足")
    return action, path[0], vec


class World:
    map_topic = "/map"
    def __init__(self, node, clearance):
        from nav_msgs.msg import OccupancyGrid
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
        self.map_topic = "/survey/map"
        self.node = node
        self.clearance = clearance
        self.latest = {}
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name, cls, qos in ((self.map_topic, OccupancyGrid, map_qos),
                               ("/mapping_pose", PoseWithCovarianceStamped, qos_profile_sensor_data),
                               ("/mapping_scan", LaserScan, qos_profile_sensor_data)):
            def save(msg, key=name):
                self.latest[key] = (time.monotonic(), msg)
            node.create_subscription(cls, name, save, qos)

    def read(self):
        msgs = []
        for key, age in ((self.map_topic, 3.), ("/mapping_pose", .35), ("/mapping_scan", .45)):
            if key not in self.latest or self.node.count_publishers(key) != 1:
                raise ValueError(key + " 缺失或多源")
            ts, m = self.latest[key]
            delay = self.node.get_clock().now().nanoseconds / 1e9 - stamp(m)
            if time.monotonic()-ts > age or not -.1 <= delay <= age:
                raise ValueError(key + " 已过期")
            msgs.append(m)
        m, p, scan = msgs
        ok, nearest = scan_stats(scan)
        if not ok or nearest <= self.clearance + STEP:
            raise ValueError("全周净空不足或雷达覆盖异常")
        if not .01 <= m.info.resolution <= .15 or len(m.data) != m.info.width*m.info.height:
            raise ValueError("地图无效")
        if m.header.frame_id != "map" or p.header.frame_id != "map":
            raise ValueError("地图坐标系不一致")
        if abs(m.info.origin.orientation.z) > 1e-5:
            raise ValueError("仅支持轴对齐地图")
        v, q = p.pose.pose.position, p.pose.pose.orientation
        if not all(map(math.isfinite, (v.x, v.y, q.z, q.w))) or abs(math.hypot(q.z,q.w)-1) > .01:
            raise ValueError("位姿无效")
        return m, (v.x, v.y), 2*math.atan2(q.z,q.w)

    def plan(self):
        m, xy, yaw = self.read()
        info = m.info
        origin, res = info.origin.position, info.resolution
        start = (math.floor((xy[0]-origin.x)/res), math.floor((xy[1]-origin.y)/res))
        grid = np.asarray(m.data, dtype=np.int8).reshape(info.height, info.width)
        return frontier(grid, res, start, yaw, self.clearance), xy, yaw


class GuardedBus(SurveyBus):
    def send(self, v):
        if tuple(v) != ZERO:
            _, position, heading = self.world.read()
            anchor, yaw = self.anchor
            if (math.dist(anchor, position) > .11
                    or math.cos(heading-yaw) < math.cos(math.radians(12))):
                raise ValueError("位移超限或方向漂移")
            if not self.state()["four"]:
                raise ValueError("四轮标志丢失")
        super().send(v)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--radius-mm", type=int, required=True, help="车体中心和雷达中心到最远外缘距离的较大值")
    p.add_argument("--margin-mm", type=int, required=True, help="实测停车距离、延迟与误差余量之和")
    p.add_argument("--drive-steps", type=int, default=0, help="明确启用实车，1 到 20 步，每步重新规划")
    args = p.parse_args()
    if not (50 <= args.radius_mm <= 1000 and 50 <= args.margin_mm <= 1000 and 0 <= args.drive_steps <= 20):
        p.error("核对半径、余量和步数，单位 mm，步数 0～20")
    os.environ.setdefault("ROS_DOMAIN_ID", "20")
    import rclpy
    bus = None
    if args.drive_steps:
        if input("确认地面无台阶、区域已清空、可随时切断电源，并关闭其他控制网关。输入 RUN 开始 > ") != "RUN":
            return 1
        bus = GuardedBus(clearance_mm(args.radius_mm, args.margin_mm))
        node = bus.node
    else:
        rclpy.init(args=[])
        node = rclpy.create_node("frontier_preview")
    try:
        world = World(node, (args.radius_mm+args.margin_mm)/1000.)
        if bus:
            bus.world = world
            controller = Controller(bus, offline)
        until = time.monotonic()+6
        while time.monotonic() < until and len(world.latest) < 3:
            if bus:
                time.sleep(.1)
            else:
                rclpy.spin_once(node, timeout_sec=.1)
        history = []
        for i in range(max(1, args.drive_steps)):
            plan, before, yaw = world.plan()
            if not plan:
                print("未找到可达的观测点，停车。仍可能有未覆盖区域。")
                break
            action, goal, vec = plan
            print(f"第 {i+1} 步，目标栅格 {goal}，{action} 750 毫秒", flush=True)
            if not bus:
                print("预览结束，未创建速度发布者。")
                return 0
            s = bus.state()
            if not s["four"] or not s["matched"] or s["active"] or s["age"] > .35:
                raise ValueError("底盘未就绪或存在其他控制器")
            if sum(math.dist(before, past) < .04 for past in history) >= 2:
                raise ValueError("重复经过同一位置，暂停检查")
            history.append(before)
            bus.anchor = before, yaw
            proposal = controller.propose(action + " 750 毫秒")
            controller.execute(proposal["token"])
            time.sleep(1.25)
            _, after, _ = world.read()
            progress = sum((b-a)*v for a,b,v in zip(before, after, vec))
            if progress < .015 or math.dist(before, after) > .14:
                raise ValueError("实际进度不足或定位跳变")
    except (ValueError, KeyboardInterrupt) as exc:
        print("停止探索", exc)
        return 1
    finally:
        if bus:
            bus.close()
        else:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
