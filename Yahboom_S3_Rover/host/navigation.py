"""Short-range holonomic navigation from a manually registered start pose."""
import math
import threading
import os
import secrets
import time
from dataclasses import dataclass
from collections import deque

import numpy as np

from arena import START, START_YAW, SIDE, reverse_x3, scan_geometry
from mission import Mission
from calibrate import pose, scan_stats, stamp, wrap
from control import Controller, DryBus, RosBus, ZERO
from map_tf import integrate

SPEED = .08
TOLERANCE = .04
ORIGIN = (START, START, START_YAW)
EMPTY = np.empty((0, 2))


def project(scan, position, mount, reverse):
    """Raw X3 -> map. The mounting x/y are metres and angles are radians."""
    x, y, yaw = position
    u, v, offset = mount
    c, s = math.cos(yaw), math.sin(yaw)
    ranges = np.asarray(scan.ranges)
    if reverse_x3(scan, reverse):
        ranges = ranges[::-1]
    keep = np.flatnonzero((ranges >= .05) & (ranges <= 12))
    a = scan.angle_min + scan.angle_increment*keep + yaw + offset
    r = ranges[keep]
    return np.column_stack((x+c*u-s*v+r*np.cos(a), y+s*u+c*v+r*np.sin(a), r))


def verify_scan(arena, scan, projected, reverse=True):
    complete, nearest = scan_stats(scan)
    if (not complete or not abs(scan.angle_min+math.pi) < 1e-4
            or not scan_geometry(scan)):
        raise ValueError("雷达覆盖或角度异常，请检查全周回波")
    if nearest <= arena.clearance:
        raise ValueError("雷达净空不足")
    # This is a consistency gate, not a global pose estimator. Require
    # returns in multiple directions near *occupied* cells of the saved map.
    xy = projected[:, :2]
    mask = np.all((xy >= 0) & (xy < SIDE), axis=1)
    i, j = (xy[mask]/arena.res).astype(int).T
    match = arena.landmarks[j, i] > 0
    # Use actual bearings, not indices into the compressed valid returns.
    beams = np.flatnonzero((np.asarray(scan.ranges) >= .05) & (np.asarray(scan.ranges) <= 12))
    if reverse_x3(scan, reverse):
        beams = len(scan.ranges)-1-beams[::-1]
    angles = beams[mask][match]*scan.angle_increment
    if (match.sum() < max(10, .35*len(i)) or
            np.min(np.cos(angles-angles[0])) > math.cos(math.radians(30))):
        raise ValueError("雷达与底图吻合不足，请复核起点、方向、外参和地图")
    return xy


class TrackingBus(RosBus):
    """Integrate /odom from a stationary known start. Never re-anchor on a gap."""
    def __init__(self, arena, scales, mount, reverse):
        self.arena, self.scales = arena, scales
        self.mount, self.reverse = mount, reverse
        self.fix = self.sweep = self.fault = None
        self.history = deque(maxlen=32)
        super().__init__()

    def age(self, msg):
        return self.node.get_clock().now().nanoseconds/1e9-stamp(msg)

    def pose(self, msg):
        if self.fault:
            return
        try:
            raw = pose(msg)
            if self.fix is None and (abs(msg.twist.twist.linear.x) > .01
                    or abs(msg.twist.twist.linear.y) > .01 or abs(msg.twist.twist.angular.z) > .05):
                raise ValueError("首次里程计显示车辆未静止，请回起点重启")
            if not -.1 <= self.age(msg) <= .3:
                raise ValueError("里程计对时异常，请停车复位")
            pos = ORIGIN
            if self.fix:
                _, last, prev, pos = self.fix
                dt = stamp(msg)-stamp(last)
                if dt == 0:
                    return
                if (not 0 < dt <= .5 or math.dist(raw[:2], prev[:2]) > .01+.5*dt
                        or abs(wrap(raw[2]-prev[2])) > .04+1.5*dt):
                    raise ValueError("里程计中断或跳变，请回起点重启")
                pos = integrate(pos, prev, raw, self.scales)
            self.history.append((stamp(msg),pos))
            self.fix = time.monotonic(), msg, raw, pos
            self.odom = list(pos[:2])
        except ValueError as exc:
            self.fault = str(exc)

    def laser(self, msg):
        super().laser(msg)
        fix = self.fix
        # X3 stamps the first beam. Use the pose nearest mid-sweep rather
        # than the latest received yaw while turning across the +/-pi seam.
        mid = stamp(msg)+msg.scan_time/2
        pts = None
        if fix and self.history and scan_geometry(msg):
            ts,position = min(self.history,key=lambda row:abs(row[0]-mid))
            if abs(ts-mid) <= .15:
                pts = project(msg,position,self.mount,self.reverse)
        self.sweep = time.monotonic(), msg, pts

    def observe(self):
        if self.fault:
            raise ValueError(self.fault)
        fix, sweep = self.fix, self.sweep
        for topic, sample, limit in (("/odom",fix,.30), ("/scan",sweep,.45)):
            if (not sample or self.node.count_publishers(topic) != 1
                    or time.monotonic()-sample[0] > limit or not -.1 <= self.age(sample[1]) <= limit):
                raise ValueError(topic+" 缺失、过期或多源")
        if self.node.count_publishers("/car/status") != 1 or self.node.count_publishers("/survey/map"):
            raise ValueError("主控状态源异常或仍在建图")
        if (sweep[2] is None or abs(stamp(fix[1])-stamp(sweep[1])) > .45):
            raise ValueError("雷达与里程计未同步")
        return fix[3], verify_scan(self.arena, sweep[1], sweep[2], self.reverse)


class Simulation(DryBus):
    def __init__(self):
        super().__init__()
        self.position = ORIGIN
        self.previous = ZERO
        self.at = time.monotonic()
        self._jpeg = _demo_jpeg()

    @property
    def jpg(self):
        # A fresh timestamp keeps snapshot() from declaring the demo frame stale.
        if self._jpeg is None:
            raise AttributeError("没有相机帧")
        return time.monotonic(), self._jpeg

    def send(self, v):
        now = time.monotonic()
        x,y,a = self.position
        vx,vy,w = self.previous
        dt = now-self.at
        self.position = (x+dt*(vx*math.cos(a)-vy*math.sin(a)),
                         y+dt*(vx*math.sin(a)+vy*math.cos(a)), wrap(a+dt*w))
        self.at, self.previous = now, v
        super().send(v)

    def observe(self):
        return self.position, EMPTY


def _demo_jpeg():
    """合成演示帧：灰底白色方块。ROVER_SIM_CAMERA=0 或缺少 OpenCV 时禁用。

    只用于离线演示本地检测链路，检测结果来自 StubDetector，不代表真实画面。
    """
    if os.getenv("ROVER_SIM_CAMERA", "1") == "0":
        return None
    try:
        import cv2
        import numpy as np
    except ImportError:
        return None
    frame = np.full((240, 320, 3), 200, np.uint8)
    frame[60:180, 100:220] = 255
    ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
    return buf.tobytes() if ok else None


@dataclass(frozen=True)
class Pulse:
    vx: float
    vy: float
    ms: int
    wz: float = 0.
    action: str = 'navigate'

    def vector(self):
        return self.vx, self.vy, self.wz


def steer(position, target):
    x, y, a = position
    dx, dy = target[0]-x, target[1]-y
    distance = math.hypot(dx, dy)
    angle = math.atan2(dy, dx)-a
    return Pulse(SPEED*math.cos(angle), SPEED*math.sin(angle),
                 min(500, max(100, round(1000*distance/SPEED))))


class Navigator(Controller):
    """A single client owns each confirmed route. Stop invalidates every pulse."""
    def __init__(self, bus, arena, emit=None):
        super().__init__(bus)
        self.arena = arena
        self.emit = emit
        self.mission = self.pivot = None
        self.deadline = math.inf
        self.heading = START_YAW
        self.owner = self.ticket = None
        self.running = False
        self.path = []
        self.note = "点击地图导航，或输入带坐标的动作"
        self.expires = self.beat = 0.
        self.waypoint = None

    def stop(self, latch=False):
        with self.lock:
            self.owner = self.ticket = None
            self.path = []
            self.note = "已急停" if latch else "导航已取消"
            return super().stop(latch)

    def status(self):
        with self.lock:
            if self.ticket and self.clock() >= self.expires:
                self.ticket = self.owner = None
                self.path = []
                self.note = "预览已过期，请重新选点"
            status = dict(super().status(), clearance=self.arena.clearance,
                          nav=dict(path=self.path, running=self.running, note=self.note,
                                   target=self.mission.target if self.path else None,
                                   action=self.mission.action if self.path else None))
            try:
                pos, _ = self.bus.observe()
                status["pose"] = list(pos)
            except ValueError:
                pass    # 位姿源异常时如实缺省，不阻塞状态查询
            return status

    def preview(self, sid, data):
        with self.lock:
            if self.estopped or self.running:
                raise ValueError("请先停车并检查急停状态")
            self.generation += 1
            version = self.generation
            self.path, self.ticket, self.owner = [], None, sid
            self.note = "等待有效路线"
        mission = Mission.parse(data)
        if self.bus.live:
            state=self.bus.state()
            if (state["age"] > .45 or not state["matched"] or not state["four"]
                    or state["active"] or state["reason"] not in ("READY","TIMEOUT","NEED_ZERO")):
                raise ValueError("主控未就绪，请先检查 "+state["reason"])
        if mission.action == "拍照" and self.bus.live:
            from vision_mcp import config
            config()
            import importlib.util
            if any(importlib.util.find_spec(name) is None for name in ("PIL","mcp")):
                raise ValueError("请安装 host/requirements.txt")
            captured,image = getattr(self.bus,"jpg",(0,b""))
            if not image or self.clock()-captured > 1.5:
                raise ValueError("未接收到相机 JPEG")
        goal = mission.target
        pos, hits = self.bus.observe()
        path = mission.plan(self.arena,pos,hits)
        length = sum(map(math.dist, path, path[1:]))
        with self.lock:
            if self.generation != version or sid != self.owner:
                raise ValueError("选点已取消")
            self.path = path
            self.mission = mission
            self.heading = pos[2]
            self.note = f"{mission.action} ({goal[0]:.2f}, {goal[1]:.2f}) m · 路程 {length:.2f} m"
            if mission.action == "拍照":
                self.note += f" · 车停 ({path[-1][0]:.2f}, {path[-1][1]:.2f})"
                if self.bus.live:
                    self.note += " · 确认后向视觉 API 发送一帧"
            self.expires = self.clock()+10
            self.ticket = secrets.token_hex(16)
            return dict(token=self.ticket, path=path, note=self.note, target=goal, action=mission.action)

    def heartbeat(self, sid):
        with self.lock:
            if self.running and sid == self.owner:
                self.beat = self.clock()

    def _observe(self, moving=False):
        if self.clock() >= self.deadline:
            raise ValueError("任务执行超时")
        if self.clock()-self.beat > .8:
            raise ValueError("看板心跳超时")
        s = self.bus.state()
        if not moving and s["active"]:
            raise ValueError("未确认主控停车，请现场检查")
        if (not s['four'] or not s['matched'] or s['age'] > .45
                or s['reason'] not in ('READY','TIMEOUT','NEED_ZERO')):
            raise ValueError("主控或速度通道异常 "+s['reason'])
        return self.bus.observe()

    def _send_motion(self, v):
        pos, hits = self._observe(moving=True)
        hits = self.mission.obstacles(hits)
        if v[2]:
            if v[:2] != (0.,0.) or abs(v[2]) > .3:
                raise ValueError("转动速度无效")
            self._pivot_clear(pos,hits)
            self.bus.send(v)
            return
        if abs(wrap(pos[2]-self.heading)) > math.radians(15):
            raise ValueError("平移时车头偏移过大")
        x, y, a = pos
        vx, vy, wz = v
        # Limit prediction to this leg. Clearance already includes stopping drift.
        horizon = min(.5, math.dist(pos[:2], self.waypoint)/SPEED)
        end = (x+horizon*(vx*math.cos(a)-vy*math.sin(a)),
               y+horizon*(vy*math.cos(a)+vx*math.sin(a)))
        if (wz != 0 or math.hypot(vx,vy) > SPEED+1e-8
                or not self.arena.clear(pos[:2], end, hits)):
            raise ValueError("前瞻净空不足，已中断")
        self.bus.send(v)

    def follow(self, sid, token):
        with self.lock:
            if (self.running or self.estopped or not self.ticket or token != self.ticket
                    or self.clock() >= self.expires or sid != self.owner):
                raise ValueError("无有效路线，请重新选点")
            self.ticket = None
            self.running = True
            self.beat = self.clock()
            version = self.generation
            route = self.path
        result = "导航异常中断"
        try:
            self.deadline = self.clock()+150
            for index, goal in enumerate(route[1:], 1):
                last = None
                while True:
                    with self.lock:
                        if version != self.generation:
                            raise ValueError("已取消")
                        pos, hits = self._observe()
                        hits = self.mission.obstacles(hits)
                        here = pos[:2]
                        if index == 1 and last is None and math.dist(here, route[0]) > .02:
                            raise ValueError("预览后车位已变化，请重新选点")
                        self.waypoint = goal
                        if not self.arena.clear(here, goal, hits):
                            raise ValueError("路径被阻挡，请停车复核并重新选点")
                        distance = math.dist(here, goal)
                        final = index == len(route)-1
                        if distance <= (TOLERANCE if final else .012):
                            break
                        if last is not None and distance > last-.003:
                            raise ValueError("未向目标有效前进，请检查轮向或打滑")
                        last = distance
                        self.note = f"第 {index}/{len(route)-1} 段 · 距本段终点 {distance:.2f} m"
                        pulse = steer(pos, goal)
                    self._execute_plan(pulse, version)
                    # Allow a fresh stationary odometry sample after the zero frame.
                    time.sleep(.16)
            if self.mission.action == "导航":
                result = "里程计到达目标（4 cm 内）" if self.bus.live else "模拟到达目标"
            else:
                result = self._act(version)
            return result
        except ValueError as exc:
            result = str(exc)
            raise
        finally:
            with self.lock:
                self.running = False
                self.pivot = None
                if version == self.generation:
                    self.owner = None
                    self.note = result
                    self.bus.send(ZERO)

    def _pivot_clear(self,pos,hits):
        if (self.pivot is None or math.dist(pos[:2],self.pivot) > .04
                or math.dist(pos[:2],self.path[-1]) > TOLERANCE
                or not self.arena.clear(pos[:2],pos[:2],hits)):
            raise ValueError("转动中心漂移或全周净空不足")

    def _stationary(self,version):
        if version != self.generation or self.estopped:
            raise ValueError("任务已取消")
        pos,hits = self._observe()
        self._pivot_clear(pos,self.mission.obstacles(hits))
        return pos,hits

    def _act(self,version):
        spin = self.mission.action == "转圈"
        with self.lock:
            if version != self.generation:
                raise ValueError("任务已取消")
            self.bus.send(ZERO)
            pos,_ = self._observe()
            self.pivot = pos[:2]
            previous = pos[2]
            tx,ty = self.mission.target
            remaining = math.tau if spin else wrap(math.atan2(ty-pos[1],tx-pos[0])-previous)
        # Accumulate small signed encoder increments over the +/-pi seam.
        while True:
            with self.lock:
                pos,hits = self._stationary(version)
                if abs(remaining) <= math.radians(3):
                    break
                speed = math.copysign(.30,remaining)
                pulse = Pulse(0.,0.,min(800,round(1000*abs(remaining)/.30)),speed)
                self.note = ("原地转圈" if spin else "朝向拍摄目标")+f" · 剩余 {abs(math.degrees(remaining)):.0f}°"
            self._execute_plan(pulse, version)
            time.sleep(.16)
            with self.lock:
                pos,_ = self._stationary(version)
                delta = wrap(pos[2]-previous)
                if delta*math.copysign(1,speed) < .01 or abs(delta) > .45:
                    raise ValueError("旋转反馈不足、方向异常或跳变")
                remaining -= delta
                previous = pos[2]
        if spin:
            return ("实车里程计" if self.bus.live else "模拟")+"到达并完成一圈"
        return self._photo(version)

    def _frame_check(self,version):
        pos,hits = self._stationary(version)
        tx,ty = self.mission.target
        if (not self.mission.visible(self.arena,pos[:2],hits)
                or abs(wrap(math.atan2(ty-pos[1],tx-pos[0])-pos[2])) > math.radians(6)):
            raise ValueError("目标不在拍摄距离、朝向或可视范围内")

    def _photo(self,version):
        import photo
        with self.lock:
            self._frame_check(version)
            if not self.bus.live:
                return "模拟到达并对准，未调用视觉 API，未保存照片"
            self.note = "已停车，等待新画面并识别目标"
            start = self.clock()
        while True:
            with self.lock:
                self._frame_check(version)
                at,jpeg = self.bus.jpg
                if at > start+.15 and 0 <= self.clock()-at < .5:
                    break
                if self.clock()-start > 2:
                    raise ValueError("停车后没有新鲜相机帧")
            time.sleep(.05)
        # Never hold the controller lock during a network request. Late replies
        # after a cancellation cannot write evidence or resume the route.
        done = threading.Event()
        answers = []
        def worker():
            try:
                answers.append(photo.recognize(jpeg))
            except Exception:
                pass
            finally:
                done.set()
        threading.Thread(target=worker,daemon=True).start()
        while not done.wait(.1):
            with self.lock:
                self._frame_check(version)
                if self.clock()-start > 20:
                    raise ValueError("视觉识别超时")
        with self.lock:
            self._frame_check(version)
            if not answers or self.clock()-start > 20:
                raise ValueError("识别未通过或超时，未保存照片")
            data,answer = answers[0]
            from vision_mcp import validate
            label = validate(answer)["label"]
            filename = photo.save(data)
        if self.emit:
            self.emit("vision",image_path=filename,answer=label,confidence=answer["confidence"])
        return f"到达拍摄点并识别到{label}，已保存 {filename}"
