#!/usr/bin/env python3
"""Stage3 audit bridge. See README.md for dry, cloud, live and external-agent modes."""
import argparse
import secrets
from collections import deque
import sys
from types import SimpleNamespace
import base64
import json
import logging
import math
import os
import threading
import time
from pathlib import Path

from flask import Flask, Response, send_from_directory, request
from flask_socketio import SocketIO
HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/"host"))
from arena import START, START_YAW, anchor, transform_origin, add_scan_direction, reverse_x3
from control import REASONS, Controller, DryBus, RosBus, offline, translate

os.environ.setdefault("ROS_DOMAIN_ID","20")
os.environ.setdefault("RCUTILS_LOGGING_USE_STDOUT","0")
# ---------- 配置（环境变量，缺省按 T10 契约） ----------
BRIDGE_PORT = int(os.environ.get("BRIDGE_PORT", "5000"))
CHAIN_PATH = Path(os.environ.get("CHAIN_PATH", str(HERE / "chain.jsonl")))
POSE_TOPIC = os.environ.get("POSE_TOPIC", "/amcl_pose")
ODOM_TOPIC = os.environ.get("ODOM_TOPIC", "/odom")
MAP_TOPIC = os.environ.get("MAP_TOPIC", "/global_costmap/costmap")
SCAN_TOPIC = os.environ.get("SCAN_TOPIC", "/scan")
IMAGE_TOPIC = os.environ.get("IMAGE_TOPIC", "/image_raw")
EVENTS_TOPIC = os.environ.get("EVENTS_TOPIC", "/agent/plan_events")
INSTRUCTION_TOPIC = os.environ.get("INSTRUCTION_TOPIC", "/agent/instruction")
ESTOP_TOPIC = os.environ.get("ESTOP_TOPIC", "/agent/estop")

# 阈值溯源（前端冻结判据出处）：/amcl_pose 10 Hz→1000 ms；/map 低频→2000 ms；
# /scan 10 Hz→1000 ms；/image ~10 Hz→2000 ms。前端按此实现，桥不替前端判断。

# ---------- 后台日志（final/logs/web_bridge.log；独立 logger 不依赖 root 配置） ----------
LOG_DIR = Path(os.environ.get("LOG_DIR", str(HERE / "logs")))
LOG_DIR.mkdir(parents=True, exist_ok=True)
log = logging.getLogger("web_bridge")
log.setLevel(logging.INFO)
log.propagate = False
_fmt = logging.Formatter("%(asctime)s %(levelname)s %(message)s")
_fh = logging.FileHandler(LOG_DIR / "web_bridge.log", encoding="utf-8")
_fh.setFormatter(_fmt)
_sh = logging.StreamHandler()
_sh.setFormatter(_fmt)
log.addHandler(_fh)
log.addHandler(_sh)
_werk = logging.getLogger("werkzeug")   # HTTP 访问日志并入同一文件
_werk.setLevel(logging.INFO)
_werk.propagate = False
_werk.addHandler(_fh)

# ---------- chain.jsonl 单一时钟源 ----------
_chain_lock = threading.Lock()
CHAIN_PATH.parent.mkdir(exist_ok=True,parents=True)
_last_ts = 0.0
if CHAIN_PATH.exists():
    with CHAIN_PATH.open(encoding="utf-8") as previous:
        for line in previous:
            if line.strip():
                _last_ts=max(_last_ts,float(json.loads(line)["ts"]))
_chain_error_count = 0


def chain_append(ev: dict) -> dict:
    """赋时＋单调校验＋落盘。返回带 ts/mono 的事件。所有事件必须经此入链。"""
    global _last_ts, _chain_error_count
    with _chain_lock:
        ts = time.time()
        mono = True
        if ts <= _last_ts:  # 时钟回退：基准不动，写坏 ts 留痕
            bad = ts
            ts = _last_ts + 1e-6
            mono = False
            with CHAIN_PATH.open("a", encoding="utf-8") as f:
                f.write(json.dumps({"type": "chain_error", "ts": ts, "bad_ts": bad,
                                    "note": "时间戳回退"}, ensure_ascii=False) + "\n")
            _chain_error_count += 1
            log.warning("chain 时间戳回退：bad_ts=%.6f → 记为 chain_error（第 %d 处）",
                        bad, _chain_error_count)
            ts += 1e-6
        _last_ts = max(_last_ts, ts)
        ev["ts"] = ts
        ev["mono"] = mono
        with CHAIN_PATH.open("a", encoding="utf-8") as f:
            f.write(json.dumps(ev, ensure_ascii=False) + "\n")
        return ev


# ---------- Flask / SocketIO ----------
app = Flask(__name__)
socketio = SocketIO(app, async_mode="threading", max_http_buffer_size=16384)

# 下传事件的发布器：main() 中创建后赋值（socket 处理器只在服务启动后被调用）
pub_instruction = None
pub_estop = None


_session=secrets.token_urlsafe(32)

@app.before_request
def check_local_host():
    if request.host.split(":")[0] not in ("localhost","127.0.0.1"):
        return Response(status=403)

@app.after_request
def no_store(response):
    response.headers["Cache-Control"]="no-store"
    response.headers["X-Frame-Options"]="DENY"
    response.headers["X-Content-Type-Options"]="nosniff"
    return response

@app.route("/")
@app.route("/dashboard.html")
@app.route("/console.html")
def index():
    html=(HERE/"dashboard.html").read_text(encoding="utf-8")
    return Response(html.replace("__SESSION__",_session),mimetype="text/html")

@app.route("/panel_bridge.js")
def panel_script():
    return send_from_directory(HERE,"panel_bridge.js",mimetype="text/javascript")

@app.route("/state")
def state_http():
    return current()

@app.route("/jpeg")
def jpeg_http():
    image=bridge.jpeg
    if image and time.monotonic()-image[0] <= 1.5:
        return Response(image[1], mimetype="image/jpeg")
    try:
        from gateway import snapshot
        if adapter and not raw_camera:
            return Response(snapshot(adapter), mimetype="image/jpeg")
    except ValueError:
        pass
    return {},503

@app.post("/propose")
@app.post("/execute")
@app.post("/stop")
@app.post("/estop")
def command_http():
    # Preserve the original X-Rover API on the legacy gateway only.
    if not legacy_http or not adapter or not secrets.compare_digest(request.headers.get("X-Rover",""),_session):
        return {},403
    if not 0 < (request.content_length or 0) <= 4096:
        return {},413
    try:
        data=json.loads(request.get_data())
        if not isinstance(data,dict): return {},400
        if request.path=="/propose": return adapter.propose(data.get("text"))
        if request.path=="/execute": return adapter.execute(data.get("token"))
        return adapter.stop(request.path=="/estop")
    except Exception as e:
        return {"error":public_error(e)},400

@app.route("/evidence/<key>")
def evidence(key):
    path=bridge.images.get(key)
    if not path: return {},404
    file=approved_image(path)
    if not file: return {},404
    return send_from_directory(file.parent,file.name)

def approved_image(value):
    # No endpoint accepts a path from a browser. Only explicitly shared image roots.
    folder=os.getenv("ROVER_EVIDENCE_DIR")
    if not folder or not isinstance(value,str) or not value: return None
    try:
        root=Path(folder).resolve(strict=True)
        target=(root/value).resolve(strict=True)
        if root==Path(root.anchor) or not target.is_relative_to(root): return None
        if target.suffix.lower() not in (".jpg",".jpeg",".png"): return None
        if target.is_file() and target.stat().st_size<=5_000_000: return target
    except (OSError,ValueError,RuntimeError): pass
    return None


@app.route("/socket.io.min.js")
def socketio_client():
    """本地托管 socket.io 客户端（v4.7.5，随仓库走；离线教室/断网演练不依赖 CDN）。
    实测：flask_socketio 不自动托管 /socket.io/socket.io.js（该路径被握手处理器接管，
    返回协议错误）——故自托管于本路由。"""
    return send_from_directory(HERE, "socket.io.min.js",
                               mimetype="text/javascript; charset=utf-8")


@app.route("/chain.jsonl")
def chain_file():
    if CHAIN_PATH.exists():
        return Response(CHAIN_PATH.read_text(encoding="utf-8"),
                        mimetype="text/plain; charset=utf-8")
    return Response("（chain.jsonl 尚未产生）\n", mimetype="text/plain; charset=utf-8")


@app.route("/healthz")
def healthz():
    return "ok\n"


def scan_view(scan, previous=None):
    """Annotate isolated returns for display only. Keep every range and angle intact."""
    ranges=scan["ranges"]
    n=len(ranges)
    step=abs(scan["angle_increment"])
    lo,hi=scan["range_min"],scan["range_max"]
    points=[i for i,r in enumerate(ranges) if r>0 and lo<=r<=hi]
    out=dict(scan)
    del out["_received"]
    out.update(valid=len(points),nearest=min((ranges[i] for i in points),default=None),isolated=[])
    if n in (361,721):
        # Keep MCU sector edges (including the -pi/+pi seam) in raw order.
        reverse=scan.get("reversed",False)
        seen={((n-1-i if reverse else i)%(n-1))*12//(n-1) for i in points}
        out["missing"]=sorted(150-i*30 if reverse else i*30-180 for i in range(12) if i not in seen)
    if n<5 or not math.isfinite(step) or step<=0:
        return out
    # X3 has 361 or 721 slots, with -pi and +pi at the same physical angle.
    seam=abs((n-1)*step-math.tau)<step*.25
    circle=seam or abs(n*step-math.tau)<step*.25
    period=n-1 if seam else n
    valid=set(points)
    if seam and n-1 in valid:
        valid.add(0)
    old=None
    if (previous and 0 < scan["_received"]-previous["_received"] <= .4
            and len(previous["ranges"])==n and all(scan[k]==previous[k] for k in
                ("angle_min","angle_increment","range_min","range_max","frame_id"))):
        old=previous["ranges"]
    def supported(i, r):
        tolerance=.06+.04*r
        if old is not None and lo<=old[i]<=hi and old[i]>0 and abs(r-old[i])<=tolerance:
            return True
        for offset in (-1,1,-2,2):
            j=(i+offset)%period if circle else i+offset
            if j not in valid:
                continue
            if lo<=ranges[j]<=hi and ranges[j]>0 and abs(r-ranges[j])<=tolerance:
                return True
            if seam and j==0 and lo<=ranges[-1]<=hi and ranges[-1]>0 and abs(r-ranges[-1])<=tolerance:
                return True
        return False
    out["isolated"]=[i for i in points if ranges[i]>.50 and not supported(i,ranges[i])]
    return out


# ---------- 订阅与转发（回调只搬运：stash＋计数，重活全在 sender 线程） ----------
class Bridge:
    def __init__(self):
        self.jpeg=None
        self.images={}
        self.encoder_window=deque(maxlen=30)
        self.car=None
        self.last_gate=None
        self.odom_anchor = None
        self.reverse_scan = True
        self.amcl_at = -math.inf
        self.latest = {}          # 各源最新值（stash）
        self.counters = {}        # 各源计数（sender 线程折算 hz）
        self.sent_at = {}         # 节流时间戳
        self.last_hz_t = time.time()
        self.places = []
        self.map_session = None
        self.map_stamp = None     # /map 变化判定（变化才发，T10 节流口径）
        self.map_dirty = False
        self.amcl_seen = False    # 位姿源标注（诚实标注：真值栈用 odom）
        self._odom_logged = False
        self._first = {"map": True, "scan": True, "image": True}
        self.audit_total = 0
        self.audit_rejected = 0

    # --- 订阅回调 ---
    def on_amcl(self, msg):
        if not self.amcl_seen:
            log.info("位姿源切换：%s 首条收到（AMCL）", POSE_TOPIC)
        self.amcl_at=time.monotonic()
        self.amcl_seen = True
        self.latest["pose"] = self._pose_pack(msg)
        self.counters["pose"] = self.counters.get("pose", 0) + 1

    def on_odom(self, msg):
        m = self._pose_pack(msg, src="odom")
        if not all(math.isfinite(m[k]) for k in ("x","y","theta")):
            return
        elapsed=time.monotonic()-self.amcl_at
        if elapsed<1.0:
            # Remember the last paired map/odom pose for display only. Never
            # reset the car to START when SLAM briefly stops publishing.
            ref=self.latest.get("pose")
            if elapsed<.12 and ref and ref["src"]=="amcl":
                a=ref["theta"]-m["theta"]
                c,s=math.cos(a),math.sin(a)
                self.odom_anchor=(ref["x"]-c*m["x"]+s*m["y"],
                                  ref["y"]-s*m["x"]-c*m["y"],a)
            return
        self.amcl_seen=False
        if not self._odom_logged:
            log.info("位姿源：%s 首条收到（odom 回退）", ODOM_TOPIC)
            self._odom_logged = True
        if self.odom_anchor is None:
            if self.amcl_at != -math.inf:
                return  # no paired sample, keep the last pose until SLAM recovers
            self.odom_anchor=anchor(m["x"],m["y"],m["theta"])
        m["x"],m["y"],m["theta"],_=transform_origin(self.odom_anchor,
                                                    (m["x"],m["y"],m["theta"],0.))
        self.latest["pose"]=m
        self.counters["pose"] = self.counters.get("pose", 0) + 1

    @staticmethod
    def _pose_pack(msg, src="amcl"):
        q = msg.pose.pose.orientation
        return {"x": msg.pose.pose.position.x, "y": msg.pose.pose.position.y,
                "theta": 2.0 * math.atan2(q.z, q.w),
                "cov": float(msg.pose.covariance[0]), "src": src}

    def on_car(self,msg):
        # Read-only in external Agent mode. No second /cmd_vel publisher.
        code=int(msg.data)
        self.car=(time.monotonic(),code)

    def on_wheels(self,msg):
        # Only this firmware packs signed H1..H4 delta counts into /imu.
        if not (msg.orientation_covariance[0]==msg.linear_acceleration_covariance[0]==msg.angular_velocity_covariance[0]==-1):
            return
        values=(msg.linear_acceleration.x,msg.linear_acceleration.y,msg.angular_velocity.x,msg.angular_velocity.y)
        if all(math.isfinite(x) and abs(x)<=1000000 and int(x)==x for x in values):
            self.encoder_window.append((time.monotonic(),tuple(map(int,values))))

    def wheels(self):
        now=time.monotonic()
        samples=[v for t,v in self.encoder_window.copy() if now-t<=.20]
        return [sum(a) for a in zip(*samples)] if samples else None

    def on_vision(self,msg):
        try: ev=json.loads(msg.data)
        except (ValueError,TypeError): return
        if isinstance(ev,dict) and ev.get("type") in ("exec","report") and any(k in ev for k in ("answer","yolo","image_path","consistent")):
            payload={k:ev[k] for k in ("answer","yolo","image_path","consistent") if k in ev}
            self.on_plan_event(SimpleNamespace(data=json.dumps(dict(type="vision",**payload))))

    def on_places(self, msg):
        try:
            data = json.loads(msg.data)
            if isinstance(data, list) and all(isinstance(p, dict) and p.get("frame") == "map"
                    and isinstance(p.get("name"), str) and isinstance(p.get("aliases"), list)
                    and all(isinstance(a, str) for a in p["aliases"])
                    and all(math.isfinite(p[k]) for k in ("x", "y")) for p in data):
                self.places = data
        except (KeyError, TypeError, ValueError):
            self.places = []

    def on_map(self, msg):
        if self._first["map"]:
            self._first["map"] = False
            log.info("%s 首条收到：%dx%d @ %.3f m/格", MAP_TOPIC,
                     msg.info.width, msg.info.height, msg.info.resolution)
        if msg.info.width<=0 or msg.info.height<=0 or msg.info.resolution<=0 or len(msg.data)!=msg.info.width*msg.info.height: return
        load=getattr(msg.info, "map_load_time", None)
        if load and MAP_TOPIC=="/global_costmap/costmap" and (load.sec or load.nanosec):
            session=f"{load.sec}:{load.nanosec}"
            if session!=self.map_session:
                self.map_session=session
                self.map_stamp=None
                self.places=[]
                self.odom_anchor=None
                self.amcl_at=-math.inf
                self.amcl_seen=False
                for key in ("map","pose","survey_hits"):
                    self.latest.pop(key,None)
                    self.sent_at.pop(key,None)
        if (msg.header.stamp.sec, msg.header.stamp.nanosec) != self.map_stamp:
            self.map_stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            orientation=getattr(msg.info.origin,"orientation",None)
            yaw=2*math.atan2(orientation.z,orientation.w) if orientation else 0.0
            self.latest["map"] = {
                "session":self.map_session,
                "waiting":bool(self.map_session and all(v<0 for v in msg.data)),
                "yaw":yaw, "places":self.places,
                "width": msg.info.width, "height": msg.info.height,
                "resolution": float(msg.info.resolution),
                "origin": [msg.info.origin.position.x, msg.info.origin.position.y],
                "data": base64.b64encode(bytes([(b + 128) & 0xFF for b in msg.data])).decode()}
            self.map_dirty = True

    def on_hits(self, msg):
        try:
            points=json.loads(msg.data)
            if isinstance(points,list) and len(points)<=721 and all(
                    isinstance(p,list) and len(p)==3 and all(map(math.isfinite,p)) for p in points):
                self.latest["survey_hits"]=points
        except (TypeError,ValueError):
            pass

    def on_scan(self, msg):
        if self._first["scan"]:
            self._first["scan"] = False
            log.info("%s 首条收到：%d 束 · range_max=%.2f m", SCAN_TOPIC,
                     len(msg.ranges), msg.range_max)
        # Only the raw fallback is mirrored here. /survey/hits is already in map.
        reverse = SCAN_TOPIC == "/scan" and reverse_x3(msg, self.reverse_scan)
        ranges = msg.ranges[::-1] if reverse else msg.ranges
        self.latest["scan"] = {
            "reversed": reverse, "_received": time.monotonic(), "frame_id": getattr(getattr(msg,"header",None),"frame_id",""),
            "scan_time": float(getattr(msg,"scan_time",0.)),
            "range_min": float(getattr(msg,"range_min",.05)),
            "angle_min": float(msg.angle_min), "angle_increment": float(msg.angle_increment),
            "range_max": float(msg.range_max), "ranges": [float(r) if math.isfinite(r) else 0.0 for r in ranges]}
        self.counters["scan"] = self.counters.get("scan", 0) + 1

    def on_jpeg(self,msg):
        if 4<=len(msg.data)<=2000000:
            self.latest["image"]=memoryview(msg.data).tobytes()
            self.counters["image"]=self.counters.get("image",0)+1

    def on_image(self, msg):
        if self._first["image"]:
            self._first["image"] = False
            log.info("%s 首条收到：%dx%d %s", IMAGE_TOPIC, msg.width, msg.height, msg.encoding)
        self.latest["image"] = msg       # 编码挪到 sender 线程
        self.counters["image"] = self.counters.get("image", 0) + 1

    def on_plan_event(self, msg):
        try:
            ev = json.loads(msg.data)
        except (json.JSONDecodeError, AttributeError) as e:
            chain_append({"type": "chain_error", "bad": str(e)[:200],
                          "note": "plan_events 非 JSON"})
            log.warning("plan_events 非 JSON：%s", str(e)[:200])
            return
        if not isinstance(ev,dict): return
        ev = dict(ev)
        ev["type"] = ev.get("type", "unknown")
        if ev["type"] == "audit":
            self.audit_total += 1
            if not ev.get("ok", True):
                self.audit_rejected += 1
                log.warning("审计拒绝：%s · %s", json.dumps(ev.get("call", {}),
                            ensure_ascii=False)[:120], str(ev.get("reason", ""))[:200])
        ev.pop("image_url",None)
        ev.pop("token",None)
        path=approved_image(ev.get("image_path"))
        ev = chain_append(ev)            # 赋时＋单调＋落盘（单一时钟源）
        if path:
            key=secrets.token_hex(16)
            self.images[key]=str(path)
            if len(self.images)>100: self.images.pop(next(iter(self.images)),None)
            ev=dict(ev,image_url="/evidence/"+key)
        socketio.emit("plan_event", ev)
        socketio.emit("chain", ev)
        self.counters["events"] = self.counters.get("events", 0) + 1

    # --- sender 线程：节流＋编码＋上屏 ---
    def sender(self):
        try:
            import cv2
            import numpy as np
        except ImportError:
            cv2 = np = None
        previous = {}
        while True:
            t = time.time()
            if mode=="navigate":
                update_navigation_view(self, adapter.bus)
            # Only transmit a newly received sample. Repeating a cache hides dead sensors.
            for key,period in (("pose",0.1),("scan",0.2),("survey_hits",0.2)):
                raw=self.latest.get(key)
                if raw is not None and previous.get(key) is not raw and t-self.sent_at.get(key,0)>=period:
                    payload=scan_view(raw,previous.get(key)) if key=="scan" else raw
                    previous[key]=raw
                    self.sent_at[key]=t
                    socketio.emit(key,payload)
            # 地图：仅变化时发（低频，节流口径溯源：/map 变化才重发）
            current_map=self.latest.get("map")
            if current_map and self.map_dirty and t - self.sent_at.get("map", 0) >= 1.0:
                self.map_dirty = False
                self.sent_at["map"] = t
                socketio.emit("map", current_map)
            # 图像 ~2 Hz：编码在 sender 线程，绝不进回调
            if "image" in self.latest and previous.get("image") is not self.latest["image"] and t - self.sent_at.get("image", 0) >= 0.5:
                self.sent_at["image"] = t
                raw = self.latest["image"]
                previous["image"]=raw
                if isinstance(raw,bytes):
                    if raw.startswith(b"\xff\xd8") and raw.endswith(b"\xff\xd9"):
                        self.jpeg=(time.monotonic(),raw)
                        socketio.emit("image",{"src":"data:image/jpeg;base64,"+base64.b64encode(raw).decode(),
                                               "rotate":180 if os.getenv("CAM_ROTATE","180")=="180" else 0})
                elif cv2 is not None:
                    try:
                        frame = _decode(raw, cv2, np)
                        if frame is not None:
                            h, w = frame.shape[:2]
                            scale = min(1.0, 480.0 / max(w, h))
                            if scale < 1.0:
                                frame = cv2.resize(frame, (int(w * scale), int(h * scale)))
                            ok, buf = cv2.imencode(".jpg", frame,
                                                  [cv2.IMWRITE_JPEG_QUALITY, 65])
                            if ok:
                                self.jpeg=(time.monotonic(),buf.tobytes())
                                socketio.emit("image", {
                                    "src": "data:image/jpeg;base64," +
                                           base64.b64encode(buf.tobytes()).decode(),
                                    "w": frame.shape[1], "h": frame.shape[0],
                                    "stamp_sec": raw.header.stamp.sec +
                                                 raw.header.stamp.nanosec * 1e-9})
                    except Exception as e:  # 编码失败只留痕，不崩桥
                        chain_append({"type": "chain_error", "bad": str(e)[:200],
                                      "note": "image 编码失败"})
                        log.warning("image 编码失败：%s", str(e)[:200])
            # 健康度 1 Hz：桥自测口径（收到什么报什么，不估不编）
            if t - self.sent_at.get("health", 0) >= 1.0:
                self.sent_at["health"] = t
                window = max(1e-9, t - self.last_hz_t)
                counters,self.counters=self.counters,{}
                hz = {k: round(v / window, 2) for k, v in counters.items()}
                for key in ("pose","scan","image","events"): hz.setdefault(key,0)
                self.last_hz_t = t
                socketio.emit("health", {
                    "hz": hz,
                    "pose_src":self.latest.get("pose",{}).get("src","—"),
                    "audit_total": self.audit_total,
                    "audit_rejected": self.audit_rejected,
                    "chain_error": _chain_error_count})
            if t-self.sent_at.get("status",0)>=0.2:
                self.sent_at["status"]=t
                status=current()
                socketio.emit("rover_status",status)
                if status["live"]:
                    reason="STALE" if status.get("age",1)>.45 else status["reason"]
                    if reason!=self.last_gate:
                        before=self.last_gate
                        self.last_gate=reason
                        if reason not in ("READY","TIMEOUT","EXTERNAL") and (before or reason!="STALE"):
                            note="MCU · "+reason
                            if reason in ("FEEDBACK","ESTOP"):
                                note+="（锁存，整车断电重启解除）"
                            event("interlock",reason=reason,note=note)

            time.sleep(0.025)


bridge = Bridge()   # 模块级单例（纯数据＋方法，无 ROS 依赖）


def _decode(raw, cv2, np):
    """原始像素 → BGR ndarray；bayer 等不支持编码返回 None（诚实缺图，不编造）。"""
    enc = raw.encoding.lower()
    if enc in ("rgb8", "bgr8", "rgba8", "bgra8", "mono8"):
        arr = np.frombuffer(bytes(raw.data), dtype=np.uint8)
        if enc == "rgb8":
            return cv2.cvtColor(arr.reshape(raw.height, raw.width, 3), cv2.COLOR_RGB2BGR)
        if enc == "bgr8":
            return arr.reshape(raw.height, raw.width, 3).copy()
        if enc == "rgba8":
            return cv2.cvtColor(arr.reshape(raw.height, raw.width, 4), cv2.COLOR_RGBA2BGR)
        if enc == "bgra8":
            return cv2.cvtColor(arr.reshape(raw.height, raw.width, 4), cv2.COLOR_BGRA2BGR)
        return cv2.cvtColor(arr.reshape(raw.height, raw.width), cv2.COLOR_GRAY2BGR)
    return None


# Exactly one path may consume an instruction. A separate course Agent can own
# navigation, or the same process can provide audited single-step commands.
legacy_http=False
mode="offline"
adapter=None
car_halt=None
group=os.getenv("ROVER_GROUP","G14")
cam_topic=os.getenv("JPEG_TOPIC","/espRos/esp32camera")
replay_only=False
raw_camera=False
web_owner=None
web_lock=threading.RLock()

def current():
    s=adapter.status() if adapter else {"live":True,"reason":"EXTERNAL","local_estop":False}
    if adapter is None and bridge.car:
        at,code=bridge.car
        i=code&255
        s.update(status_code=code,reason=REASONS[i] if i<len(REASONS) else "UNKNOWN",
                 active=bool(code&256),four=bool(code&512),age=round(time.monotonic()-at,3))
    return dict(s,mode=mode,group=group,start=START,start_yaw=START_YAW,replay=replay_only,clearance=adapter.bus.clearance if mode=="survey" else s.get("clearance"),camera=IMAGE_TOPIC if raw_camera else cam_topic,
                encoder_200ms=bridge.wheels())

def event(kind,**fields):
    bridge.on_plan_event(SimpleNamespace(data=json.dumps(dict(type=kind,mode=mode,**fields),ensure_ascii=False)))

def public_error(exc):
    if isinstance(exc,ValueError) and not isinstance(exc,json.JSONDecodeError):
        return str(exc)[:160]
    return "翻译或通信失败，请检查 API 配置和 ROS 连接"

class DashboardControl:
    def __init__(self,bus,planner,core=None):
        self.bus=bus
        self.core=core or Controller(bus,planner)

    def status(self):
        return self.core.status()

    def stop(self,latch=False):
        # Control is stopped before disk I/O or UI work.
        result=self.core.stop(latch)
        if latch and pub_estop is not None:
            pub_estop.publish(String(data="STOP"))
        socketio.emit("clear_proposal")
        event("estop" if latch else "stop",note=result["result"])
        return result

    def propose(self,text,*,manual=False):
        if not isinstance(text,str) or not 0<len(text.strip())<=300:
            raise ValueError("请输入 1～300 字的单步指令")
        text=text.strip()
        if "停" in text or "stop" in text.lower() or text in ("别动","不要动","刹车"):
            return self.stop("急停" in text or "estop" in text.lower())
        socketio.emit("clear_proposal")
        event("instruction",text=text)
        try:
            data=self.core.propose(text,manual=manual)
        except Exception as e:
            reason=public_error(e)
            event("plan",tool_calls=[],loop=1)
            event("audit",call={"name":"motion","arguments":{}},ok=False,reason=reason)
            event("report",result="拒绝",report_parts={"结果":reason},loop_count=1)
            raise ValueError(reason) from None
        if "plan" not in data:
            event("stop",note=data["result"])
            return data
        call={"name":"motion","arguments":data["plan"]}
        event("plan",tool_calls=[call],loop=1)
        event("audit",ok=True,call=call,reason="单步参数通过，等待确认。执行时复核主控状态")
        return data

    def execute(self,token):
        with self.core.lock:
            pending=self.core.pending
            if not pending or pending[0]!=token: raise ValueError("提案已取消或失效")
            call={"name":"motion","arguments":vars(pending[1])}
        try:
            result=self.core.execute(token)
        except Exception as e:
            reason=public_error(e)
            event("exec",ok=False,call=call,reason=reason)
            event("report",result="中止",report_parts={"结果":reason},loop_count=1)
            raise ValueError(reason) from None
        note="已发送速度与结束零速，尚未验证实车位移" if self.bus.live else "模拟发送完成，未向实车发布"
        event("exec",ok=True,call=call,reason=note,frames=result["frames"])
        event("report",result="已下发" if self.bus.live else "模拟完成",
              report_parts={"结果":note,"证据":{"速度帧":result["frames"]},"局限":["未核实实际位移"]},loop_count=1)
        return result

def load_navigation_map(arena):
    payload=bytes(int(v)+128 for v in arena.display.flat)
    bridge.latest["map"]=dict(session=secrets.token_hex(8),yaw=0.,places=[],
        width=arena.size,height=arena.size,resolution=arena.res,origin=[0.,0.],data=base64.b64encode(payload).decode())


def update_navigation_view(view,bus):
    if bus.live:
        sweep=bus.sweep
        if sweep and sweep is not getattr(view,"nav_sweep",None):
            view.nav_sweep=sweep
            view.on_scan(sweep[1])
            view.latest["survey_hits"]=sweep[2].tolist() if sweep[2] is not None else []
        fix=bus.fix
        if not fix or fix is getattr(view,"nav_fix",None) or bus.fault:
            return
        view.nav_fix=fix
        x,y,a=fix[3]
    else:
        if time.monotonic()-getattr(view,"sim_at",0)<.1:
            return
        view.sim_at=time.monotonic()
        x,y,a=bus.position
    view.latest["pose"]=dict(x=x,y=y,theta=a,src="odom" if bus.live else "模拟")
    view.counters["pose"]=view.counters.get("pose",0)+1


@socketio.on("nav_preview")
def nav_preview(data):
    if mode!="navigate":
        return {"error":"未启用导航"}
    try:
        plan=adapter.core.preview(request.sid,data)
        event("instruction",text="导航预览 · "+plan["note"],path=plan["path"])
        event("audit",call={"name":"navigate","arguments":data},ok=True,reason="路径净空通过，等待确认")
        return plan
    except Exception as exc:
        event("audit",call={"name":"navigate","arguments":{}},ok=False,reason=public_error(exc))
        return {"error":public_error(exc)}


@socketio.on("nav_heartbeat")
def nav_heartbeat():
    if mode=="navigate":
        adapter.core.heartbeat(request.sid)


@socketio.on("nav_confirm")
def nav_confirm(data):
    if mode!="navigate" or not isinstance(data,dict):
        return
    try:
        result=adapter.core.follow(request.sid,data.get("token"))
        event("report",result=result,report_parts={"结果":result},loop_count=1)
    except Exception as exc:
        reason=public_error(exc)
        socketio.emit("notice",{"text":reason},to=request.sid)
        event("report",result="中止",report_parts={"结果":reason},loop_count=1)


@socketio.on("connect")
def on_connect(auth=None):
    if request.host.split(":")[0] not in ("127.0.0.1","localhost"):
        return False
    socketio.emit("rover_status",current(),to=request.sid)
    current_map=bridge.latest.get("map")
    if current_map:
        socketio.emit("map",current_map,to=request.sid)

@socketio.on("disconnect")
def on_disconnect(reason=None):
    global web_owner
    if mode=="navigate":
        with adapter.core.lock:
            if adapter.core.owner==request.sid:
                adapter.stop()
        return
    with web_lock:
        if adapter and web_owner==request.sid:
            web_owner=None
            adapter.stop()

@socketio.on("nl_instruction")
def on_nl_instruction(data):
    sid=request.sid
    text=data.get("text") if isinstance(data,dict) else None
    if not isinstance(text,str) or not 0<len(text.strip())<=300:
        socketio.emit("notice",{"text":"指令长度须为 1～300 字"},to=sid)
        return
    if mode=="navigate":
        if "停" in text or "stop" in text.lower():
            adapter.stop("急停" in text or "estop" in text.lower())
        return
    if mode=="observe":
        return
    if mode=="agent":
        if "急停" in text or "estop" in text.lower():
            return on_estop()
        event("instruction",text=text)
        pub_instruction.publish(String(data=text))
        return
    submit_step(sid,text,False)

@socketio.on("manual_step")
def manual_step(data):
    # This endpoint creates a proposal only. The server chooses both speeds.
    if mode in ("agent","navigate") or not adapter:
        socketio.emit("notice",{"text":"当前模式不提供底盘点动"},to=request.sid)
        return
    if (type(data)!=dict or set(data)!={"direction","ms"} or
            data["direction"] not in ("前进","后退","左移","右移","左转","右转") or
            type(data["ms"])!=int or data["ms"] not in (200,500,1000)):
        socketio.emit("notice",{"text":"无效的点动方向或时长"},to=request.sid)
        return
    submit_step(request.sid,f'{data["direction"]} {data["ms"]} 毫秒',True)

def submit_step(sid,text,manual):
    global web_owner
    with web_lock:
        web_owner=sid
    try:
        proposal=adapter.propose(text,manual=manual)
        with web_lock:
            if web_owner==sid and "token" in proposal:
                socketio.emit("proposal",dict(proposal,manual=manual),to=sid)
    except Exception as e:
        socketio.emit("notice",{"text":public_error(e)},to=sid)

@socketio.on("confirm_motion")
def confirm_motion(data):
    sid=request.sid
    if mode=="navigate" or not adapter or sid!=web_owner or not isinstance(data,dict): return
    try:
        adapter.execute(data.get("token"))
    except Exception as e:
        socketio.emit("notice",{"text":public_error(e)},to=sid)

@socketio.on("cancel_motion")
def cancel_motion(data=None):
    if adapter: adapter.stop()

@socketio.on("estop")
def on_estop(data=None):
    if mode=="observe": return
    if adapter:
        adapter.stop(True)
    else:
        car_halt.publish(Bool(data=True))
        pub_estop.publish(String(data="STOP"))
        event("estop",note="已向 Agent 和 MCU 发布急停请求")

@socketio.on("ui_event")
def on_ui_event(data):
    if not isinstance(data,dict): return
    if data.get("type") in ("online","offline") and data.get("panel") in ("pose","scan","map","image"):
        ev=chain_append(dict(type=data["type"],panel=data["panel"],mode=mode))
        socketio.emit("chain",ev)

def attach_ros(node):
    global pub_instruction,pub_estop,car_halt,String,Bool
    from std_msgs.msg import String,Bool,UInt32
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry,OccupancyGrid
    from sensor_msgs.msg import Image,CompressedImage,LaserScan,Imu
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
    q=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid,MAP_TOPIC,bridge.on_map,q)
    if MAP_TOPIC=="/global_costmap/costmap":
        node.create_subscription(String,"/mapping_places",bridge.on_places,q)
    if mode=="observe" and replay_only: return
    if mode in ("observe","survey"):
        node.create_subscription(String,"/survey/hits",bridge.on_hits,qos_profile_sensor_data)
    for cls,topic,cb in [(PoseWithCovarianceStamped,POSE_TOPIC,bridge.on_amcl),
                         (Odometry,ODOM_TOPIC,bridge.on_odom),(LaserScan,SCAN_TOPIC,bridge.on_scan),
                         (Image,IMAGE_TOPIC,bridge.on_image) if raw_camera else (CompressedImage,cam_topic,bridge.on_jpeg)]:
        node.create_subscription(cls,topic,cb,qos_profile_sensor_data)
    if mode=="observe":
        node.create_subscription(UInt32,"/car/status",bridge.on_car,qos_profile_sensor_data)
        return
    pub_estop=node.create_publisher(String,ESTOP_TOPIC,10)
    node.create_subscription(Imu,"/imu",bridge.on_wheels,qos_profile_sensor_data)
    if mode!="agent":
        node.create_subscription(String,EVENTS_TOPIC,bridge.on_vision,qos_profile_sensor_data)
    if mode=="agent":
        node.create_subscription(UInt32,"/car/status",bridge.on_car,qos_profile_sensor_data)
        node.create_subscription(String,EVENTS_TOPIC,bridge.on_plan_event,qos_profile_sensor_data)
        pub_instruction=node.create_publisher(String,INSTRUCTION_TOPIC,10)
        car_halt=node.create_publisher(Bool,"/car/estop",1)

def make_dashboard(controller,port):
    global adapter,mode,legacy_http
    from werkzeug.serving import make_server
    server=make_server("127.0.0.1",port,app,threaded=True)
    legacy_http=True
    mode=("live" if controller.bus.live else "sim")+("-offline" if controller.planner is offline else "-cloud")
    adapter=DashboardControl(controller.bus,controller.planner,controller)
    if controller.bus.live: attach_ros(controller.bus.node)
    socketio.start_background_task(bridge.sender)
    chain_append({"type":"bridge","note":mode})
    return server

def main():
    global mode,adapter,raw_camera,POSE_TOPIC,SCAN_TOPIC,replay_only
    p=argparse.ArgumentParser(allow_abbrev=False)
    add_scan_direction(p)
    p.add_argument("--navigate", type=Path, metavar="MAP_DIR", help="静态图导航，默认模拟")
    p.add_argument("--footprint", type=int, nargs=2, metavar=("R_MM","M_MM"))
    p.add_argument("--laser", type=float, nargs=4, metavar=("X_MM","Y_MM","Z_MM","YAW_DEG"))
    p.add_argument("--profile",default="preview",help="导航里程计校准文件，默认单位系数")
    p.add_argument("--replay-only",action="store_true",help="只接收地图和地点，隔离实时传感器")
    p.add_argument("--observe",action="store_true",help="只读建图看板")
    p.add_argument("--survey", nargs=2, type=int, metavar=("RADIUS_MM","MARGIN_MM"),
                   help="2 m 限域点动，配合 --live，填写外廓半径和停车余量")
    p.add_argument("--live",action="store_true",help="connect to ROS and publish to hardware")
    p.add_argument("--cloud",action="store_true",help="use compatible cloud API instead of offline grammar")
    p.add_argument("--agent",action="store_true",help="external course Agent owns ROS instructions, requires --live")
    p.add_argument("--raw",action="store_true",help="use /image_raw instead of compressed camera")
    p.add_argument("--mcp",action="store_true",help="serve MCP stdio and web on one shared controller")
    args=p.parse_args()
    bridge.reverse_scan=args.reverse_scan
    raw_camera=args.raw
    replay_only=args.replay_only
    if replay_only: args.observe=True
    if args.agent and (not args.live or args.cloud or args.mcp):
        p.error("--agent requires --live and owns the instruction path, omit --cloud and --mcp")
    mode="agent" if args.agent else ("live" if args.live else "sim")+("-cloud" if args.cloud else "-offline")
    if args.navigate:
        if (args.survey or args.agent or args.observe or args.cloud or not args.footprint
                or args.live and (not args.laser or SCAN_TOPIC!="/scan" or ODOM_TOPIC!="/odom")):
            p.error("导航需 --footprint R M，实车另需 --live --laser X Y Z A 和原始 /scan、/odom，不能混用其他模式")
        from route import Arena
        from survey import clearance_mm
        from map_tf import load_scales
        from navigation import Simulation, TrackingBus, Navigator
        try:
            arena=Arena(args.navigate,clearance_mm(*args.footprint))
            scales=(1.,1.,1.) if args.profile=="preview" else load_scales(args.profile)
            x,y,z,a=args.laser or (0.,0.,0.,0.)
            if not all(map(math.isfinite,(x,y,z,a))) or math.hypot(x,y)>args.footprint[0]:
                raise ValueError("请核对雷达外参及外廓半径")
            mount=(x/1000,y/1000,math.radians(a))
        except (KeyError,TypeError,ValueError,OSError) as exc:
            p.error(str(exc))
        os.environ.setdefault("ROVER_EVIDENCE_DIR",str(HERE.parents[1]/"photos_local"))
        mode="navigate"
        load_navigation_map(arena)
    elif args.footprint or args.laser or args.profile!="preview":
        p.error("--footprint、--laser、--profile 仅用于 --navigate")
    if args.survey:
        if not args.live or args.agent or args.observe or args.cloud or args.mcp:
            p.error("--survey 仅与 --live 离线点动配合使用")
        from survey import SurveyBus, clearance_mm, survey_plan
        try:
            clearance=clearance_mm(*args.survey)
        except ValueError as exc:
            p.error(str(exc))
        mode="survey"
        POSE_TOPIC,SCAN_TOPIC="/mapping_pose","/scan"
        if MAP_TOPIC!="/global_costmap/costmap":
            p.error("限域模式请取消 MAP_TOPIC 覆盖")
    if args.observe:
        if args.live or args.agent or args.cloud or args.mcp:
            p.error("--observe is read-only, omit control flags")
        mode="observe"
        POSE_TOPIC=os.getenv("POSE_TOPIC","/mapping_pose")
        SCAN_TOPIC=os.getenv("SCAN_TOPIC","/scan")
    from werkzeug.serving import make_server
    # Reserve the port before enabling any real publisher.
    server=make_server("127.0.0.1",BRIDGE_PORT,app,threaded=True)
    if args.observe or args.agent:
        import rclpy
        rclpy.init(args=[])
        node=rclpy.create_node("web_bridge")
        attach_ros(node)
        threading.Thread(target=rclpy.spin,args=(node,),daemon=True).start()
    elif args.navigate:
        bus=TrackingBus(arena,scales,mount,args.reverse_scan) if args.live else Simulation()
        adapter=DashboardControl(bus,offline,Navigator(bus,arena,emit=event))
        if args.live:
            from sensor_msgs.msg import CompressedImage,Image
            from rclpy.qos import qos_profile_sensor_data
            if args.raw:
                bus.node.create_subscription(Image,IMAGE_TOPIC,bridge.on_image,qos_profile_sensor_data)
            else:
                bus.node.create_subscription(CompressedImage,cam_topic,bridge.on_jpeg,qos_profile_sensor_data)
    elif args.survey:
        adapter=DashboardControl(SurveyBus(clearance),survey_plan)
        attach_ros(adapter.bus.node)
    else:
        adapter=DashboardControl(RosBus() if args.live else DryBus(),translate if args.cloud else offline)
        if args.live: attach_ros(adapter.bus.node)
    socketio.start_background_task(bridge.sender)
    chain_append({"type":"bridge","note":mode,"mode":mode})
    log.info("Dashboard http://127.0.0.1:%d/  mode=%s",BRIDGE_PORT,mode)
    try:
        if args.mcp:
            from gateway import main_mcp
            threading.Thread(target=server.serve_forever,daemon=True).start()
            main_mcp(adapter, emit=event)
        else:
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if adapter:
            try: adapter.core.stop()
            finally: adapter.bus.close()
        elif rclpy.ok():
            rclpy.shutdown()
        server.server_close()

if __name__=="__main__":
    main()
