#!/usr/bin/env python3
"""相机实时画面 HTTP/MJPEG 服务（WSL 里跑，浏览器打开 http://localhost:8080/）。

订阅 /espRos/esp32camera (sensor_msgs/CompressedImage, best_effort, domain 20)，
在服务端做 180° 旋转（相机模块当前 vflip=1/mirror=1，原始 JPEG 是倒的）后
以 multipart/x-mixed-replace 推给浏览器。

用法(WSL, 需 source ROS):
  python3 cam_mjpeg_server.py [--port 8080] [--rotate 180|0]
路由:
  /          实时画面页面
  /stream    MJPEG 流
  /snapshot 和 /snapshot.jpg  最新一帧 JPEG
  /stats     JSON 统计
"""
import argparse
import json
import os
import select
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage

os.environ.setdefault('ROS_DOMAIN_ID', '20')
TOPIC = os.getenv('JPEG_TOPIC', '/espRos/esp32camera')


class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.cond = threading.Condition(self.lock)
        self.seq = 0
        self.jpeg = None          # 已旋转、可直接给浏览器的 JPEG 字节
        self.raw_frames = 0       # 收到的原始帧数
        self.bad_frames = 0       # 解码失败丢弃的帧
        self.t0 = time.time()
        self.last_ts = 0.0
        self.width = self.height = 0
        self.sizes = []
        self.clients = 0          # 当前 /stream 连接数（浏览器关闭后应及时回落 0）


STATE = State()
ROTATE = 180
JPEG_QUALITY = 85


class CamNode(Node):
    def __init__(self):
        super().__init__('cam_mjpeg_bridge')
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(CompressedImage, TOPIC, self.cb, qos)

    def cb(self, msg):
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        try:
            img = cv2.imdecode(raw, cv2.IMREAD_COLOR) if raw.size else None
        except cv2.error:
            img = None
        with STATE.lock:
            STATE.raw_frames += 1
            if img is None:
                STATE.bad_frames += 1
                return
            if ROTATE == 180:
                img = cv2.rotate(img, cv2.ROTATE_180)
            ok, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY])
            if not ok:
                STATE.bad_frames += 1
                return
            STATE.height, STATE.width = img.shape[:2]
            STATE.jpeg = buf.tobytes()
            STATE.seq += 1
            STATE.last_ts = time.time()
            STATE.sizes.append(len(STATE.jpeg))
            if len(STATE.sizes) > 200:
                del STATE.sizes[:100]
            STATE.cond.notify_all()


INDEX_HTML = """<!doctype html>
<html lang="zh"><head><meta charset="utf-8"><title>ESP32 相机实时画面</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
  html,body{margin:0;height:100%;background:#111;color:#ddd;font-family:system-ui,sans-serif}
  .wrap{min-height:100%;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:10px;padding:12px;box-sizing:border-box}
  img{max-width:min(96vw,960px);max-height:78vh;width:auto;height:auto;border-radius:8px;background:#000;image-rendering:auto}
  #st{font-size:14px;color:#9a9a9a}
  b{color:#7fd1ff}
</style></head><body><div class="wrap">
  <img id="cam" src="/stream" alt="camera stream">
  <div id="st">连接中…</div>
</div>
<script>
async function tick(){
  try{
    const r = await fetch('/stats', {cache:'no-store'}); const s = await r.json();
    document.getElementById('st').innerHTML =
      `帧号 <b>${s.seq}</b> · 平均 <b>${s.fps.toFixed(2)}</b> fps · 最近帧 <b>${s.last_age_s.toFixed(2)}</b> s 前 · ` +
      `有效 ${s.good} / 原始 ${s.raw}（丢弃 ${s.bad}）· 画面 ${s.width}×${s.height}`;
    if(s.last_age_s > 5){ document.getElementById('cam').src = '/stream?t=' + Date.now(); }
  }catch(e){ document.getElementById('st').textContent = '状态获取失败: ' + e; }
}
setInterval(tick, 1000); tick();
</script></body></html>
"""


def peer_closed(conn):
    """非阻塞探测 TCP 对端是否已关闭（浏览器关标签/退出进程）。"""
    try:
        r, _, _ = select.select([conn], [], [], 0)
        if not r:
            return False
        data = conn.recv(1, socket.MSG_PEEK)
        return data == b''            # EOF：对端发了 FIN
    except (OSError, ValueError):
        return True


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, fmt, *args):
        pass

    def _send(self, code, ctype, body):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split('?')[0]
        if path == '/':
            self._send(200, 'text/html; charset=utf-8', INDEX_HTML.encode('utf-8'))
        elif path == '/stats':
            with STATE.lock:
                el = max(time.time() - STATE.t0, 1e-6)
                s = {
                    'seq': STATE.seq,
                    'fps': STATE.raw_frames / el,
                    'raw': STATE.raw_frames,
                    'good': STATE.seq,
                    'bad': STATE.bad_frames,
                    'last_age_s': (time.time() - STATE.last_ts) if STATE.last_ts else 999.0,
                    'width': STATE.width, 'height': STATE.height,
                    'avg_kb': round(sum(STATE.sizes) / len(STATE.sizes) / 1024, 1) if STATE.sizes else 0,
                    'clients': STATE.clients,
                }
            self._send(200, 'application/json',
                       json.dumps(s).encode('utf-8'))
        elif path in ('/snapshot', '/snapshot.jpg'):
            with STATE.lock:
                jpeg = STATE.jpeg
                if path == '/snapshot.jpg' and time.time() - STATE.last_ts > 2:
                    jpeg = None
            if jpeg is None:
                self._send(503, 'text/plain', b'no fresh camera frame')
            else:
                self._send(200, 'image/jpeg', jpeg)
        elif path == '/stream':
            boundary = b'frame'
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=' + boundary.decode())
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Pragma', 'no-cache')
            self.send_header('Connection', 'close')
            self.end_headers()
            # 写超时 + 主动探测对端关闭：浏览器关标签/关进程后线程 0.2s 内退出，
            # 不会因 TCP 发送缓冲未满而残留僵尸流线程。
            try:
                self.connection.settimeout(5.0)
            except OSError:
                pass
            with STATE.lock:
                STATE.clients += 1
            last = -1
            try:
                while not peer_closed(self.connection):
                    with STATE.cond:
                        if STATE.seq == last:
                            STATE.cond.wait(timeout=0.2)
                        if STATE.seq == last or STATE.jpeg is None:
                            continue
                        seq, jpeg = STATE.seq, STATE.jpeg
                    last = seq
                    head = (b'--' + boundary + b'\r\nContent-Type: image/jpeg\r\n'
                            b'Content-Length: ' + str(len(jpeg)).encode() + b'\r\n\r\n')
                    self.wfile.write(head + jpeg + b'\r\n')
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError,
                    socket.timeout, OSError):
                pass
            finally:
                with STATE.lock:
                    STATE.clients -= 1
        else:
            self._send(404, 'text/plain', b'not found')


def main():
    global ROTATE
    ap = argparse.ArgumentParser()
    ap.add_argument('--bind', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--rotate', type=int, choices=[0, 180], default=180,
                    help='服务端旋转角度：模块 vflip+mirror=1 时用 180（默认）')
    args = ap.parse_args()
    ROTATE = args.rotate

    srv = ThreadingHTTPServer((args.bind, args.port), Handler)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f'[cam_mjpeg_server] http://{args.bind}:{args.port}/  topic={TOPIC} rotate={ROTATE}', flush=True)

    rclpy.init()
    node = CamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
