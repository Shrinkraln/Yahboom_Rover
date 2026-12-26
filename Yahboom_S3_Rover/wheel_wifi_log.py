#!/usr/bin/env python3
"""亚博四轮 Wi-Fi 只读记录器。不会发布运动指令或清除锁存。

Ubuntu / ROS 2 Humble，先启动已有 micro-ROS Agent，使用系统 Python：
  source /opt/ros/humble/setup.bash
  /usr/bin/python3 wheel_wifi_log.py --domain 20
  /usr/bin/python3 wheel_wifi_log.py --duration 30
装了可选固件补丁后可单独接收 UDP，不需要 ROS：
  python3 wheel_wifi_log.py --udp-only
默认保存到 ~/rover_logs/，Ctrl+C 结束。时间为电脑接收时间。
旧固件的 /imu 是四路编码器增量，不能还原锁存瞬间的控制周期。
UDP 为局域网明文单向日志，无身份验证，可用 --ip 过滤来源。
"""
import argparse
import datetime as dt
import ipaddress
import json
import math
import os
from pathlib import Path
import re
import socket
import sys
import time

REASONS = ('READY','DISABLED','NO_LINK','NO_SCAN','BLIND','OBSTACLE','TIMEOUT',
           'INVALID','NEED_ZERO','RUN_LIMIT','ESTOP','FEEDBACK','OVERRUN')
WHEELS = {'M1':'左前','M2':'左后','M3':'右前','M4':'右后'}
CAUSES = {'SPEED_SPIKE':'原始轮速尖峰', 'LOW_OR_REVERSE':'沿指令方向的反馈持续过低或反向'}
FAULT = re.compile(
    r'wheel_fault trip_ms=(\d+) first=(M[1-4]) cause=(SPEED_SPIKE|LOW_OR_REVERSE) '
    r'dt_us=(\d+) low_ms=(\d+) ref_mm_s=(-?\d+) raw_mm_s=(-?\d+) filtered_mm_s=(-?\d+) '
    r'prior_pwm=(-?\d+(?:,-?\d+){3}) step_dH=(-?\d+(?:,-?\d+){3})'
    r'(?: stall_ms=(-?\d+(?:,-?\d+){3}) filt_mm_s=(-?\d+(?:,-?\d+){3}) '
    r'dH_400ms=(-?\d+(?:,-?\d+){3}) nz_400ms=(\d+(?:,\d+){3}))?')
BEACON = re.compile(r'wheel_status uptime_ms=(\d+) reason=([A-Z_]+)'
                    r'(?: dH=(-?\d+(?:,-?\d+){3}))?')


def decode(data):
    if len(data) > 384 or not data.isascii():
        return None
    line = data.decode('ascii').strip()
    m = BEACON.fullmatch(line)
    if m and m[2] in REASONS:
        item = dict(event='wheel_status', uptime_ms=int(m[1]), reason=m[2])
        if m[3]:
            item['dH'] = list(map(int, m[3].split(',')))
        return item
    m = FAULT.fullmatch(line)
    if not m:
        return None
    item = dict(event='wheel_fault', trip_ms=int(m[1]), first=m[2], position=WHEELS[m[2]],
                cause=m[3], dt_us=int(m[4]), low_ms=int(m[5]), ref_mm_s=int(m[6]),
                raw_mm_s=int(m[7]), filtered_mm_s=int(m[8]),
                prior_pwm=list(map(int,m[9].split(','))), step_dH=list(map(int,m[10].split(','))))
    if m[11]:
        item.update(stall_ms=list(map(int,m[11].split(','))),
                    filt_mm_s=list(map(int,m[12].split(','))),
                    dH_400ms=list(map(int,m[13].split(','))),
                    nz_400ms=list(map(int,m[14].split(','))))
    return item


def fault_hint(item):
    """Describe observed encoder activity, without inferring motor power or motion."""
    if item['cause'] == 'SPEED_SPIKE':
        return '原始轮速尖峰，核对采样间隔和触发轮的单周期编码器增量。'
    if 'nz_400ms' not in item:
        return '缺少四轮历史。step_dH 只覆盖触发周期，无法区分单轮和多轮低反馈。'
    first = item['first']
    wheel = int(first[1]) - 1
    nz, net = item['nz_400ms'], item['dH_400ms']
    if any(n > 40 or (n == 0 and d != 0) for n, d in zip(nz, net)):
        return '历史计数字段不一致，保留原始快照核查。'
    silent = [f'M{i+1}' for i, n in enumerate(nz) if not n]
    lines = []
    if not any(nz):
        lines.append('最近 40 个周期四路均无非零增量。核对各轮指令、驱动供电、机械阻力及编码器。')
    elif silent:
        lines.append('最近 40 个周期无非零增量的通道为 ' + '、'.join(silent) + '。')
    if nz[wheel]:
        if net[wheel] == 0:
            lines.append(f'{first} 有非零增量，正负抵消后净计数为零。')
        else:
            lines.append(f'{first} 有非零增量，核对低反馈期间的计数方向和速度。')
    elif len(silent) == 1:
        lines.append(f'优先检查 {first} 的编码器、接线、机械阻力和驱动输出。')
    near = [f'M{i+1}' for i, ms in enumerate(item['stall_ms']) if ms >= 350]
    if near:
        lines.append('低反馈累计至少 350 ms 的通道为 ' + '、'.join(near) + '。')
    return ''.join(lines)


class Recorder:
    def __init__(self, file):
        self.file = file
        self.start = time.monotonic()
        self.last_status = self.last_imu = self.last_udp = -math.inf
        self.code = None
        self.fault = None
        self.counts = [0]*4
        self.frames = 0
        self.no_imu = False
        self.seen_feedback = False

    def log(self, event, **fields):
        now = dt.datetime.now().astimezone().isoformat(timespec='milliseconds')
        row = dict(time=now, elapsed_ms=round((time.monotonic()-self.start)*1000),
                   event=event, **fields)
        print(json.dumps(row, ensure_ascii=False, allow_nan=False),file=self.file,flush=True)

    def status(self, msg):
        code = int(msg.data)
        index = code & 255
        reason = REASONS[index] if index < len(REASONS) else 'UNKNOWN'
        self.last_status = time.monotonic()
        self.log('status', code=code, reason=reason, active=bool(code&256), four=bool(code&512))
        if code != self.code:
            print(f'/car/status {code} {reason}  PWM非零={int(bool(code&256))}', flush=True)
            if reason == 'FEEDBACK':
                self.seen_feedback = True
                print('已锁存。当前编码器增量不能确定故障轮，详细原因以 wheel_fault 快照为准。',flush=True)
        self.code = code

    def imu(self, msg):
        if not (msg.orientation_covariance[0] == msg.angular_velocity_covariance[0]
                == msg.linear_acceleration_covariance[0] == -1):
            if not self.no_imu:
                print('忽略非本车编码器格式的 /imu。',flush=True)
                self.no_imu = True
            return
        a, w = msg.linear_acceleration, msg.angular_velocity
        raw = (a.x,a.y,w.x,w.y)
        if not all(math.isfinite(v) and abs(v)<=1000000 and int(v)==v for v in raw):
            return
        ticks = list(map(int,raw))
        t = msg.header.stamp
        self.log('encoder', stamp_ns=t.sec*1000000000+t.nanosec, delta=ticks)
        self.last_imu = time.monotonic()
        self.frames += 1
        self.counts = [v+d for v,d in zip(self.counts,ticks)]

    def cmd(self, msg):
        v = (msg.linear.x,msg.linear.y,msg.angular.z)
        if all(map(math.isfinite,v)):
            self.log('cmd_vel',vx=v[0],vy=v[1],wz=v[2])

    def packet(self, data, ip):
        item = decode(data)
        if item is None:
            return
        if self.last_udp == -math.inf:
            print(f'收到 {ip} 的 Wi-Fi 诊断包。',flush=True)
        self.last_udp = time.monotonic()
        self.log(**item, source=ip)
        if item['event'] == 'wheel_status':
            counts = item.get('dH', '未上报')
            print(f"UDP {ip} {item['reason']}  开机 {item['uptime_ms']} ms  "
                  f"本次信标 M1~M4 净增量={counts}", flush=True)
        if item['event']=='wheel_fault' and (ip,item)!=self.fault:
            self.fault = (ip,item)
            # A spike trips before target calculation. Zero in this field is a sentinel.
            ref = item['ref_mm_s'] if item['cause']=='LOW_OR_REVERSE' else '未计算'
            print(f"wheel_fault {item['first']} {item['position']}  {item['cause']} "
                  f"{CAUSES[item['cause']]}  触发时刻={item['trip_ms']} ms（开机后）\n"
                  f"目标/原始/滤波={ref}/{item['raw_mm_s']}/{item['filtered_mm_s']} mm/s"
                  f"  低反馈={item['low_ms']} ms  采样={item['dt_us']} μs\n"
                  f"prior_pwm={item['prior_pwm']}  step_dH={item['step_dH']}",flush=True)
            if 'stall_ms' in item:
                print(f"M1~M4 堵转累计={item['stall_ms']} ms  滤波轮速={item['filt_mm_s']} mm/s\n"
                      f"近 400ms 计数合计={item['dH_400ms']}  非零周期数={item['nz_400ms']}",flush=True)
            print(fault_hint(item), flush=True)

    def report(self, ros, udp):
        now = time.monotonic()
        parts = []
        if ros:
            parts.append('状态有更新' if now-self.last_status<1 else '未收到近期 /car/status')
            parts.append(f'编码器 {self.frames} 帧，M1~M4 净增量 {self.counts}'
                         if self.frames else '本时段无编码器帧')
            self.frames, self.counts = 0, [0]*4
        if udp:
            parts.append('UDP 在线' if now-self.last_udp<7 else '未见近期 UDP（原固件正常）')
        print(' | '.join(parts),flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--domain',type=int,default=os.getenv('ROS_DOMAIN_ID') or '20',help='ROS 域，默认沿用环境或 20')
    parser.add_argument('--duration',type=float,default=0,help='秒，默认持续记录')
    parser.add_argument('--out',type=Path,default=Path.home()/'rover_logs',help='日志目录')
    parser.add_argument('--ip',type=ipaddress.IPv4Address,help='只接收此车的 UDP 来源 IP')
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--udp-only',action='store_true',help='只接收可选补丁的 UDP 10001')
    mode.add_argument('--ros-only',action='store_true',help='只订阅 ROS，不打开 UDP 端口')
    args=parser.parse_args()
    if not math.isfinite(args.duration) or args.duration<0:
        parser.error('时长应为非负数')
    node = sock = None
    if not args.udp_only:
        os.environ['ROS_DOMAIN_ID']=str(args.domain)
        try:
            import rclpy
            from rclpy.qos import qos_profile_sensor_data
            from std_msgs.msg import UInt32
            from geometry_msgs.msg import Twist
            from sensor_msgs.msg import Imu
        except ImportError as exc:
            raise SystemExit(f'ROS 环境不可用 ({exc})。先 source /opt/ros/humble/setup.bash，再用 /usr/bin/python3 运行。仅补丁固件可用 --udp-only。')
        rclpy.init(args=[])
        node=rclpy.create_node('wheel_wifi_log_'+str(os.getpid()),enable_rosout=False,
                               start_parameter_services=False)
    if not args.ros_only:
        try:
            sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
            sock.bind(('0.0.0.0',10001))
            sock.setblocking(False)
        except OSError as exc:
            if sock:
                sock.close()
            sock=None
            if not node:
                raise SystemExit(f'UDP 10001 不可用，检查是否已启动记录器。{exc}')
            print(f'UDP 10001 不可用，继续记录 ROS。{exc}',file=sys.stderr)
    args.out.mkdir(exist_ok=True,parents=True)
    path=args.out/('wheel_'+dt.datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.jsonl')
    with path.open('x',encoding='utf8') as f:
        rec=Recorder(f)
        rec.log('start',domain=args.domain if node else None,udp=bool(sock),order=WHEELS)
        print('只读日志',path,'，按 Ctrl+C 结束。',flush=True)
        if node:
            print('ROS_DOMAIN_ID =',args.domain,flush=True)
            for cls,topic,cb in ((UInt32,'/car/status',rec.status),(Imu,'/imu',rec.imu),
                                 (Twist,'/cmd_vel',rec.cmd)):
                node.create_subscription(cls,topic,cb,qos_profile_sensor_data)
        if sock:
            print('监听 UDP 10001（可选固件补丁）',flush=True)
        report=rec.start+3
        try:
            while not args.duration or time.monotonic()-rec.start<args.duration:
                if node:
                    if not rclpy.ok():
                        break
                    rclpy.spin_once(node,timeout_sec=.04)
                else:
                    time.sleep(.04)
                if sock:
                    for _ in range(24):
                        try:
                            data,(ip,_)=sock.recvfrom(512)
                        except BlockingIOError:
                            break
                        if not args.ip or str(args.ip)==ip:
                            rec.packet(data,ip)
                if time.monotonic()>=report:
                    rec.report(bool(node),bool(sock))
                    report=time.monotonic()+3
        except KeyboardInterrupt:
            pass
        except Exception:
            if not node or rclpy.ok():
                raise
        finally:
            rec.log('end',feedback_seen=rec.seen_feedback,udp_snapshot_seen=bool(rec.fault))
            if sock:
                sock.close()
            if node:
                node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
            print('日志已保存',path,flush=True)


if __name__=='__main__':
    main()
