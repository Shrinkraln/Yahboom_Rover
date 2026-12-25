#!/usr/bin/env python3
"""Ubuntu / ESP32-S3 只读串口记录。Python 3 标准库，不使用 ROS，不打开电机。
用法  python3 rover_capture.py [串口] [--seconds 90] [--esp-ip 小车IPv4]
默认不发网络探测。只读取本机 UDP 端口表、无线接口统计及指定的串口。
"""
import argparse
import collections
import datetime as dt
import fcntl
import glob
import ipaddress
import os
from pathlib import Path
import re
import select
import shutil
import subprocess
import sys
import termios
import threading
import time

ANSI = re.compile(r'\x1b\[[0-?]*[ -/]*[@-~]')
MCU = re.compile(r'\b[IEWDV]\s*\((\d+)\)\s+')
MASK = re.compile(r'(?i)\b(?:password|passwd|pwd|ssid|api[_ -]?key|authorization|bearer|psk|token)\b|(?:sta:|wifi:)\s*connected to |sk-[A-Za-z0-9_-]{10,}')
MAC = re.compile(r'(?i)\b(?:[a-f0-9]{2}:){5}[a-f0-9]{2}\b')
STATES = 'READY DISABLED NO_LINK NO_SCAN BLIND OBSTACLE TIMEOUT INVALID NEED_ZERO RUN_LIMIT ESTOP FEEDBACK OVERRUN'.split()

def clean(text):
    text = ANSI.sub('',text)
    text = ''.join(c for c in text if c.isprintable() or c=='\t').strip()
    if MASK.search(text):
        return '[疑似含网络名称或凭据，已隐藏整行]'
    return MAC.sub('[MAC]',text)

def ports():
    names = sorted(glob.glob('/dev/ttyUSB*')+glob.glob('/dev/ttyACM*'))
    return names or sorted(glob.glob('/dev/serial/by-id/*'))

def port_busy(fd):
    # Other readers can consume part of the serial stream. Check our own user's processes.
    dev = os.fstat(fd).st_rdev
    for f in glob.iglob('/proc/[0-9]*/fd/[0-9]*'):
        pid = int(f.split('/')[2])
        if pid == os.getpid(): continue
        try:
            if os.stat(f).st_rdev==dev and os.path.realpath(f).startswith('/dev/'):
                return pid
        except OSError:
            continue
    return None

def open_port(path,baud):
    fd = os.open(path,os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        if not os.isatty(fd): raise ValueError('指定路径不是串口')
        fcntl.flock(fd,fcntl.LOCK_EX|fcntl.LOCK_NB)
        pid = port_busy(fd)
        if pid: raise ValueError(f'串口已被 PID {pid} 打开，请先关闭原有 monitor 或串口助手。')
        original = termios.tcgetattr(fd)
        cfg = termios.tcgetattr(fd)
        speed = getattr(termios,'B'+str(baud),None)
        if speed is None: raise ValueError('系统不支持该波特率')
        cfg[0]=cfg[1]=cfg[3]=0
        cfg[2]=termios.CLOCAL | termios.CREAD | termios.CS8
        cfg[4]=cfg[5]=speed
        cfg[6][termios.VMIN]=1
        cfg[6][termios.VTIME]=0
        # Do not send bytes, toggle RTS/DTR, or flush any unread boot messages.
        termios.tcsetattr(fd,termios.TCSANOW,cfg)
        return fd,original
    except BaseException:
        os.close(fd)
        raise

def linux_net(port):
    sockets=[]
    readable=False
    for name in ('udp','udp6'):
        try:
            rows=Path('/proc/net',name).read_text().splitlines()[1:]
            readable=True
        except OSError: continue
        for line in rows:
            fields=line.split()
            if len(fields)<10 or fields[1].split(':')[-1].upper()!=f'{port:04X}': continue
            try:
                rx=int(fields[4].split(':')[1],16)
                sockets.append(f'{name}(inode={fields[9]},rxq={rx},drops={fields[-1]})')
            except (IndexError,ValueError): sockets.append(name)
    wifi=[]
    try:
        for line in Path('/proc/net/wireless').read_text().splitlines()[2:]:
            if ':' not in line: continue
            iface,values=line.split(':',1)
            vals=values.split()
            if len(vals)>=3:
                wifi.append(f'{iface.strip()}(link={vals[1]},level={vals[2]})')
    except OSError: pass
    udp=','.join(sockets) or ('UNBOUND' if readable else 'UNKNOWN')
    return f'local_udp{port}={udp} pc_wifi={",".join(wifi) or "N/A"}'

def network(args,emit,stop):
    enabled=args.esp_ip and shutil.which('ping')
    if args.esp_ip and not enabled: emit('NET','ping 命令不可用，仅采集本机统计')
    while not stop.is_set():
        start=time.monotonic()
        info=linux_net(args.udp)
        if enabled:
            try:
                proc=subprocess.run(['ping','-n','-c','1','-W','1',str(args.esp_ip)],
                    capture_output=True,text=True,timeout=1.6,env=dict(os.environ,LC_ALL='C'))
                latency=re.search(r'time([=<][0-9.]+)\s*ms',proc.stdout)
                ping=('reply'+latency[1]+'ms') if latency else ('reply' if proc.returncode==0 else 'no_reply' if proc.returncode==1 else 'error')
            except (subprocess.TimeoutExpired,OSError): ping='unavailable'
            info+=' esp_icmp='+ping
        if not stop.is_set(): emit('NET',info)
        stop.wait(max(.05,1-(time.monotonic()-start)))

class Stats:
    def __init__(self):
        self.n=collections.Counter()
        self.started=None
        self.lost=None
        self.previous=None
        self.up=[]
        self.down=[]
        self.last_state=None
    def line(self,s):
        self.n['uart_lines']+=1
        m=MCU.search(s)
        t=int(m[1]) if m else None
        if t is not None:
            if self.previous is not None and self.previous-t>1000:
                self.n['clock_back']+=1
                self.started=self.lost=self.last_state=None
            self.previous=t
        if re.search(r'ESP-ROM:|rst:0x|boot:0x|Brownout|Guru Meditation|Rebooting\.\.\.',s,re.I):
            self.n['boot_or_fault_lines']+=1
        if re.search(r'retry to connect to the AP|connect to the AP fail|STA_DISCONNECTED|wifi.*disconnect|wifi:state:\s*run\s*->',s,re.I):
            self.n['wifi_hint_lines']+=1
        if re.search(r'got ip:|sta ip:',s,re.I): self.n['ip_lines']+=1
        if 'ROS:' in s and '/s3_esp32 online' in s:
            self.n['online']+=1
            self.started=t
            self.last_state=None
            if self.lost is not None and t is not None and t>=self.lost:
                self.down.append(t-self.lost)
            self.lost=None
        if 'ROS:' in s and 'init failed' in s: self.n['ros_init_failed']+=1
        m=re.search(r'wheel_diag:\s+([A-Z_]+)',s)
        r=re.search(r'rover:\s+state=(\d+)\s',s)
        state=m[1] if m else STATES[int(r[1])] if r and int(r[1])<len(STATES) else None
        if state and state!=self.last_state:
            self.last_state=state
            self.n['state_'+state]+=1
            if state=='NO_LINK':
                self.lost=t
                if self.started is not None and t is not None and t>=self.started:
                    self.up.append(t-self.started)
                self.started=None
            else: self.lost=None
        if 'X3:' in s:
            self.n['x3_lines']+=1
            if 'sectors_ok=0' in s: self.n['x3_incomplete']+=1
    def summary(self):
        yield ' '.join(f'{k}={v}' for k,v in sorted(self.n.items())) or 'uart_lines=0'
        yield 'online_to_NO_LINK_ms='+str(self.up)
        yield 'NO_LINK_to_online_ms='+str(self.down)
        if not self.n['uart_lines']:
            yield '没有收到串口数据，请检查设备、波特率和串口占用。'
        if self.up:
            yield f'完整在线区间 {len(self.up)} 次，均值 {sum(self.up)/len(self.up)/1000:.3f} s，约 4 s 的区间 {sum(3700<=x<=4600 for x in self.up)} 次。'
        yield '时间差按 MCU 日志毫秒计算。WiFi 提示行数不等于断线次数，UDP 绑定不证明 Agent 正常响应。'

def run(args):
    path=args.port
    if not path:
        found=ports()
        if len(found)!=1:
            raise ValueError('请指定一个小车串口，如 python3 rover_capture.py /dev/ttyUSB0 。当前发现 '+str(found))
        path=found[0]
    fd,original=open_port(path,args.baud)
    stop=threading.Event()
    try:
        stamp=dt.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        output=Path(f'rover_{stamp}.log').resolve()
        with output.open('x',encoding='utf-8',buffering=1) as f:
            output.chmod(0o600)
            lock=threading.Lock()
            stats=Stats()
            begin=time.monotonic()
            def emit(tag,msg):
                with lock:
                    now=dt.datetime.now().astimezone().isoformat(timespec='milliseconds')
                    elapsed=time.monotonic()-begin
                    f.write(f'{now} +{elapsed:.3f} [{tag}] {msg}\n')
                    if tag!='NET': print(f'[{tag}] {msg}',flush=True)
            print('记录到',output,flush=True)
            emit('START',f'{os.path.basename(path)} {args.baud} 8N1 seconds={args.seconds} udp={args.udp} icmp={bool(args.esp_ip)}')
            thread=threading.Thread(target=network,args=(args,emit,stop),daemon=True)
            thread.start()
            buf=bytearray()
            def record(raw):
                line=clean(raw.decode('utf-8',errors='replace'))
                if line:
                    stats.line(line)
                    emit('UART',line)
            try:
                while True:
                    remaining=args.seconds-(time.monotonic()-begin)
                    if remaining<=0: break
                    if not select.select([fd],[],[],min(.25,remaining))[0]: continue
                    try: data=os.read(fd,8192)
                    except BlockingIOError: continue
                    if not data:
                        emit('WARN','串口设备已断开')
                        break
                    buf.extend(data)
                    while b'\n' in buf:
                        raw,_,buf=buf.partition(b'\n')
                        record(raw)
                    if len(buf)>65536:
                        emit('WARN','异常超长行，检查波特率')
                        buf.clear()
            except KeyboardInterrupt: emit('END','用户提前结束')
            except OSError as err: emit('WARN',f'串口读取异常 {err}')
            finally:
                stop.set()
                thread.join(timeout=3)
                if buf: record(buf)
                for line in stats.summary(): emit('SUMMARY',line)
        print('完成。检查隐私信息后发送这个文件：',output)
    finally:
        stop.set()
        try: termios.tcsetattr(fd,termios.TCSANOW,original)
        except (OSError,termios.error): pass
        os.close(fd)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('port',nargs='?',help='省略时自动选择唯一的 ttyUSB 或 ttyACM 设备')
    p.add_argument('--seconds',type=int,default=90)
    p.add_argument('--baud',type=int,default=115200)
    p.add_argument('--udp',type=int,default=9999,help='本机 Agent UDP 端口')
    p.add_argument('--esp-ip',type=ipaddress.IPv4Address,help='可选，小车局域网 IPv4，每秒一次 ICMP 回显检测')
    args=p.parse_args()
    if not 1<=args.seconds<=86400 or not 1<=args.udp<=65535 or args.baud<=0:
        p.error('请检查采集时间、端口和波特率')
    if args.esp_ip and (not args.esp_ip.is_private or args.esp_ip.is_loopback or args.esp_ip.is_multicast or args.esp_ip.is_reserved or args.esp_ip.is_unspecified):
        p.error('请使用小车的局域网 IPv4 地址')
    try: run(args)
    except PermissionError as e:
        sys.exit(f'没有访问权限 {e}。请检查串口所属组及当前目录写权限。')
    except (OSError,ValueError,termios.error) as e:
        sys.exit(f'无法记录 {e}。请退出 idf.py monitor、VS Code 串口监视器等占用程序。')

if __name__=='__main__': main()
