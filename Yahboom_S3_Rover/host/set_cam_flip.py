#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""set_cam_flip.py —— 设置 WiFi 图传模块的画面翻转（TCP 8888 控制口）。

vflip=1 垂直翻转；mirror=1 水平镜像。两者都开 = 180° 旋转（修"画面倒置"）。
改完模块下一帧就生效，无需重启模块。

用法：
  python set_cam_flip.py               # 默认 180°（vflip=1, mirror=1）
  python set_cam_flip.py 10.197.238.131 1 0   # 只垂直翻转
  python set_cam_flip.py 10.197.238.131 0 0   # 关掉翻转（回到原始）
"""

import socket
import sys
import time

IP = sys.argv[1] if len(sys.argv) > 1 else "10.197.238.131"
VFLIP = sys.argv[2] if len(sys.argv) > 2 else "1"
MIRROR = sys.argv[3] if len(sys.argv) > 3 else "1"
PORT = 8888


def main():
    sk = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sk.settimeout(6)
    try:
        sk.connect((IP, PORT))
        sk.sendall(f"@vflip:{VFLIP}@".encode())
        time.sleep(0.3)
        sk.sendall(f"@mirror:{MIRROR}@".encode())
        time.sleep(0.3)
        print(f"OK: 已发送 @vflip:{VFLIP}@ @mirror:{MIRROR}@ 到 {IP}:{PORT}")
    except Exception as e:
        print(f"失败: {type(e).__name__}: {e}")
    finally:
        sk.close()


if __name__ == "__main__":
    main()
