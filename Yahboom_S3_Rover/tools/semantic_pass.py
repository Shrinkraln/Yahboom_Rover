#!/usr/bin/env python3
"""语义采集记录器（只观察，不控制车辆）。

雷达先建图、相机再识别的工作流：本脚本连上 MCP 服务端（导航模式），周期性读取
车位姿与本地检测结果，逐行写入 jsonl。车辆由操作员手动点动/转动（或用看板），
脚本不发送任何运动指令。采集后用 host/semantic.py build 投影聚合出 semantic.json。

用法（模拟）：
  .venv/bin/python tools/semantic_pass.py --out 采集.jsonl --frames 20 \\
      --server .venv/bin/python stage3/final/web_bridge.py \\
      --navigate 地图目录 --footprint 200 50 --mcp
实车在 --server 的末尾追加 --live --laser X Y Z A，并先配好 ROVER_DETECT_MODEL。
注意：--server 必须是最后一个参数，其后全部转交服务端。
"""
import argparse
import asyncio
import json
import os
import sys
import time
from pathlib import Path

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client


def parse_result(call):
    """MCP 工具结果 → 文本或 None（出错）。"""
    if call.isError:
        return None
    text = " ".join(getattr(c, "text", "") for c in call.content if getattr(c, "text", None))
    try:
        return json.loads(text)
    except ValueError:
        return None


async def record(params, out, interval, frames):
    async with stdio_client(params) as streams, ClientSession(*streams) as session:
        await session.initialize()
        samples = 0
        with out.open("a", encoding="utf8") as f:
            start = time.time()
            while not frames or samples < frames:
                stamp = time.time()
                status = parse_result(await session.call_tool("status", {}))
                det = parse_result(await session.call_tool("detect_objects", {}))
                pose = status.get("pose") if isinstance(status, dict) else None
                available = isinstance(det, dict) and det.get("available")
                detections = det.get("detections", []) if isinstance(det, dict) else []
                if pose is not None and available and detections:
                    row = {"stamp_s": stamp, "pose": pose, "detections": detections}
                    f.write(json.dumps(row, ensure_ascii=False) + "\n")
                    f.flush()
                    samples += 1
                    print(f"[{samples}] pose=({pose[0]:.2f}, {pose[1]:.2f}, "
                          f"{pose[2]:.2f}) 检测 {[d['label'] for d in detections]}", flush=True)
                else:
                    why = ("无位姿" if pose is None else
                           ("检测不可用（未配置模型）" if not available else "本帧无检测结果"))
                    print(f"[跳过 {samples}] {why}", flush=True)
                await asyncio.sleep(max(.05, interval-(time.time()-stamp)))
        print(f"已记录 {samples} 个样本到 {out}。用 host/semantic.py 投影聚合。", flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--out", type=Path, default=Path("semantic_pass.jsonl"), help="样本输出文件")
    p.add_argument("--interval", type=float, default=.8, help="采样间隔（秒）")
    p.add_argument("--frames", type=int, default=0, help="采集样本数，0 表示持续到 Ctrl+C")
    p.add_argument("--server", nargs=argparse.REMAINDER, metavar=("CMD", "ARG"), required=True,
                   help="MCP 服务端启动命令（导航模式）。必须是最后一个参数，其后全部转交服务端")
    args = p.parse_args()
    params = StdioServerParameters(command=args.server[0], args=args.server[1:], env=dict(os.environ))
    try:
        asyncio.run(record(params, args.out, args.interval, args.frames))
    except KeyboardInterrupt:
        print("\n已停止。", flush=True)


if __name__ == "__main__":
    main()
