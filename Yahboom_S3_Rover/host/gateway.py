#!/usr/bin/env python3
"""Run one trusted local gateway per robot. Live ROS access is opt-in."""
import argparse
import contextlib
import json
import os
import sys
import threading
import time
from pathlib import Path
from control import Controller, DryBus, RosBus, offline, translate

# MCP has no browser session; the navigator accepts this fixed owner id.
MCP_SID = "mcp"

def snapshot(c):
    at,data=getattr(c.bus,"jpg",(0,b""))
    if time.monotonic()-at>1.5 or not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9"):
        raise ValueError("没有新鲜 JPEG")
    return data

def nav_core(c):
    """Navigator when the controller drives a map (--navigate), else None."""
    core = getattr(c, "core", c)
    if callable(getattr(core, "preview", None)) and callable(getattr(core, "follow", None)):
        return core
    return None

def heartbeat(core, sid=MCP_SID, interval=.2):
    """Context manager: beat the navigator while a blocking MCP tool runs.

    A running leg requires a heartbeat every 0.8 s; the browser provides one
    for web clients, MCP provides its own. No-op without heartbeat support.
    """
    if not callable(getattr(core, "heartbeat", None)):
        return contextlib.nullcontext()
    stop = threading.Event()
    def loop():
        while not stop.wait(interval):
            try:
                core.heartbeat(sid)
            except Exception:
                return
    thread = threading.Thread(target=loop, daemon=True, name="mcp-heartbeat")
    @contextlib.contextmanager
    def running():
        thread.start()
        try:
            yield
        finally:
            stop.set()
    return running()

def make_mcp(c, emit=None, detector=None):
    from mcp.server.fastmcp import FastMCP, Image
    from detect import decode_jpeg, detections_to_dicts, make_detector
    server = FastMCP("yahboom-rover")
    nav = nav_core(c)
    if detector is None:
        try:
            detector = make_detector()
        except ValueError as exc:
            print(f"本地检测不可用：{exc}", file=sys.stderr, flush=True)
            detector = None
    elif detector == "unavailable":
        detector = None

    def note(exc):
        text = str(exc)[:160]
        if emit:
            emit("report", result="中止", report_parts={"结果": text}, loop_count=1)
        return text

    @server.tool()
    def propose(text:str)->dict:
        """Translate a single natural-language request. Show the proposal to the user and wait for approval."""
        return c.propose(text)

    @server.tool()
    def execute(token:str)->dict:
        """Send a previously approved proposal once within ten seconds. Never execute automatically."""
        with heartbeat(nav):
            return c.execute(token)

    @server.tool()
    def stop()->dict:
        """Cancel a proposal or movement immediately and publish zero velocity."""
        return c.stop()

    @server.tool()
    def emergency_stop()->dict:
        """Latch stop until physical inspection and MCU restart."""
        return c.stop(True)

    @server.tool()
    def status()->dict:
        """Read local mode, microcontroller inhibit reason and sensor summary."""
        return c.status()

    @server.tool()
    def camera_snapshot()->Image:
        """Return a fresh JPEG to the calling client only on an explicit image request."""
        return Image(data=snapshot(c),format="jpeg")

    @server.tool()
    def places()->dict:
        """List saved places and semantic targets (name/aliases/label plus map coordinates) usable as navigation destinations."""
        if nav is None:
            raise ValueError("未启用导航（请用 --navigate 启动）")
        return {"places":[{"name":p["name"],"aliases":p["aliases"],"x":p["x"],"y":p["y"]}
                          for p in nav.arena.labels],
                "semantics":[{"label":e["label"],"score":e["score"],"x":e["x"],"y":e["y"]}
                             for e in nav.arena.semantics]}

    @server.tool()
    def preview_route(place:str|None=None, semantic:str|None=None,
                      x:float|None=None, y:float|None=None)->dict:
        """Plan a route in the fixed 2 m map from the current pose. Returns a one-time token for navigate(). Never moves."""
        if nav is None:
            raise ValueError("未启用导航（请用 --navigate 启动）")
        if place is not None:
            data = {"place": place}
        elif semantic is not None:
            data = {"semantic": semantic}
        elif x is not None and y is not None:
            data = {"x": float(x), "y": float(y)}
        else:
            raise ValueError("请给出 place、semantic 或 x、y")
        try:
            plan = nav.preview(MCP_SID, data)
        except Exception as exc:
            raise ValueError(note(exc)) from None
        if emit:
            emit("instruction", text="MCP 导航预览 · "+plan["note"], path=plan["path"])
            emit("audit", call={"name": "navigate", "arguments": data}, ok=True,
                 reason="路径净空通过，等待确认")
        return {"token": plan["token"], "path": plan["path"], "note": plan["note"],
                "confirm_with": "navigate"}

    @server.tool()
    def navigate(token:str)->dict:
        """Confirm and follow a previewed route once. Blocks until arrival, fault or stop(). One client owns a route at a time."""
        if nav is None:
            raise ValueError("未启用导航（请用 --navigate 启动）")
        try:
            with heartbeat(nav):
                result = nav.follow(MCP_SID, token)
        except Exception as exc:
            raise ValueError(note(exc)) from None
        if emit:
            emit("report", result=result, report_parts={"结果": result}, loop_count=1)
        return {"result": result}

    @server.tool()
    def detect_objects()->dict:
        """Run the local detection model on the freshest camera frame. No cloud; without a model, available is False."""
        if detector is None:
            return {"available": False, "detections": [],
                    "note": "未配置本地检测模型（ROVER_DETECT_MODEL 或 models/yolov8n.onnx）"}
        jpeg = snapshot(c)
        frame = decode_jpeg(jpeg)
        if frame is None:
            raise ValueError("相机帧无法解码，检查相机流或图像编码")
        found = detections_to_dicts(detector.detect(frame))
        if emit:
            emit("vision", yolo=found)
        return {"available": True, "detections": found}

    return server

def main_mcp(c, emit=None, detector=None):
    make_mcp(c, emit=emit, detector=detector).run(transport="stdio")

def make_http(c,port):
    # The legacy CLI and Stage3 share one UI, one controller and one ROS node.
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"stage3/final"))
    import web_bridge
    return web_bridge.make_dashboard(c,port)

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--live",action="store_true",help="connect to ROS 2 and enable real publishing")
    ap.add_argument("--offline",action="store_true",help="strict Chinese test phrases, no cloud API")
    ap.add_argument("--port",type=int,default=8090)
    modes=ap.add_mutually_exclusive_group()
    modes.add_argument("--mcp",action="store_true")
    modes.add_argument("--demo",metavar="TEXT",help="simulate a complete command, never live")
    args=ap.parse_args()
    if args.demo and args.live:
        ap.error("--demo is simulation only")
    c=Controller(RosBus() if args.live else DryBus(),offline if args.offline else translate)
    try:
        if args.mcp:
            # ROS logging must never corrupt JSON-RPC on stdout.
            main_mcp(c)
        elif args.demo:
            proposal=c.propose(args.demo)
            print(json.dumps(proposal,ensure_ascii=False))
            if "token" in proposal:
                print(c.execute(proposal["token"]))
                print("last",c.bus.frames[-1])
        else:
            with make_http(c,args.port) as server:
                print(f"http://127.0.0.1:{server.server_port}/",file=sys.stderr,flush=True)
                server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            c.stop()
        finally:
            c.bus.close()
if __name__=="__main__":
    os.environ.setdefault("RCUTILS_LOGGING_USE_STDOUT","0")
    main()
