#!/usr/bin/env python3
"""Run one trusted local gateway per robot. Live ROS access is opt-in."""
import argparse
import json
import os
import sys
import time
from pathlib import Path
from control import Controller, DryBus, RosBus, offline, translate

def snapshot(c):
    at,data=getattr(c.bus,"jpg",(0,b""))
    if time.monotonic()-at>1.5 or not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9"):
        raise ValueError("没有新鲜 JPEG")
    return data

def main_mcp(c):
    from mcp.server.fastmcp import FastMCP,Image
    server=FastMCP("yahboom-rover")

    @server.tool()
    def propose(text:str)->dict:
        """Translate a single natural-language request. Show the proposal to the user and wait for approval."""
        return c.propose(text)

    @server.tool()
    def execute(token:str)->dict:
        """Send a previously approved proposal once within ten seconds. Never execute automatically."""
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

    server.run(transport="stdio")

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
