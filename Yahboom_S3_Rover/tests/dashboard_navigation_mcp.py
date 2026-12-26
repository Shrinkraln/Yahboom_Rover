"""Test MCP navigation against one process: map, places, preview, follow, detection.

Simulation only, no ROS and no robot. Mirrors dashboard_mcp.py conventions.
"""
import asyncio, json, os, pathlib, socket, sys, tempfile, urllib.request
from mcp import ClientSession,StdioServerParameters
from mcp.client.stdio import stdio_client

TOOLS = {"propose","execute","stop","emergency_stop","status","camera_snapshot",
         "places","preview_route","navigate","detect_objects"}

async def test():
    root=pathlib.Path(__file__).resolve().parents[1]
    app=root/"stage3/final/web_bridge.py"
    sys.path.insert(0,str(root/"host"))
    import numpy as np
    from costmap import snapshot, mark
    with socket.socket() as sock:
        sock.bind(("127.0.0.1",0))
        port=sock.getsockname()[1]
    with tempfile.TemporaryDirectory() as d:
        folder=pathlib.Path(d)/"map"
        folder.mkdir()
        grid=np.zeros((40,40),dtype=np.int8)
        grid[:18,25]=100
        snapshot(folder,grid,(0.,0.,0.,.05))
        mark(folder,"近点",.8,1.,["A"],.25)
        from semantic import write_semantic
        write_semantic(folder,[dict(label="bottle",score=.9,x=.8,y=.9,count=2,
                                    stamp_s=100.,source="grid")])
        env=dict(os.environ,BRIDGE_PORT=str(port),CHAIN_PATH=d+"/chain.jsonl",LOG_DIR=d,
                 ROVER_DETECT_STUB="person 0.9 0.1 0.1 0.4 0.6")
        params=StdioServerParameters(command=sys.executable,
            args=[str(app),"--navigate",str(folder),"--footprint","200","50","--mcp"],env=env)
        async with stdio_client(params) as streams,ClientSession(*streams) as c:
            await c.initialize()
            tools=await c.list_tools()
            assert {t.name for t in tools.tools}==TOOLS,{t.name for t in tools.tools}
            async def call(name,**params):
                r=await c.call_tool(name,params)
                assert not r.isError,(name,r)
                return json.loads(r.content[0].text)
            places=await call("places")
            assert [p["name"] for p in places["places"]]==["近点"]
            assert places["places"][0]["aliases"]==["A"]
            assert places["semantics"]==[{"label":"bottle","score":.9,"x":.8,"y":.9}]
            assert (await c.call_tool("preview_route",{"place":"A"})).isError
            plan=await call("preview_route",x=.8,y=1.)
            assert abs(plan["path"][-1][1]-1.0)<1e-6
            result=await asyncio.wait_for(call("navigate",token=plan["token"]),60)
            assert "到达" in result["result"],result
            det=await call("detect_objects")
            assert det["available"] and det["detections"][0]["label"]=="person",det
            st=await call("status")
            assert st["clearance"]==.25 and not st["live"]
            assert abs(st["pose"][0]-.8)<1e-6 and abs(st["pose"][1]-1.0)<.05,st  # 导航后位姿已更新
            # A second follow of the same token must fail; a fresh preview works.
            err=await c.call_tool("navigate",{"token":plan["token"]})
            assert err.isError
            assert (await c.call_tool("preview_route",{"semantic":"bottle"})).isError
            sem=await call("preview_route",text="去(0.8,0.9)点转圈")
            assert "confirm_with" in sem and abs(sem["path"][-1][1]-.9)<1e-6,sem
            opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
            with opener.open(f"http://127.0.0.1:{port}/chain.jsonl",timeout=3) as f:
                raw=f.read().decode()
            types=[json.loads(x)["type"] for x in raw.splitlines()]
            assert "vision" in types and "report" in types and "audit" in types,types
            print("MCP navigation chain OK")

if __name__=="__main__":
    asyncio.run(test())
