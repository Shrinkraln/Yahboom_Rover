"""Test MCP and the dashboard against one process without ROS or a connected robot."""
import asyncio, json, os, pathlib, socket, sys, tempfile, urllib.request
from mcp import ClientSession,StdioServerParameters
from mcp.client.stdio import stdio_client

async def test():
    app=pathlib.Path(__file__).resolve().parents[1]/"stage3/final/web_bridge.py"
    with socket.socket() as sock:
        sock.bind(("127.0.0.1",0))
        port=sock.getsockname()[1]
    with tempfile.TemporaryDirectory() as d:
        env=dict(os.environ,BRIDGE_PORT=str(port),CHAIN_PATH=d+"/chain.jsonl",LOG_DIR=d)
        params=StdioServerParameters(command=sys.executable,args=[str(app),"--mcp"],env=env)
        async with stdio_client(params) as streams,ClientSession(*streams) as c:
            await c.initialize()
            tools=await c.list_tools()
            assert {t.name for t in tools.tools}=={
                "propose","execute","stop","emergency_stop","status",
                "camera_snapshot","places","preview_route","navigate","detect_objects"}
            async def call(name,**params):
                r=await c.call_tool(name,params)
                assert not r.isError,r
                return json.loads(r.content[0].text)
            p=await call("propose",text="左移 150 毫秒")
            assert not p["live"]
            assert (await call("execute",token=p["token"]))["frames"]>0
            await call("emergency_stop")
            assert (await call("status"))["local_estop"]
            det=await call("detect_objects")
            assert not det["available"] and det["detections"]==[]
            for tool,params in (("places",{}),("preview_route",{"x":.8,"y":1.}),
                                ("navigate",{"token":"nope"})):
                r=await c.call_tool(tool,params)
                assert r.isError and "未启用导航" in r.content[0].text,(tool,r)
            opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
            with opener.open(f'http://127.0.0.1:{port}/chain.jsonl',timeout=3) as f:
                raw=f.read().decode()
            assert p["token"] not in raw
            assert [json.loads(x)["type"] for x in raw.splitlines()]==[
                "bridge","instruction","plan","audit","exec","report","estop"]
            print("MCP + dashboard chain OK")
if __name__=="__main__":
    asyncio.run(test())
