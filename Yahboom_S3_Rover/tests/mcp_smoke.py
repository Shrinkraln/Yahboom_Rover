"""Use an actual SDK stdio client. No cloud credentials or robot needed."""
import asyncio,sys,pathlib,json
from mcp import ClientSession,StdioServerParameters
from mcp.client.stdio import stdio_client

async def main():
    app=str(pathlib.Path(__file__).resolve().parents[1]/"host/gateway.py")
    params=StdioServerParameters(command=sys.executable,args=[app,"--mcp","--offline"])
    async with stdio_client(params) as streams,ClientSession(*streams) as client:
        await client.initialize()
        names={t.name for t in (await client.list_tools()).tools}
        assert names=={"propose","execute","stop","emergency_stop","status",
                       "camera_snapshot","places","preview_route","navigate","detect_objects"}
        async def call(name,**args):
            res=await client.call_tool(name,args)
            assert not res.isError,res
            return json.loads(res.content[0].text)
        p=await call("propose",text="左移 150 毫秒")
        assert p["plan"]["action"]=="left" and not p["live"]
        result=await call("execute",token=p["token"])
        assert result["frames"]>0
        await call("stop")
        await call("emergency_stop")
        assert (await call("status"))["local_estop"]
        det=await call("detect_objects")
        assert not det["available"]
        for tool,args in (("places",{}),("preview_route",{"x":.8,"y":1.}),
                          ("navigate",{"token":"nope"})):
            res=await client.call_tool(tool,args)
            assert res.isError and "未启用导航" in res.content[0].text,(tool,res)
        print("MCP stdio OK",sorted(names))
asyncio.run(main())
