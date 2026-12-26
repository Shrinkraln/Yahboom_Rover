"""Natural-language client (route A): agent loop, confirm gate and e2e orchestration."""
import asyncio
import json
import os
import pathlib
import socket
import sys
import tempfile
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "tools"))
try:
    import nl_agent
    from nl_agent import Agent, mcp_schema, parse_tool_calls
except ImportError:
    nl_agent = None


def tool(name, description, schema=None):
    return NS(name=name, description=description,
              inputSchema=schema or {"type": "object", "properties": {}})


def result(text, is_error=False):
    return NS(content=[NS(text=text)], isError=is_error)


class FakeSession:
    def __init__(self, tools=None):
        self.tools = tools or [tool("status", "读状态"), tool("navigate", "执行路线")]
        self.calls = []

    async def list_tools(self):
        return NS(tools=self.tools)

    async def call_tool(self, name, arguments):
        self.calls.append((name, arguments))
        return result(f"ok:{name}")


def scripted(*steps):
    """Planner that replays a fixed sequence, then a plain answer."""
    state = {"i": 0}

    async def planner(messages, schemas):
        i = state["i"]
        state["i"] += 1
        if i < len(steps):
            return steps[i]
        return {"content": "完成", "tool_calls": []}
    return planner


@unittest.skipUnless(nl_agent is not None, "mcp SDK 不可用")
class AgentLoopTest(unittest.TestCase):
    def test_schema_and_parse(self):
        s = mcp_schema(tool("preview_route", "规划路线",
                            {"type": "object", "properties": {"x": {"type": "number"}}}))
        self.assertEqual(s["function"]["name"], "preview_route")
        self.assertEqual(s["function"]["parameters"]["properties"]["x"]["type"], "number")
        msg = {"tool_calls": [{"id": "1", "function": {"name": "a", "arguments": '{"x":1}'}}]}
        self.assertEqual(parse_tool_calls(msg), [{"id": "1", "name": "a", "arguments": {"x": 1}}])
        with self.assertRaises(ValueError):
            parse_tool_calls({"tool_calls": [{"function": {"name": "a", "arguments": "{"}}]})
        with self.assertRaises(ValueError):
            parse_tool_calls({"tool_calls": [{"function": {"name": "", "arguments": "{}"}}]})

    def test_plain_answer_and_steps_cap(self):
        async def go():
            session = FakeSession()
            agent = Agent(session, scripted(), lambda *a: True, steps=2)
            out = await agent.run("你好")
            self.assertEqual(out["answer"], "完成")
            self.assertEqual(len(out["transcript"]), 1)  # only the answer row
            # Steps cap: planner keeps returning tool calls.
            async def never(messages, schemas):
                return {"content": None, "tool_calls": [
                    {"id": "x", "name": "status", "arguments": {}}]}
            agent = Agent(session, never, lambda *a: True, steps=2)
            out = await agent.run("循环")
            self.assertIn("步数上限", out["answer"])
        asyncio.run(go())

    def test_motion_confirm_deny(self):
        async def go():
            session = FakeSession()

            async def confirm(name, arguments):
                return False
            agent = Agent(session, scripted({"content": None, "tool_calls": [
                {"id": "m", "name": "navigate", "arguments": {"token": "t"}}]}), confirm, steps=3)
            out = await agent.run("去近点")
            self.assertTrue(out["cancelled"])
            self.assertIn("未获人工确认", out["transcript"][0]["result"])
            self.assertEqual(session.calls, [])      # 车辆未收到任何调用
            # 放行后同一次规划才会真正到达服务端
            agent = Agent(session, scripted({"content": None, "tool_calls": [
                {"id": "m", "name": "navigate", "arguments": {"token": "t"}}]}),
                lambda *a: True, steps=3)
            out = await agent.run("去近点")
            self.assertFalse(out["cancelled"])
            self.assertEqual(session.calls, [("navigate", {"token": "t"})])
        asyncio.run(go())

    def test_unknown_tool_and_error_feedback(self):
        async def go():
            session = FakeSession()
            plan = scripted({"content": None, "tool_calls": [
                {"id": "1", "name": "fly", "arguments": {}}]})
            agent = Agent(session, plan, lambda *a: True, steps=3)
            out = await agent.run("起飞")
            self.assertIn("没有 fly 这个工具", out["transcript"][0]["result"])
            self.assertEqual(session.calls, [])
        asyncio.run(go())


@unittest.skipUnless(nl_agent is not None, "mcp SDK 不可用")
class E2ETest(unittest.TestCase):
    def test_natural_language_to_arrival(self):
        asyncio.run(self._run())

    async def _run(self):
        root = pathlib.Path(__file__).resolve().parents[1]
        app = root / "stage3/final/web_bridge.py"
        sys.path.insert(0, str(root / "host"))
        import numpy as np
        from costmap import snapshot, mark
        from mcp import ClientSession, StdioServerParameters
        from mcp.client.stdio import stdio_client
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        with tempfile.TemporaryDirectory() as d:
            folder = pathlib.Path(d) / "map"
            folder.mkdir()
            grid = np.zeros((40, 40), dtype=np.int8)
            grid[:18, 25] = 100
            snapshot(folder, grid, (0., 0., 0., .05))
            mark(folder, "近点", .8, 1., ["A"], .25)
            env = dict(os.environ, BRIDGE_PORT=str(port), CHAIN_PATH=d + "/chain.jsonl", LOG_DIR=d)
            params = StdioServerParameters(command=sys.executable,
                args=[str(app), "--navigate", str(folder), "--footprint", "200", "50", "--mcp"], env=env)
            async with stdio_client(params) as streams, ClientSession(*streams) as session:
                await session.initialize()
                state = {"token": None}

                def extract(messages):
                    if state["token"]:
                        return
                    for m in messages:
                        if m.get("role") == "tool":
                            try:
                                state["token"] = json.loads(m["content"])["token"]
                            except (KeyError, TypeError, ValueError):
                                pass

                async def planner(messages, schemas):
                    extract(messages)
                    if any(m.get("role") == "tool" and "到达" in str(m.get("content"))
                           for m in messages):
                        return {"content": "已到达近点，任务完成", "tool_calls": []}
                    if not state["token"]:
                        for m in messages:
                            if m.get("role") == "tool" and "places" in json.dumps(m.get("content")):
                                return {"content": None, "tool_calls": [
                                    {"id": "p", "name": "preview_route",
                                     "arguments": {"place": "A"}}]}
                        return {"content": None, "tool_calls": [
                            {"id": "q", "name": "places", "arguments": {}}]}
                    return {"content": None, "tool_calls": [
                        {"id": "n", "name": "navigate", "arguments": {"token": state["token"]}}]}

                async def confirm(name, arguments):
                    return True
                agent = Agent(session, planner, confirm, steps=6)
                out = await agent.run("去近点")
                self.assertFalse(out["cancelled"])
                navigate = [t for t in out["transcript"] if t.get("name") == "navigate"]
                self.assertTrue(navigate, out["transcript"])
                self.assertIn("到达", navigate[0]["result"])
                print("NL route A e2e OK:", out["answer"])


if __name__ == "__main__":
    unittest.main()
