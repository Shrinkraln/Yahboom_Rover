#!/usr/bin/env python3
"""导航模式将原始坐标任务送给 MCP 预览，确认后执行一次。
其他控制模式保留原有工具编排。用法见 docs/NAVIGATION.md。
"""
import argparse
import asyncio
import inspect
import json
import math
import os
import sys
import urllib.parse
import urllib.request
from pathlib import Path

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

MOTION = ("execute", "navigate")
SYSTEM = """你是 2 m × 2 m 场地里一台四轮麦克纳姆小车的地面操作员。左下角是地图原点，
车心起点 (0.8, 0.8) m。你只能通过给定工具了解现场和控制车辆，不知道的信息用工具查，
禁止编造坐标、状态或检测结果。

规则：
1. 导航任务使用原文解析，禁止推断、修改或补全用户未给出的坐标。
2. 单步点动（前后左右、转向、毫秒时长）：用 propose(text) 提出，同样需要人工确认后
   才能 execute(token)。不要自行组合成多步路径。
3. 观察环境：detect_objects() 做本地目标检测，camera_snapshot() 取图，
   status() 读主控保护状态。
4. 工具报错时按报错信息调整；涉及移动的操作被拒绝或失败时立即停止，不要反复重试。
5. 任务完成后用一句话总结结果。"""


class NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


def strict_loads(text):
    def obj(pairs):
        if len(pairs) != len(dict(pairs)):
            raise ValueError("重复字段")
        return dict(pairs)
    return json.loads(text, object_pairs_hook=obj)


def parse_tool_calls(message):
    """把模型消息规范化为 [{"id","name","arguments"}]；参数 JSON 损坏时抛 ValueError。"""
    out = []
    for call in message.get("tool_calls") or []:
        fn = call.get("function") or {}
        name = fn.get("name")
        if not isinstance(name, str) or not name.strip():
            raise ValueError("模型返回了空工具名")
        try:
            args = strict_loads(fn.get("arguments") or "{}")
        except (ValueError, TypeError) as exc:
            raise ValueError(f"工具 {name} 的参数不是合法 JSON：{exc}") from None
        if not isinstance(args, dict):
            raise ValueError(f"工具 {name} 的参数应为对象")
        out.append({"id": call.get("id"), "name": name, "arguments": args})
    return out


def chat(base, model, key, messages, tool_schemas):
    """一次 OpenAI 兼容 /chat/completions 调用 → {"content","tool_calls"} 规范消息。"""
    u = urllib.parse.urlparse(base.rstrip("/"))
    if u.scheme != "https" or not u.hostname or u.username or u.password or u.fragment or u.query:
        raise ValueError("ROVER_API_BASE 需指定 HTTPS API 根地址")
    body = {"model": model, "messages": messages,
            "tools": tool_schemas, "tool_choice": "auto"}
    req = urllib.request.Request(base.rstrip("/")+"/chat/completions",
        json.dumps(body).encode(),
        {"Authorization": "Bearer "+key, "Content-Type": "application/json"})
    with urllib.request.build_opener(NoRedirect).open(req, timeout=30) as response:
        raw = response.read(65537)
    if len(raw) > 65536:
        raise ValueError("模型响应过长")
    message = json.loads(raw)["choices"][0]["message"]
    return dict(content=message.get("content"),
                tool_calls=parse_tool_calls(message))


def mcp_schema(tool):
    return {"type": "function", "function": {
        "name": tool.name,
        "description": tool.description or tool.name,
        "parameters": getattr(tool, "inputSchema", None) or {"type": "object", "properties": {}}}}


class Agent:
    """一次会话：加载工具 → 循环（模型规划 → 调用/确认 → 回喂结果）。"""

    def __init__(self, session, planner, confirm, steps=12):
        self.session, self.planner, self.confirm, self.steps = session, planner, confirm, steps
        self.schemas, self.transcript = [], []

    async def _fetch_tools(self):
        tools = await self.session.list_tools()
        self.schemas = [mcp_schema(t) for t in tools.tools]
        self.names = {t.name for t in tools.tools}

    async def call(self, name, arguments):
        """调用 MCP 工具并把结果压成纯文本（图像内容替换为占位）。"""
        try:
            result = await self.session.call_tool(name, arguments)
        except Exception as exc:
            return f"工具调用失败：{exc}"[:400]
        parts = []
        for part in result.content:
            text = getattr(part, "text", None)
            if text is not None:
                parts.append(text)
            elif getattr(part, "type", None) == "image":
                parts.append("[JPEG 图像，无法在纯文本中展示]")
        body = " ".join(parts)[:2000]
        return ("工具报错：" + body if result.isError else body) or "（工具无输出）"

    async def coordinate_task(self,text):
        def finish(answer,cancelled=False):
            return dict(answer=answer,cancelled=cancelled,transcript=self.transcript)
        if text.strip().lower() in ("急停","紧急停止","estop","停","停止","停车","stop"):
            tool = "emergency_stop" if text.strip().lower() in ("急停","紧急停止","estop") else "stop"
            return finish(await self.call(tool,{}))
        reply = await self.call("preview_route",{"text":text})
        self.transcript.append(dict(name="preview_route", result=reply))
        try:
            plan = json.loads(reply)
            token, note = plan["token"], plan["note"]
        except (TypeError, ValueError, KeyError):
            return finish(reply,True)
        approved = self.confirm("navigate",{"预览":note})
        if inspect.isawaitable(approved):
            approved = await approved
        if not approved:
            await self.call("stop",{})
            return finish("已取消",True)
        answer = await self.call("navigate",{"token":token})
        self.transcript.append(dict(name="navigate", result=answer))
        return finish(answer)

    async def run(self, text):
        await self._fetch_tools()
        if "preview_route" in self.names:
            try:
                state = json.loads(await self.call("status",{}))
            except ValueError:
                return dict(answer="无法核对运行模式",cancelled=True,transcript=[])
            if "nav" in state:
                return await self.coordinate_task(text)
        messages = [{"role": "system", "content": SYSTEM},
                    {"role": "user", "content": text}]
        answer, cancelled = None, False
        for _ in range(self.steps):
            message = self.planner(messages, self.schemas)
            if inspect.isawaitable(message):
                message = await message
            content = message.get("content")
            calls = message.get("tool_calls") or []
            messages.append({"role": "assistant", "content": content,
                             "tool_calls": [{"id": c["id"], "type": "function",
                                             "function": {"name": c["name"],
                                                          "arguments": json.dumps(c["arguments"], ensure_ascii=False)}}
                                            for c in calls] if calls else None})
            if not calls:
                answer = content
                break
            for call in calls:
                name, arguments = call["name"], call["arguments"]
                if name not in self.names:
                    result = f"没有 {name} 这个工具，可用工具见工具列表。"
                elif name in MOTION:
                    allowed = self.confirm(name, arguments)
                    if inspect.isawaitable(allowed):
                        allowed = await allowed
                    if not allowed:
                        result = "未获人工确认，已拒绝该操作。请停止移动类计划或改用其他方式。"
                        cancelled = True
                    else:
                        result = await self.call(name, arguments)
                        print(f"[tool] {name}({json.dumps(arguments, ensure_ascii=False)}) -> "
                              f"{result[:120]}{'…' if len(result) > 120 else ''}", flush=True)
                else:
                    result = await self.call(name, arguments)
                    print(f"[tool] {name}({json.dumps(arguments, ensure_ascii=False)}) -> "
                          f"{result[:120]}{'…' if len(result) > 120 else ''}", flush=True)
                self.transcript.append({"name": name, "arguments": arguments, "result": result})
                messages.append({"role": "tool", "tool_call_id": call["id"], "content": result})
                if cancelled:
                    break
            if cancelled:
                break
        else:
            answer = "达到规划步数上限，已停止。"
        self.transcript.append({"answer": answer})
        return dict(answer=answer, cancelled=cancelled, transcript=self.transcript)


async def confirm_terminal(name, arguments):
    print(f"\n模型计划调用 {name}{json.dumps(arguments, ensure_ascii=False)}", flush=True)
    print("该操作会使车辆移动。请现场核对后确认。", flush=True)
    answer = input("确认执行？[y/N] ")
    return answer.strip().lower() in ("y", "yes", "是")


async def run_session(params, text, yes, steps, key, base, model):
    async with stdio_client(params) as streams, ClientSession(*streams) as session:
        await session.initialize()

        def planner(messages, schemas):
            return chat(base, model, key, messages, schemas)

        async def confirm(name, arguments):
            if yes:
                return True
            return await confirm_terminal(name, arguments)

        agent = Agent(session, planner, confirm, steps)
        result = await agent.run(text)
        print("\n模型结论：", result["answer"], flush=True)
        if result["cancelled"]:
            print("（移动操作被拒绝，车辆未收到指令）", flush=True)
        return result


async def interact(params, yes, steps, key, base, model):
    """保持同一服务端会话跨多行输入，路线 token 不会因换行丢失。"""
    async with stdio_client(params) as streams, ClientSession(*streams) as session:
        await session.initialize()

        def planner(messages, schemas):
            return chat(base, model, key, messages, schemas)

        async def confirm(name, arguments):
            if yes:
                return True
            return await confirm_terminal(name, arguments)

        async def estop():
            # 急停不依赖模型规划，直接走确定路径。
            try:
                result = await session.call_tool("emergency_stop", {})
                text = " ".join(getattr(c, "text", "") for c in result.content) or "已锁定急停"
            except Exception as exc:
                text = f"急停调用失败：{exc}"
            print("\n" + text[:200], flush=True)

        print("自然语言导航客户端（路线 A）。输入指令，空行退出。移动类工具需人工确认。", flush=True)
        while True:
            try:
                text = input("> ").strip()
            except (EOFError, KeyboardInterrupt):
                print()
                return
            if not text:
                return
            if any(w in text for w in ("急停", "estop", "紧急停止")):
                await estop()
                continue
            agent = Agent(session, planner, confirm, steps)
            result = await agent.run(text)
            print("\n模型结论：", result["answer"], flush=True)
            if result["cancelled"]:
                print("（移动操作被拒绝，车辆未收到指令）", flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--prompt", help="只执行一句自然语言后退出")
    p.add_argument("--yes", action="store_true", help="跳过移动类工具的人工确认（谨慎，仅受控环境）")
    p.add_argument("--steps", type=int, default=12, help="模型规划步数上限")
    p.add_argument("--server", nargs=argparse.REMAINDER, metavar=("CMD", "ARG"), required=True,
                   help="MCP 服务端启动命令，如 --server .venv/bin/python stage3/final/web_bridge.py --mcp。"
                        "必须是最后一个参数，其后全部转交服务端")
    args = p.parse_args()
    base = os.getenv("ROVER_API_BASE", "https://api.openai.com/v1")
    model = os.getenv("ROVER_MODEL")
    key = os.environ.get("ROVER_API_KEY") or os.environ.get("OPENAI_API_KEY")
    if (not model or not key) and "--navigate" not in args.server:
        p.error("需要 ROVER_API_BASE、ROVER_MODEL 和 ROVER_API_KEY 环境变量")
    params = StdioServerParameters(command=args.server[0], args=args.server[1:], env=dict(os.environ))
    if not args.yes and not sys.stdin.isatty():
        p.error("非交互终端必须显式 --yes 才会执行移动类工具（确认现场安全后使用）")
    if args.prompt:
        asyncio.run(run_session(params, args.prompt, args.yes, args.steps, key, base, model))
        return
    asyncio.run(interact(params, args.yes, args.steps, key, base, model))


if __name__ == "__main__":
    main()
