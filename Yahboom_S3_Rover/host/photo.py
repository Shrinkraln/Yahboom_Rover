"""Take one post-stop frame. Only accepted evidence is retained."""
import asyncio
import base64
import io
import json
import os
from pathlib import Path
import secrets
import sys
import time
from vision_mcp import validate


async def inspect(data):
    from mcp import ClientSession, StdioServerParameters
    from mcp.client.stdio import stdio_client
    params = StdioServerParameters(command=sys.executable,
        args=[str(Path(__file__).with_name("vision_mcp.py"))],
        env={k:v for k,v in os.environ.items() if k in
             ("ROVER_API_KEY","OPENAI_API_KEY","ROVER_MODEL","ROVER_VISION_MODEL","ROVER_API_BASE")})
    async with stdio_client(params) as pipes, ClientSession(*pipes) as client:
        await client.initialize()
        reply = await client.call_tool("inspect_target",{"jpeg_base64":base64.b64encode(data).decode()})
        if not reply.isError:
            return validate(json.loads(reply.content[0].text))
    raise ValueError("识别失败、未找到白名单物品或目标偏离中心")


def upright(jpeg):
    from PIL import Image
    with Image.open(io.BytesIO(jpeg)) as im:
        if im.format!="JPEG" or im.width*im.height>8_000_000:
            raise ValueError("无效 JPEG")
        im = im.convert("RGB")
        if os.getenv("CAM_ROTATE","180")=="180":
            im = im.transpose(Image.Transpose.ROTATE_180)
        buf=io.BytesIO()
        im.save(buf,"JPEG",quality=92)
        return buf.getvalue()


def recognize(jpeg):
    try:
        data=upright(jpeg)
        return data,asyncio.run(asyncio.wait_for(inspect(data),timeout=16))
    except Exception:
        raise ValueError("拍照未通过，检查取景、类别和视觉接口配置") from None


def save(data):
    folder = Path(os.environ["ROVER_EVIDENCE_DIR"])
    folder.mkdir(parents=True,exist_ok=True)
    name = time.strftime("photo_%Y%m%d_%H%M%S_")+secrets.token_hex(5)+".jpg"
    with (folder/name).open("xb") as f:
        f.write(data)
    return name
