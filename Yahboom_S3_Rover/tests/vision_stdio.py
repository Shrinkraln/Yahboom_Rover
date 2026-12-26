"""Exercise real stdio + camera encoder with a mocked upstream, no image leaves the host."""
from pathlib import Path
import sys
from unittest.mock import patch

import mcp

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"host"))
import photo
from navigation import _demo_jpeg

original = mcp.StdioServerParameters
def isolated_server(command,args,env):
    # Intercept only the upstream HTTPS transport inside the child.
    stub = """
import io,json,runpy,sys,urllib.request
from unittest.mock import Mock
from pathlib import Path
sys.path.insert(0,str(Path(sys.argv[1]).parent))
reply = dict(label="黄色障碍物",confidence=.91,box=[.3,.2,.6,.7])
response = {"choices":[{"message":{"content":json.dumps(reply)}}]}
urllib.request.build_opener=Mock()
urllib.request.build_opener.return_value.open.return_value=io.BytesIO(json.dumps(response).encode())
runpy.run_path(sys.argv[1], run_name="__main__")
"""
    return original(command=command,args=["-c",stub,*args],
                    env=dict(ROVER_API_BASE="https://example.invalid/v1",
                             ROVER_API_KEY="offline",ROVER_MODEL="test"))

if __name__=="__main__":
    with patch.object(mcp,"StdioServerParameters",isolated_server):
        data,result=photo.recognize(_demo_jpeg())
    assert data.startswith(b"\xff\xd8") and result["label"]=="黄色障碍物"
    print("Vision stdio MCP and mock upstream OK")
