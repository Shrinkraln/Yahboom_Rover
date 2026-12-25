import os
import time
import unittest
import json
import threading
import sys
import urllib.request
import urllib.error
import pathlib
from unittest.mock import patch,MagicMock
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/"host"))
import control as m
import gateway

class TestGateway(unittest.TestCase):
    def setUp(self):
        self.bus=m.DryBus()
        self.c=m.Controller(self.bus,m.offline)
    def test_reject(self):
        good=dict(action="left",speed=.1,ms=500)
        for d in [None,[],{"action":"reject"},dict(good,speed=True),dict(good,ms=True),
                  dict(good,speed=float("nan")),dict(good,speed=-.2),dict(good,ms=1600),
                  dict(good,speed=.21),dict(good,action="shell"),dict(good,topic="/cmd_vel")]:
            with self.assertRaises(ValueError): m.validate(d)
        with self.assertRaises(ValueError): m.strict_loads('{"ms":5,"ms":6}')
    def test_translate(self):
        response=MagicMock()
        response.read.return_value=json.dumps({"choices":[{"message":{"content":
            '{"action":"right","speed":0.09,"ms":300}'}}]}).encode()
        with patch.dict(os.environ,ROVER_API_KEY="test-fixture",ROVER_MODEL="test",ROVER_API_BASE="https://example.invalid/v1"),patch("urllib.request.build_opener") as op:
            op.return_value.open.return_value.__enter__.return_value=response
            p=m.Controller(self.bus).propose("请向右平移一小段")
            req=op.return_value.open.call_args.args[0]
            self.assertEqual(req.get_header("Authorization"),"Bearer test-fixture")
            self.assertEqual(req.full_url,"https://example.invalid/v1/chat/completions")
            self.assertEqual(p["twist"],(0,-.09,0))
            self.assertNotIn("test-fixture",str(p))
    def test_one_shot(self):
        p=self.c.propose("左移 100 毫秒")
        self.assertGreaterEqual(self.c.execute(p["token"])["frames"],1)
        self.assertEqual(self.bus.frames[-1],m.ZERO)
        with self.assertRaises(ValueError): self.c.execute(p["token"])
    def test_estop(self):
        p=self.c.propose("前进100毫秒")
        self.c.propose("马上急停")
        with self.assertRaises(ValueError):self.c.execute(p["token"])
        with self.assertRaises(ValueError):self.c.propose("左转100毫秒")
        self.assertTrue(self.c.estopped)
    def test_late_response(self):
        def cloud(t):
            self.c.stop()
            return m.offline(t)
        self.c.planner=cloud
        with self.assertRaises(ValueError):self.c.propose("后退 200 毫秒")
        self.assertIsNone(self.c.pending)
    def test_expired(self):
        self.c.clock=lambda:1
        p=self.c.propose("左转 200 毫秒")
        self.c.clock=lambda:11
        with self.assertRaises(ValueError):self.c.execute(p["token"])
    def test_stop_in_motion(self):
        p=self.c.propose("前进 1500 毫秒")
        t=threading.Timer(.35,self.c.stop)
        t.start()
        with self.assertRaises(ValueError):self.c.execute(p["token"])
        t.join()
        self.assertEqual(self.bus.frames[-1],m.ZERO)
    def test_inhibit(self):
        s=self.bus.state()
        for kw in [{"age":.7},{"matched":False},{"reason":"OBSTACLE"},{"four":False}]:
            self.bus.state=lambda: dict(s,**kw)
            p=self.c.propose("左移 300 毫秒")
            with self.assertRaises(ValueError):self.c.execute(p["token"])
            self.assertTrue(all(v==m.ZERO for v in self.bus.frames))
    def test_camera(self):
        with self.assertRaises(ValueError):gateway.snapshot(self.c)
        self.bus.jpg=(time.monotonic(),b"\xff\xd8data\xff\xd9")
        self.assertEqual(gateway.snapshot(self.c),self.bus.jpg[1])
        self.bus.jpg=(time.monotonic()-2,self.bus.jpg[1])
        with self.assertRaises(ValueError):gateway.snapshot(self.c)
    def test_web(self):
        import re
        with gateway.make_http(self.c,0) as srv:
            thread=threading.Thread(target=srv.serve_forever,daemon=True)
            thread.start()
            try:
                u=f"http://127.0.0.1:{srv.server_port}/"
                opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
                with opener.open(u) as page: secret=re.search("'X-Rover':'([^']+)'",page.read().decode())[1]
                req=urllib.request.Request(u+"propose",data=json.dumps(dict(text="右移 150 毫秒")).encode())
                with self.assertRaises(urllib.error.HTTPError) as res: opener.open(req)
                self.assertEqual(res.exception.code,403)
                req.add_header("X-Rover",secret)
                with opener.open(req) as response:
                    self.assertEqual(json.load(response)["plan"]["action"],"right")
            finally:
                srv.shutdown()
                thread.join()
