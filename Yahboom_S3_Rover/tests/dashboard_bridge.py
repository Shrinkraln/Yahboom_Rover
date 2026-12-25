"""Exercise Socket.IO routes with no robot, no API key and no ROS installation."""
import json,os,sys,tempfile,time,unittest
from types import SimpleNamespace as NS
from pathlib import Path
tmp=tempfile.TemporaryDirectory()
os.environ["CHAIN_PATH"]=tmp.name+"/chain.jsonl"
os.environ["LOG_DIR"]=tmp.name
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"stage3/final"))
import web_bridge as w

class Routes(unittest.TestCase):
    def setUp(self):
        w.mode="sim-offline"
        w.adapter=w.DashboardControl(w.DryBus(),w.offline)
        w.pub_estop=None
        w.web_owner=None
        self.client=w.socketio.test_client(w.app)
        self.assertTrue(self.client.is_connected())
    def tearDown(self):
        if self.client.is_connected(): self.client.disconnect()
    def proposal(self):
        self.client.emit('nl_instruction',dict(text='左移 150 毫秒'))
        return next(x["args"][0] for x in self.client.get_received() if x["name"]=="proposal")
    def step(self,direction,ms=200):
        self.client.emit("manual_step",dict(direction=direction,ms=ms))
        return next(x["args"][0] for x in self.client.get_received() if x["name"]=="proposal")

    def test_manual_directions(self):
        w.mode="sim-cloud"
        def unexpected(text):
            raise AssertionError("Manual controls must stay local")
        w.adapter.core.planner=unexpected
        for name,action,vector in (("前进","forward",(.08,0,0)),("后退","back",(-.08,0,0)),
                                   ("左移","left",(0,.08,0)),("右移","right",(0,-.08,0)),
                                   ("左转","ccw",(0,0,.30)),("右转","cw",(0,0,-.30))):
            p=self.step(name)
            self.assertTrue(p["manual"])
            self.assertEqual(p["plan"]["action"],action)
            self.assertEqual(tuple(p["twist"]),vector)
            self.assertFalse(any(map(any,w.adapter.bus.frames)))
        self.client.emit("confirm_motion",dict(token=p["token"]))
        self.assertIn(vector,w.adapter.bus.frames)
        self.assertFalse(any(w.adapter.bus.frames[-1]))

    def test_manual_validation(self):
        for bad in [None,dict(direction="巡检",ms=500),dict(direction="前进",ms=200.),
                    dict(direction="右移",ms=1500),dict(direction="前进",ms=200,speed=.18)]:
            self.client.emit("manual_step",bad)
            self.assertIsNone(w.adapter.core.pending)
        w.mode="agent"
        self.client.emit("manual_step",dict(direction="前进",ms=500))
        self.assertIsNone(w.adapter.core.pending)
        self.assertFalse(w.adapter.bus.frames)

    def test_manual_stop_and_interlocks(self):
        p=self.step("左转",1000)
        self.client.emit("cancel_motion",{})
        self.client.emit("confirm_motion",dict(token=p["token"]))
        self.assertFalse(any(map(any,w.adapter.bus.frames)))
        for fault in (dict(reason="OBSTACLE"),dict(age=.5),dict(matched=False),dict(four=False)):
            p=self.step("左移",500)
            state=dict(reason="READY",age=0,matched=True,four=True,active=False)
            state.update(fault)
            w.adapter.bus.state=lambda:state
            self.client.emit("confirm_motion",dict(token=p["token"]))
            self.assertFalse(any(map(any,w.adapter.bus.frames)))
            self.assertIsNone(w.adapter.core.pending)

    def test_confirm_and_expire(self):
        p=self.proposal()
        self.assertFalse(any(map(any,w.adapter.bus.frames)))
        self.client.emit("confirm_motion",dict(token=p["token"]))
        self.assertTrue(any(map(any,w.adapter.bus.frames)))
        self.assertFalse(any(w.adapter.bus.frames[-1]))
        self.assertNotIn(p["token"],w.CHAIN_PATH.read_text())
        with self.assertRaises(ValueError):w.adapter.execute(p["token"])
    def test_disconnect(self):
        self.proposal()
        self.client.disconnect()
        self.assertIsNone(w.adapter.core.pending)
    def test_estop(self):
        self.proposal()
        self.client.emit("estop",{})
        self.assertTrue(w.adapter.status()["local_estop"])
        self.assertIsNone(w.adapter.core.pending)
    def test_course(self):
        w.mode="agent"
        w.adapter=None
        calls=[]
        w.String=w.Bool=NS
        w.pub_instruction=w.pub_estop=w.car_halt=NS(publish=lambda x:calls.append(x.data))
        self.client.emit("nl_instruction",dict(text="巡检"))
        self.client.emit("estop",{})
        self.assertEqual(calls,["巡检",True,"STOP"])
        w.bridge.on_plan_event(NS(data=json.dumps(dict(type="exec",ok=True,answer="test"))))
        self.assertTrue(any(m["name"]=="plan_event" and m["args"][0].get("answer")=="test"
                            for m in self.client.get_received()))
    def test_nonfinite_scan(self):
        w.bridge.on_scan(NS(angle_min=0,angle_increment=.1,range_max=12,ranges=[float("inf"),float("nan"),1.2]))
        self.assertEqual(w.bridge.latest["scan"]["ranges"],[0.,0.,1.2])
    def test_duplicate_browser(self):
        p=self.proposal()
        other=w.socketio.test_client(w.app)
        other.emit("confirm_motion",dict(token=p["token"]))
        other.disconnect()
        self.assertFalse(any(map(any,w.adapter.bus.frames)))
        self.assertIsNotNone(w.adapter.core.pending)
if __name__=="__main__":unittest.main(verbosity=2)
