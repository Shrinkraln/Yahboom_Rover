"""Socket.IO navigation integration, no ROS or live publishers."""
import os
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

tmp = tempfile.TemporaryDirectory()
folder = Path(tmp.name)
os.environ.update(CHAIN_PATH=str(folder/"events.jsonl"),LOG_DIR=tmp.name)
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"stage3/final"))
import web_bridge as w
from control import ZERO
from costmap import snapshot
from navigation import Navigator, Simulation
from route import Arena


class DashboardNavigation(unittest.TestCase):
    def setUp(self):
        snapshot(folder,np.zeros((40,40),dtype=np.int8),(0.,0.,0.,.05))
        arena = Arena(folder,.25)
        w.mode="navigate"
        w.bridge=w.Bridge()
        w.load_navigation_map(arena)
        self.bus=Simulation()
        self.nav=Navigator(self.bus,arena)
        w.adapter=w.DashboardControl(self.bus,w.offline,self.nav)
        self.client=w.socketio.test_client(w.app)
        self.addCleanup(lambda: self.client.is_connected() and self.client.disconnect())

    def test_preview_reject_then_stop(self):
        self.assertIn("map",[m["name"] for m in self.client.get_received()])
        r=self.client.emit("nav_preview",dict(x=.1,y=.5),callback=True)
        self.assertIn("error",r)
        r=self.client.emit("nav_preview",dict(x=1.2,y=.8),callback=True)
        self.assertEqual(r["path"][-1],[1.2,.8])
        self.assertFalse(self.bus.frames)
        self.client.emit("cancel_motion",{})
        self.client.emit("nav_confirm",r)
        self.assertEqual(self.bus.frames,[ZERO])

    def test_disconnect_and_second_browser(self):
        r=self.client.emit("nav_preview",dict(x=.8,y=1.),callback=True)
        other=w.socketio.test_client(w.app)
        other.emit("nav_confirm",r)
        other.disconnect()
        self.assertTrue(self.nav.ticket)
        self.assertFalse(self.bus.frames)
        self.client.disconnect()
        self.assertIsNone(self.nav.ticket)
        self.assertEqual(self.bus.frames,[ZERO])

    def test_other_motion_routes_disabled(self):
        self.client.emit("manual_step",dict(direction="前进",ms=200))
        self.client.emit("nl_instruction",dict(text="前进 200 毫秒"))
        self.assertIsNone(self.nav.pending)
        self.assertFalse(self.bus.frames)
        self.client.emit("estop",{})
        self.assertTrue(self.nav.estopped)
        self.assertEqual(self.bus.frames[-1],ZERO)


if __name__=="__main__":
    unittest.main()
