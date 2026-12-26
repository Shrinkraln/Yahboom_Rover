import base64
import io
import json
import math
import os
from pathlib import Path
import struct
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"host"))
from arena import START_YAW, reverse_x3
from calibrate import scan_stats, check_scan_cdr, wrap
from control import ZERO
from costmap import snapshot, crop
from mission import Mission
from navigation import Navigator, Simulation
from route import Arena
import vision_mcp as vision


class Missions(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder=Path(tmp.name)
        self.grid=np.zeros((100,100),np.int8)
        self.bus=Simulation()
        self.nav=Navigator(self.bus,self.load())

    def load(self):
        snapshot(self.folder,self.grid,(0.,0.,0.,.02))
        return Arena(self.folder,.25)

    def preview(self,text):
        return self.nav.preview("owner",dict(text=text))

    def test_explicit_only(self):
        for text in ["去纸箱拍照","去(0,1)拍照","去(1,1)","去(1,1)拍照再转圈",
                     "别去(1,1)拍照","去(1.81,1)拍照","去(1,nan)拍照","去(1,2)转圈"]:
            with self.subTest(text=text),self.assertRaises(ValueError):
                self.preview(text)
        self.assertFalse(self.bus.frames)
        self.assertEqual(self.preview("去（1.2，1）点转圈")["path"][-1],(1.2,1.))
        self.assertEqual(Mission.parse({"text":"去(0.2,1.8)拍照"}).target,(.2,1.8))
        with self.assertRaises(ValueError):
            self.preview("去(0.21,1)转圈")

    def test_no_semantic_dependency_and_occupied_photo(self):
        for name in ("places.json","semantic.json"):
            (self.folder/name).write_text("corrupt")
        self.grid[59:62,39:42]=100
        self.nav=Navigator(self.bus,self.load())
        with self.assertRaises(ValueError):
            self.preview("去(0.8,1.2)转圈")
        p=self.preview("去(0.8,1.2)拍照")
        self.assertEqual(p["target"],(.8,1.2))
        self.assertGreater(math.dist(p["target"],p["path"][-1]),.35)
        self.assertFalse(self.bus.frames)

    def test_camera_view_occlusion(self):
        self.grid[53,40]=100
        task=Mission((.81,1.3),"拍照")
        self.assertFalse(task.visible(self.load(),(.81,.8),()))

    def test_spin_unwrap_and_stop(self):
        plan=self.preview("去(0.8,0.8)转圈")
        total=[]
        def step(p,version):
            self.nav.heartbeat("owner")
            self.nav._send_motion(p.vector())
            x,y,a=self.bus.position
            total.append(p.wz*p.ms/1000)
            self.bus.send(ZERO)
            self.bus.position=(x,y,wrap(a+total[-1]))
        with patch.object(self.nav,"_execute_plan",step),patch('navigation.time.sleep'):
            self.assertIn("一圈",self.nav.follow("owner",plan["token"]))
        self.assertAlmostEqual(sum(total),math.tau,delta=.0524)
        self.assertEqual(self.bus.frames[-1],ZERO)

    def test_turn_blocked_mid_action(self):
        token=self.preview("去(0.8,0.8)转圈")["token"]
        def step(p,version):
            with patch.object(self.bus,"observe",return_value=(self.bus.position,np.array([[.9,.8]]))):
                self.nav._send_motion(p.vector())
        with patch.object(self.nav,"_execute_plan",step), self.assertRaisesRegex(ValueError,"净空"):
            self.nav.follow("owner",token)
        self.assertTrue(all(v==ZERO for v in self.bus.frames))

    def test_cancel_during_rotation(self):
        token=self.preview("去(0.8,0.8)转圈")["token"]
        with patch.object(self.nav,"_execute_plan",side_effect=lambda *_:self.nav.stop()),self.assertRaisesRegex(ValueError,"取消"):
            self.nav.follow("owner",token)
        self.assertEqual(self.bus.frames[-1],ZERO)

    def test_deadline_and_stalled_rotation(self):
        for timeout in [True,False]:
            token=self.preview("去(0.8,0.8)转圈")["token"]
            def stalled(*args):
                if timeout:
                    self.nav.deadline=0
            with patch.object(self.nav,"_execute_plan",stalled),patch("navigation.time.sleep"),self.assertRaisesRegex(ValueError,"超时" if timeout else "旋转反馈"):
                self.nav.follow("owner",token)
            self.assertEqual(self.bus.frames[-1],ZERO)

    def test_half_degree(self):
        frame = NS(header=NS(frame_id="laser_frame"),ranges=[1.]*721,angle_min=-math.pi,
                   angle_increment=math.pi/360,scan_time=.15)
        self.assertTrue(reverse_x3(frame))
        self.assertTrue(scan_stats(frame)[0])
        frame.ranges[60:120]=[0.]*60
        self.assertFalse(scan_stats(frame)[0])
        raw = (b'\x00\x01\0\0'+struct.pack('<III',0,0,12)+b'laser_frame\0'+bytes(28)
               +struct.pack('<I',721)+bytes(721*4+4))
        check_scan_cdr(raw)
        with self.assertRaises(ValueError):
            check_scan_cdr(raw[:-1])

    def test_grid_and_start(self):
        self.assertEqual(self.bus.position,(.8,.8,START_YAW))
        self.grid[70,61]=100
        origin=(0.,0.,0.,.02)
        np.testing.assert_array_equal(crop(self.grid,origin,origin),self.grid)
        self.assertFalse(self.load().clear((1.23,1.41),(1.23,1.41)))

    def test_whitelist(self):
        for label in ("黑色水杯","木纸箱","黄色障碍物"):
            good=dict(label=label,confidence=.9,box=[.4,.3,.6,.7])
            self.assertEqual(vision.validate(good),good)
        for bad in (dict(label="人"),dict(confidence=.4),dict(box=[0,0,.1,.1]),
                    dict(box=[.1,0,float("nan"),.9]),dict(action="转圈")):
            with self.assertRaises(ValueError):
                vision.validate({**good,**bad})

    def test_api_mock(self):
        raw=b'\xff\xd8test\xff\xd9'
        result=dict(label="黑色水杯",confidence=.95,box=[.4,.2,.6,.8])
        response={"choices":[{"message":{"content":json.dumps(result)}}]}
        with patch.dict(os.environ,ROVER_API_KEY="offline",ROVER_MODEL="test",ROVER_API_BASE="https://example.invalid/v1"),patch("urllib.request.build_opener") as http:
            http.return_value.open.return_value=io.BytesIO(json.dumps(response).encode())
            self.assertEqual(vision.inspect_target(base64.b64encode(raw).decode()),result)
            request=http.return_value.open.call_args.args[0]
            self.assertNotIn(b"offline",request.data)
            self.assertIn(b"data:image/jpeg;base64,",request.data)

    def test_rejected_frame_never_saved(self):
        token=self.preview("去(0.8,1.3)拍照")["token"]
        self.bus.live=True
        with patch.object(Simulation,"jpg",property(lambda _: (time.monotonic(),b"frame"))),patch("photo.recognize",return_value=(b"frame",{})), patch("photo.save") as save, self.assertRaises(ValueError):
            self.nav.follow("owner",token)
        save.assert_not_called()
        self.assertEqual(self.bus.frames[-1],ZERO)

    def test_approved_frame_saved_once(self):
        token=self.preview("去(0.8,1.3)拍照")["token"]
        self.bus.live=True
        result=dict(label="木纸箱",confidence=.92,box=[.36,.27,.63,.72])
        with patch.object(Simulation,"jpg",property(lambda _: (time.monotonic(),b"frame"))),patch("photo.recognize",return_value=(b"approved",result)),patch.dict(os.environ,ROVER_EVIDENCE_DIR=str(self.folder)):
            self.assertIn("木纸箱",self.nav.follow("owner",token))
            with self.assertRaises(ValueError):
                self.nav.follow("owner",token)
        self.assertEqual([p.read_bytes() for p in self.folder.glob("*.jpg")],[b"approved"])
        self.assertTrue(all(v==ZERO for v in self.bus.frames))

    def test_cancel_during_photo(self):
        token=self.preview("去(0.8,1.3)拍照")["token"]
        self.bus.live=True
        def cancel(jpeg):
            self.nav.stop(True)
            return b"frame",dict(label="木纸箱",confidence=.92,box=[.36,.27,.63,.72])
        with patch.object(Simulation,"jpg",property(lambda _: (time.monotonic(),b"frame"))),patch("photo.recognize",side_effect=cancel),patch("photo.save") as save,self.assertRaisesRegex(ValueError,"取消"):
            self.nav.follow("owner",token)
        save.assert_not_called()
