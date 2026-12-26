import math
import sys
import tempfile
import time
import unittest
from pathlib import Path
from collections import deque
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"host"))
from control import ZERO
from costmap import snapshot
from navigation import Navigator, Simulation, TrackingBus, project, steer, verify_scan
from route import Arena


class NavigationTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        grid = np.zeros((40,40), dtype=np.int8)
        grid[:18,25] = 100
        snapshot(Path(tmp.name), grid, (0.,0.,0.,.05))
        self.arena = Arena(tmp.name, .25)
        self.bus = Simulation()
        self.nav = Navigator(self.bus, self.arena)

    def preview(self):
        return self.nav.preview("one", dict(x=.8,y=1.))["token"]

    def test_sid_expiry_and_stop(self):
        token = self.preview()
        self.assertFalse(self.bus.frames)
        with self.assertRaises(ValueError):
            self.nav.follow("two",token)
        self.nav.expires = 0
        with self.assertRaises(ValueError):
            self.nav.follow("one",token)
        token = self.preview()
        self.nav.stop()
        with self.assertRaises(ValueError):
            self.nav.follow("one",token)
        self.assertEqual(self.bus.frames,[ZERO])

    def test_holonomic_body_frame(self):
        p = steer((.8,.8,math.pi/2), (1.,.8))
        self.assertAlmostEqual(p.vy,-.08)
        self.assertAlmostEqual(p.vx,0)
        self.assertEqual(p.ms,500)

    def test_full_detour_and_single_use(self):
        token = self.nav.preview("one",dict(x=1.65,y=.75))["token"]
        self.assertGreater(len(self.nav.path),2)
        def pulse(p, version):
            self.nav.heartbeat("one")
            self.nav._send_motion(p.vector())
            x,y,a=self.bus.position
            self.bus.position = (x-p.vy*p.ms/1000,y+p.vx*p.ms/1000,a)
            self.bus.send(ZERO)
        with patch.object(self.nav,"_execute_plan",pulse), patch("navigation.time.sleep"):
            self.nav.follow("one",token)
        self.assertLessEqual(math.dist(self.bus.position[:2],(1.65,.75)),.04)
        self.assertEqual(self.bus.frames[-1],ZERO)
        with self.assertRaises(ValueError):
            self.nav.follow("one",token)

    def test_moved_after_preview(self):
        token = self.preview()
        self.bus.position = (.9,.8,0.)
        with self.assertRaisesRegex(ValueError,"车位已变化"):
            self.nav.follow("one",token)
        self.assertEqual(self.bus.frames,[ZERO])

    def test_intermittent_obstacle_and_stall(self):
        token = self.preview()
        with patch.object(self.bus,"observe",return_value=((.8,.8,0.),np.array([[.8,1.18]]))):
            with self.assertRaisesRegex(ValueError,"阻挡"):
                self.nav.follow("one",token)
        self.assertEqual(self.bus.frames, [ZERO])
        token = self.preview()
        with patch.object(self.nav,"_execute_plan"), patch("navigation.time.sleep"):
            with self.assertRaisesRegex(ValueError,"未向目标"):
                self.nav.follow("one",token)
        self.assertEqual(self.bus.frames[-1],ZERO)

    def test_heartbeat_timeout_and_estop(self):
        self.nav.beat = time.monotonic()-2
        with self.assertRaisesRegex(ValueError,"心跳"):
            self.nav._send_motion((.08,0,0))
        self.nav.stop(True)
        with self.assertRaises(ValueError):
            self.preview()

    def test_real_pulse_loop_cancel(self):
        token = self.preview()
        original = self.bus.send
        def cancel(v):
            original(v)
            if v != ZERO:
                self.nav.stop()
        with patch.object(self.bus,"send",cancel):
            with self.assertRaisesRegex(ValueError,"取消"):
                self.nav.follow("one",token)
        self.assertEqual(self.bus.frames[-1],ZERO)
        self.assertEqual(sum(v!=ZERO for v in self.bus.frames),1)

    def test_x3_and_map_consistency(self):
        scan = NS(header=NS(frame_id="laser_frame"), ranges=[3.]*361, angle_min=-math.pi,
                  angle_increment=math.pi/180,scan_time=.15)
        for i in range(180,235):
            scan.ranges[i]=.47/math.cos(math.radians(i-180))
        pts = project(scan,(.8,.8,0.),(0.,0.,0.),True)
        self.assertAlmostEqual(pts[180,0],1.27)
        self.assertLess(pts[150,1],.8)
        verify_scan(self.arena,scan,pts)
        with self.assertRaises(ValueError):
            verify_scan(self.arena,scan,project(scan,(.4,.8,0.),(0.,0.,0.),True))
        scan.ranges[30:60]=[0.]*30
        with self.assertRaises(ValueError):
            verify_scan(self.arena,scan,project(scan,(.8,.8,0.),(0.,0.,0.),True))

    def test_odom_reset_latches_and_stale_data(self):
        bus = TrackingBus.__new__(TrackingBus)
        bus.fault = bus.fix = bus.sweep = None
        bus.history=deque(maxlen=32)
        bus.scales=(1.,1.,1.)
        bus.age=lambda msg:0.
        bus.node=NS(count_publishers=lambda _:1)
        def msg(x,t):
            position=NS(x=x,y=1.)
            return NS(header=NS(frame_id="odom",stamp=NS(sec=10,nanosec=t)),
                      pose=NS(pose=NS(position=position,orientation=NS(z=0.,w=1.))),
                      twist=NS(twist=NS(linear=NS(x=0.,y=0.),angular=NS(z=0.))),
                      child_frame_id="base_footprint")
        bus.pose(msg(2.,0))
        bus.pose(msg(2.01,100000000))
        self.assertAlmostEqual(bus.fix[3][0],.8)
        self.assertAlmostEqual(bus.fix[3][1],.81)
        with self.assertRaisesRegex(ValueError,"/scan"):
            bus.observe()
        bus.age=lambda _:1.
        with self.assertRaisesRegex(ValueError,"/odom"):
            bus.observe()
        bus.age=lambda _:0.
        bus.pose(msg(0.,200000000))
        bus.pose(msg(.01,300000000))
        with self.assertRaisesRegex(ValueError,"跳变"):
            bus.observe()
