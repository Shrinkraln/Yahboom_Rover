import math
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"host"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from check_scan import spread
import costmap as cm
from control import RosBus, ZERO
from survey import SurveyBus, check_path, clearance_mm, segment, survey_plan


class Square(unittest.TestCase):
    def test_static_raw(self):
        frames=[[0., 1.0, 2.+i%2, math.inf] for i in range(80)]
        self.assertEqual(spread(frames), [(1.,-178,80,2.,3.,3.),(0.,-179,80,1.,1.,1.)])

    def test_fixed_world_crop(self):
        origin = (2., -2., 0., .05)
        a = np.zeros((80,80),dtype=np.int8)
        a[40,40] = 100
        b = cm.crop(a,(1.,-3.,0.,.05),origin)
        self.assertEqual(b.shape,(40,40))
        self.assertEqual(b[20,20],100)
        np.testing.assert_array_equal(b, cm.crop(np.pad(a,10),(.5,-3.5,0.,.05),origin))
        self.assertEqual(cm.crop(a,(3.,-2.,0.,.05),origin)[0,0],-1)
        self.assertTrue(cm.in_square(3.99,-.01,origin))
        self.assertFalse(cm.in_square(4.,-1.,origin))
        self.assertFalse(cm.in_square(1.99,-1.,origin))

    def test_layers(self):
        grid = np.zeros((40,40),dtype=np.int8)
        grid[:,0] = -1
        origin = (-1.,-1.,0.,.05)
        cost = cm.costs(grid,origin,[(np.array([.01,2.]),np.array([.01,.3]))],.30)
        self.assertEqual(cost[20,20],100)
        self.assertEqual(cost[23,24],round(99*(1-.25/.30)))
        self.assertEqual(cost[20,0],-1)
        with tempfile.TemporaryDirectory() as tmp:
            cm.snapshot(Path(tmp), grid, origin, cost)
            with np.load(Path(tmp)/"map.npz") as f:
                self.assertEqual(f["grid"][20,20],0)
                np.testing.assert_array_equal(f["cost"],cost)

    def test_projection(self):
        self.assertEqual(clearance_mm(250,100),.35)
        for r,m in [(0,100),(250,0),(800,200)]:
            with self.assertRaises(ValueError):
                clearance_mm(r,m)
        for a in (0,math.pi/2,math.pi,-math.pi/2):
            x,y=.66*math.cos(a),.66*math.sin(a)
            with self.assertRaises(ValueError):
                segment(x,y,a,(.08,0,0),.30)
            segment(x,y,a,(-.08,0,0),.30)
        with self.assertRaises(ValueError):
            segment(0,.72,0,(0,0,.3),.30)
        with self.assertRaises(ValueError):
            survey_plan("前进 1001 毫秒")

    def test_path(self):
        def pose(frame,x,y):
            return NS(header=NS(frame_id=frame),pose=NS(pose=NS(position=NS(x=x,y=y),
                      orientation=NS(z=0.,w=1.))))
        m=NS(header=NS(frame_id="map"),info=NS(width=40,height=40,resolution=.05,
             origin=NS(position=NS(x=2.,y=1.),orientation=NS(w=1.))),data=[0]*1600)
        s=NS(header=NS(frame_id="laser_frame"),ranges=[2.]*361,scan_time=.125)
        odom=pose("odom",0.,0.)
        args=(m,pose("map",3.,2.),odom,s,(.08,0,0),.30)
        check_path(*args)
        for cell, value in [(820,-1),(826,100)]:
            m.data[cell]=value
            with self.assertRaises(ValueError):
                check_path(*args)
            m.data[cell]=0
        odom.pose.pose.position.x=.18
        with self.assertRaises(ValueError):
            check_path(*args)
        odom.pose.pose.position.x=0.
        s.ranges[90]=.33
        with self.assertRaises(ValueError):
            check_path(*args)

    def test_stale_and_zero(self):
        bus=object.__new__(SurveyBus)
        bus.state=lambda:dict(four=True)
        bus.node=NS(count_publishers=lambda name:1,
                    get_clock=lambda:NS(now=lambda:NS(nanoseconds=10000000000)))
        bus.sources=[("/mapping_pose",None,.35)]
        bus.latest={"/mapping_pose":(time.monotonic(),NS(header=NS(stamp=NS(sec=9,nanosec=0))))}
        with patch.object(RosBus,"send") as send:
            with self.assertRaisesRegex(ValueError,"过期"):
                bus.send((.08,0,0))
            bus.send(ZERO)
            send.assert_called_once_with(ZERO)
