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
from arena import anchor, transform_origin, survey_pose
from map_tf import usable_for_mapping, orient_scan
from calibrate import scan_stats
from survey import SurveyBus, check_path, clearance_mm, segment, survey_plan


class Square(unittest.TestCase):
    def test_clockwise_x3(self):
        import argparse
        from array import array
        from arena import add_scan_direction
        cli=argparse.ArgumentParser()
        add_scan_direction(cli)
        self.assertTrue(cli.parse_args([]).reverse_scan)
        self.assertTrue(cli.parse_args(["--reverse-scan"]).reverse_scan)
        self.assertFalse(cli.parse_args(["--no-reverse-scan"]).reverse_scan)
        msg=NS(header=NS(frame_id="laser_frame"), ranges=array("f",[0.]*361),
               intensities=array("f",range(361)), angle_min=-math.pi, angle_increment=math.pi/180)
        msg.ranges[90],msg.ranges[180],msg.ranges[270]=.15,.3,.6
        orient_scan(msg, False)
        self.assertAlmostEqual(msg.ranges[90],.15)
        orient_scan(msg)
        self.assertAlmostEqual(msg.ranges[270],.15)
        self.assertAlmostEqual(msg.ranges[180],.3)
        self.assertAlmostEqual(msg.ranges[90],.6)
        self.assertEqual(msg.intensities[270],90)
        self.assertEqual(len(msg.ranges),361)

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

    def test_initial_offset_and_frame_rotation(self):
        for yaw in [0,math.pi/2,-.6]:
            t=anchor(2.,-3.,yaw)
            start=transform_origin(t,(2.,-3.,yaw,.05))
            np.testing.assert_allclose(start,(.8,.8,math.pi/2,.05),atol=1e-9)
            end=transform_origin(t,(2.+math.cos(yaw),-3.+math.sin(yaw),yaw,.05))
            np.testing.assert_allclose(end,(.8,1.8,math.pi/2,.05),atol=1e-9)

    def test_physical_map_and_odom(self):
        t=anchor(0.,0.,0.)
        for odom, expected in [
                ((.2,0.,0.),(.8,1.,math.pi/2)),
                ((0.,.2,0.),(.6,.8,math.pi/2)),
                ((0.,-.2,0.),(1.,.8,math.pi/2)),
                ((-.2,0.,0.),(.8,.6,math.pi/2)),
                ((.2,.1,-math.pi/2),(.7,1.,0.))]:
            np.testing.assert_allclose(survey_pose(*odom),expected,atol=1e-9)
            np.testing.assert_allclose(transform_origin(t,(*odom,.05))[:3],expected,atol=1e-9)
        # Actual SLAM crop: front and left returns occupy different map axes.
        data=np.zeros((80,80),dtype=np.int8)
        data[40,48],data[46,40]=100,75
        grid=cm.crop(data,transform_origin(t,(-2.,-2.,0.,.05)),(0.,0.,0.,.05))
        self.assertEqual(grid[24,15],100)
        self.assertEqual(grid[16,9],75)
        # Left and rear edges are closer than the right and front edges.
        for u,v,cmd in [(0.,.45,(0,.08,0)),(-.45,0.,(-.08,0,0))]:
            with self.assertRaisesRegex(ValueError,"边界"):
                segment(*survey_pose(u,v,0.),cmd,.30)
        segment(*survey_pose(.45,0.,0.),(.08,0,0),.30)
        segment(*survey_pose(0.,-.45,0.),(0,-.08,0),.30)

    def test_partial_scan_does_not_enable_motion(self):
        s=NS(header=NS(frame_id="laser_frame"),ranges=[2.]*361,
             scan_time=.125,angle_increment=math.pi/180)
        s.ranges[90:120]=[0.]*30
        self.assertTrue(usable_for_mapping(s))
        self.assertFalse(scan_stats(s)[0])
        s.scan_time=.6
        self.assertFalse(usable_for_mapping(s))

    def test_projection(self):
        self.assertEqual(clearance_mm(250,100),.35)
        for r,m in [(0,100),(250,0),(700,100)]:
            with self.assertRaises(ValueError):
                clearance_mm(r,m)
        for a in (0,math.pi/2,math.pi,-math.pi/2):
            x,y=1+.66*math.cos(a),1+.66*math.sin(a)
            with self.assertRaises(ValueError):
                segment(x,y,a,(.08,0,0),.30)
            segment(x,y,a,(-.08,0,0),.30)
        with self.assertRaises(ValueError):
            segment(1,1.72,0,(0,0,.3),.30)
        segment(1.59,.8,0,(.08,0,0),.30)
        with self.assertRaises(ValueError):
            segment(.37,.8,0,(-.08,0,0),.30)
        with self.assertRaises(ValueError):
            survey_plan("前进 1001 毫秒")

    def test_path(self):
        def pose(frame,x,y,yaw=0.):
            return NS(header=NS(frame_id=frame),pose=NS(pose=NS(position=NS(x=x,y=y),
                      orientation=NS(z=math.sin(yaw/2),w=math.cos(yaw/2)))))
        m=NS(header=NS(frame_id="map"),info=NS(width=40,height=40,resolution=.05,
             origin=NS(position=NS(x=0.,y=0.),orientation=NS(w=1.))),data=[0]*1600)
        s=NS(header=NS(frame_id="laser_frame"),ranges=[2.]*361,scan_time=.125)
        odom=pose("odom",0.,0.)
        args=(m,pose("map",.8,.8,math.pi/2),odom,s,(.08,0,0),.30)
        check_path(*args)
        with self.assertRaisesRegex(ValueError,"偏差"):
            check_path(m,pose("map",.8,.8),odom,s,(.08,0,0),.30)
        check_path(m,pose("map",.6,1.1,math.pi/2),pose("odom",.3,.2),s,(.08,0,0),.30)
        for cell, value in [(656,-1),(17*40+16,-1),(23*40+16,100)]:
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
