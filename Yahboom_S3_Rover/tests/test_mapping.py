import io
import json
import math
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "host"))
import calibrate as cal
import explore
import map_tf


def trials():
    rows = []
    for a in cal.ACTIONS:
        i = "xyw".index(a[0])
        sign = 1 if a[1] == "+" else -1
        for v in (.99, 1, 1.01):
            p = [0., 0., 0.]
            p[i] = (400 if i != 2 else 60) * sign
            rows.append({"action": a, "odom": p,
                         "actual": [z*v*s for z,s in zip(p, (1.02, .8, .95))]})
    return rows


class Calibration(unittest.TestCase):
    def test_missing_numpy(self):
        err = io.StringIO()
        with patch.dict(sys.modules, {"numpy": None}), patch.object(sys, "stderr", err), \
                patch.object(sys, "argv", ["calibrate.py", "check"]):
            self.assertEqual(cal.main(), 2)
        self.assertIn("python3-numpy", err.getvalue())
        self.assertIn(sys.executable, err.getvalue())

    def test_lazy_import_failure_during_node_creation(self):
        ros = MagicMock()
        ros.create_node.side_effect = ModuleNotFoundError("No module named 'numpy'", name="numpy")
        err = io.StringIO()
        with patch.dict(sys.modules, {"rclpy": ros}), patch.object(sys, "stderr", err), \
                patch.object(sys, "argv", ["calibrate.py", "measure", "tile01"]):
            self.assertEqual(cal.main(), 2)
        ros.shutdown.assert_called_once()
        self.assertIn("/usr/bin/python3 -s host/calibrate.py check", err.getvalue())

    def test_counts(self):
        self.assertEqual(cal.wheel_counts([0]*4,[0,5200,0,0],1),1040)
        for ticks in ([0,-5200,0,0], [5200,0,0,0], [10,5200,0,0]):
            with self.assertRaises(ValueError):
                cal.wheel_counts([0]*4,ticks,1)

    def test_axes_and_wrapping(self):
        d = cal.delta((2., 1., math.pi/2), (1., 1., math.pi/2))
        self.assertAlmostEqual(d[0], 0.)
        self.assertAlmostEqual(d[1], 1.)
        self.assertAlmostEqual(math.degrees(cal.delta((0,0,math.radians(179)),
                                                      (0,0,math.radians(-178)))[2]), 3.)

    def test_bad_trials(self):
        for actual in [[-400,0,0], [5,0,0], [400,80,0], [400,0,9], [math.nan,0,0]]:
            with self.assertRaises(ValueError):
                cal.evaluate("x+", [400,0,0], actual)
        rows = trials()
        self.assertTrue(cal.summarize(rows[:-1])[2])
        rows[1]["actual"][0] = 320
        self.assertTrue(cal.summarize(rows)[2])

    def test_profile(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)
            rows = trials()
            path = p / "runs.jsonl"
            path.write_text("".join(json.dumps(r)+"\n" for r in rows))
            with patch("builtins.print"):
                self.assertTrue(cal.report(p))
            self.assertEqual(map_tf.load_scales(p/"scales.json"), [1.02,.8,.95])
            path.write_text("")
            with self.assertRaises(ValueError):
                map_tf.load_scales(p/"scales.json")

    def test_compare_one_direction_offline(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name, mm in (("tile", 400), ("mat", 320)):
                folder = root / name
                folder.mkdir()
                for shift in (-2, 0, 2):
                    cal.record_trial(folder, "y-", [0,-400,0], [-7,-mm+shift,-1])
            out = io.StringIO()
            with patch.object(cal,"DATA",root), patch.object(sys,"stdout",out), \
                    patch.object(sys,"argv",["calibrate.py","compare","tile","mat"]):
                self.assertEqual(cal.main(), 0)
            self.assertIn("右移 1.0000 → 0.8000 相对变化 -20.0%", out.getvalue())
            self.assertFalse(list(root.rglob("scales.json")))
            rows = cal.read_runs(root/"tile")
            self.assertIn("前偏中位 -7.0 mm", cal.drift_summary("y-", rows))
            self.assertIn("左转中位 -1.0°", cal.drift_summary("y-", rows))
            cal.record_trial(root/"mat", "y-", [0,-400,0], [0,-405,0])
            with patch("builtins.print"):
                self.assertFalse(cal.compare(root/"tile",root/"mat"))

    def test_outliers_not_used_for_mapping(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            for row in trials():
                cal.record_trial(folder, row["action"], row["odom"], row["actual"])
            for data in ([400,85,1], [math.nan,0,0]):
                with self.assertRaises(ValueError):
                    cal.record_trial(folder,"x+",[400,0,0],data)
            self.assertEqual(len(cal.read_runs(folder)),18)
            bad = cal.read_runs(folder,"rejected.jsonl")
            self.assertEqual(len(bad),1)
            self.assertEqual(bad[0]["actual"],[400,85,1])
            self.assertIn("串轴",bad[0]["reason"])
            with patch("builtins.print"):
                self.assertTrue(cal.report(folder))
            self.assertEqual(map_tf.load_scales(folder/"scales.json"),[1.02,.8,.95])
            self.assertIn("5.0/5.0 mm",cal.drift_summary("w+",[dict(action="w+",actual=[3,4,45])]))

    def test_body_frame_integration(self):
        pose = (0,0,math.pi/2)
        out = map_tf.integrate(pose, (0,0,0), (0,1,0), (1,.8,.9))
        self.assertAlmostEqual(out[0], -.8)
        self.assertAlmostEqual(out[1], 0.)
        out = map_tf.integrate(pose, (0,0,3.1), (0,0,-3.1), (1,.8,.9))
        self.assertAlmostEqual(out[2], math.pi/2+(2*math.pi-6.2)*.9)

    def test_static_monitor(self):
        m = object.__new__(cal.Monitor)
        m.lock = cal.threading.Lock()
        m.topics = {k: "/"+k for k in cal.LIMITS}
        m.node = Obj(count_publishers=lambda k: 1, get_clock=lambda:Obj(now=lambda:Obj(nanoseconds=101000000000)))
        ts = [i/10 for i in range(11)]
        m.data = {"odom":[(t,100+t,(0.,0.,0.),0.) for t in ts],
                  "scan":[(t,100+t,(True,.8,.1),0.) for t in ts],
                  "status":[(t,None,512+6,None) for t in ts]}
        with patch.object(cal.time, "monotonic", return_value=1.):
            self.assertFalse(m.snapshot(0)[1])
            m.data["status"][4] = (.4,None,512+5,None)
            with self.assertRaisesRegex(ValueError, "OBSTACLE"):
                m.snapshot(0)
            m.data["status"][4] = (.4,None,512+256,None)
            self.assertTrue(m.snapshot(0)[1])
            m.data["odom"] = m.data["odom"][5:]
            with self.assertRaisesRegex(ValueError, "中断"):
                m.snapshot(0)

    def test_publisher_diagnostics(self):
        m = object.__new__(cal.Monitor)
        m.lock = cal.threading.Lock()
        m.topics = {"odom":"/odom", "scan":"/scan", "status":"/car/status"}
        counts = {"/odom":2, "/scan":0, "/car/status":1}
        def endpoints(topic):
            return [Obj(node_namespace="/", node_name="s3_esp32", topic_type="test",
                        endpoint_gid=[n, 1]) for n in range(counts[topic])]
        m.node = Obj(count_publishers=counts.get, get_publishers_info_by_topic=endpoints,
                     get_clock=lambda:Obj(now=lambda:Obj(nanoseconds=110000000000)))
        m.data = {"odom":[(i/49,100+i/49,(0.,0.,0.),0.) for i in range(489)],
                  "scan":[], "status":[(i/10,None,518,None) for i in range(100)]}
        out = io.StringIO()
        with patch.object(cal.time, "monotonic", return_value=10.), patch.object(sys,"stdout",out):
            with self.assertRaisesRegex(ValueError, "/odom 发布者=2.*/scan 发布者=0"):
                m.snapshot(0, True)
            counts["/odom"] = 0
            with self.assertRaisesRegex(ValueError, "/odom 发布者=0"):
                m.snapshot(0)
        for s in ("/odom publishers=2 frames=489 48.9 Hz", "/scan publishers=0 frames=0",
                  "/car/status publishers=1", "gid=0001", "gid=0101"):
            self.assertIn(s, out.getvalue())

    def test_scan_callback_age(self):
        handlers = {}
        node = MagicMock()
        node.create_subscription.side_effect = lambda cls, topic, cb, qos: handlers.update({topic: cb})
        node.get_clock().now().nanoseconds = 100150000000
        modules = {key: MagicMock() for key in ("nav_msgs.msg", "sensor_msgs.msg", "std_msgs.msg", "rclpy.qos")}
        with patch.dict(sys.modules, modules):
            monitor = cal.Monitor(node)
        msg = Obj(header=Obj(frame_id="laser_frame", stamp=Obj(sec=100,nanosec=0)),
                  ranges=[2.]*361, scan_time=.125)
        with patch.object(cal.time, "monotonic", return_value=1.44):
            handlers["/scan"](msg)
        received, stamp, value, age = monitor.data["scan"][0]
        self.assertEqual((received, stamp, value), (1.44, 100., (True, 2., .125)))
        self.assertAlmostEqual(age, .15)

    def test_scan_timing(self):
        m = object.__new__(cal.Monitor)
        m.lock = cal.threading.Lock()
        m.topics = {"scan": "/scan"}
        m.node = Obj(count_publishers=lambda k: 1,
                     get_publishers_info_by_topic=lambda k: [Obj(node_namespace="/", node_name="s3_esp32",
                                                                topic_type="LaserScan", endpoint_gid=[1])],
                     get_clock=lambda: Obj(now=lambda: Obj(nanoseconds=102000000000)))
        # Normal 150 ms frame age at callback, then no arrivals for 560 ms.
        m.data = {"scan": [(t, 100+t-.15, (True,.8,.125),.15) for t in (.31, 1.315, 1.44)]}
        out = io.StringIO()
        with patch.object(cal.time, "monotonic", return_value=2.), patch.object(sys,"stdout",out):
            with self.assertRaises(ValueError) as err:
                m.snapshot(0, True)
            for part in ("接收中断 1.005s", "时间戳前跳 1.005s", "末帧帧龄 0.710s"):
                self.assertIn(part, str(err.exception))
            self.assertNotIn("时钟差", str(err.exception))
            self.assertNotIn("回退", str(err.exception))
            self.assertIn("末帧接收时 0.150 s，之后等待 0.560 s", out.getvalue())
            m.data["scan"] = [(1.7,101.6,(True,.8,.1),.1), (1.9,101.5,(False,.8,.1),.4)]
            with self.assertRaisesRegex(ValueError, "周期异常 1 帧.*时间戳回退"):
                m.snapshot(1.6)

    def test_scan_coverage(self):
        msg = Obj(header=Obj(frame_id="laser_frame"), ranges=[2.]*361,scan_time=.12)
        self.assertTrue(cal.scan_stats(msg)[0])
        msg.ranges[30:60] = [0.]*30
        self.assertFalse(cal.scan_stats(msg)[0])


class Exploration(unittest.TestCase):
    def test_nearest_frontier(self):
        grid = np.zeros((60,60), dtype=np.int8)
        grid[:,50:] = -1
        for yaw, direction in [(0,"前进"),(math.pi/2,"右移"),(math.pi,"后退")]:
            name, target, _ = explore.frontier(grid,.05,(25,30),yaw,.3)
            self.assertEqual(name, direction)
            self.assertLess(target[0], 50)
            self.assertEqual(grid[target[1],target[0]], 0)

    def test_blocked(self):
        grid = np.zeros((60,60), dtype=np.int8)
        self.assertIsNone(explore.frontier(grid,.05,(15,30),0,.3))
        grid[:,50:] = -1
        grid[:,32] = 100
        grid[27:33,32] = 0
        self.assertIsNone(explore.frontier(grid,.05,(15,30),0,.3))
        with self.assertRaises(ValueError):
            explore.frontier(grid,.05,(32,30),0,.3)

    def test_freshness_and_near_obstacle(self):
        node = Obj(count_publishers=lambda k:1,
                   get_clock=lambda:Obj(now=lambda:Obj(nanoseconds=10000000000)))
        world = object.__new__(explore.World)
        world.node, world.clearance = node, .35
        header = Obj(frame_id="map",stamp=Obj(sec=10,nanosec=0))
        q = Obj(z=0.,w=1.)
        m = Obj(header=header, info=Obj(origin=Obj(orientation=q),resolution=.05,width=1,height=1),data=[0])
        p = Obj(header=header, pose=Obj(pose=Obj(position=Obj(x=0.,y=0.),orientation=q)))
        scan = Obj(header=Obj(frame_id="laser_frame",stamp=header.stamp), ranges=[1.]*361,scan_time=.12)
        now = time.monotonic()
        world.latest = {"/map":(now,m),"/mapping_pose":(now,p),"/mapping_scan":(now,scan)}
        self.assertEqual(world.read()[1], (0.,0.))
        scan.ranges[12] = .36
        with self.assertRaises(ValueError):
            world.read()
        scan.ranges[12] = 1.
        world.latest["/mapping_scan"] = (now-1,scan)
        with self.assertRaises(ValueError):
            world.read()

    def test_zero_allowed_when_stale(self):
        bus = object.__new__(explore.GuardedBus)
        def stale():
            raise ValueError("stale")
        bus.world = Obj(read=stale)
        with patch.object(explore.RosBus, "send") as send:
            with self.assertRaises(ValueError):
                bus.send((.08,0,0))
            bus.send(explore.ZERO)
            send.assert_called_once_with(explore.ZERO)


if __name__ == "__main__":
    unittest.main()
