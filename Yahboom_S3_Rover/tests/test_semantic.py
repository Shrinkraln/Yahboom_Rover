"""Semantic layer: projection, grid snap, clustering, io, target resolution."""
import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "host"))
import numpy as np
from costmap import snapshot
from route import Arena
from semantic import (build, camera_ray, cluster, project_detection,
                      read_semantic, resolve_semantic, snap_depth, write_semantic)


def close(a, b, tol=1e-6):
    return abs(a-b) <= tol


class ProjectionTest(unittest.TestCase):
    def test_straight_down(self):
        # 俯仰 90°（垂直向下）：图像中心应落在相机正下方。
        g, d = camera_ray((100, 100), (1., 1., 0.), (0.1, 0.2, 0.5, 0., math.pi/2),
                          (100., 100., 100., 100.))
        self.assertTrue(close(d[0], 0) and close(d[1], 0) and close(d[2], -1))
        self.assertTrue(close(g[0], 1.1) and close(g[1], 1.2) and close(g[2], .5))

    def test_ground_point_and_horizon(self):
        camera = (0., 0., 0.5, 0., math.radians(30))
        calib = (100., 100., 100., 100.)
        hit = project_detection([.4, .6, .6, .8], (200, 200), (0., 0., 0.), camera, calib)
        self.assertIsNotNone(hit)
        x, y = hit
        # 正前、居中：y 应为 0，x 随框底靠近地平线而增大。
        self.assertTrue(close(y, 0, 1e-6) and x > 0)
        near = project_detection([.4, .4, .6, .5], (200, 200), (0., 0., 0.), camera, calib)
        self.assertGreater(near[0], x)
        # 地平线在图像中线之上（俯仰 30° 时 v≈42）：框底高于地平线没有地面交点。
        self.assertIsNone(project_detection([.4, .05, .6, .12], (200, 200),
                                            (0., 0., 0.), camera, calib))

    def test_yaw_rotates_ray(self):
        # 相机偏航 90°（朝左），俯仰 90°：光心平移也随车头坐标系旋转。
        g, _ = camera_ray((100, 100), (1., 1., 0.), (0.3, 0., 0.5, math.pi/2, math.pi/2),
                          (100., 100., 100., 100.))
        self.assertTrue(close(g[0], 1., 1e-6) and close(g[1], 1.3, 1e-6))


class SnapTest(unittest.TestCase):
    def setUp(self):
        self.grid = np.zeros((40, 40), dtype=np.int8)
        self.grid[18:22, 20] = 100        # x=1.025 m 处一列墙
        self.grid[0, 0] = -1              # 未知格

    def test_snap_to_wall(self):
        g = np.asarray([0., 1., .3])
        d = np.asarray([1., 0., 0.])
        # 首个占据格中心即锚定点（5 cm 分辨率内）。
        point = snap_depth((1.6, 1.), g, d, self.grid)
        self.assertTrue(close(point[0], 1.025) and close(point[1], 1.025), point)

    def test_keep_before_wall(self):
        g = np.asarray([0., 1., .3])
        d = np.asarray([1., 0., 0.])
        self.assertEqual(snap_depth((0.8, 1.), g, d, self.grid), (0.8, 1.))

    def test_wall_near_projection_is_not_snapped(self):
        # 投影点贴近墙（差 < tol）保持原样，避免把目标推到墙后。
        g = np.asarray([0., 1., .3])
        d = np.asarray([1., 0., 0.])
        self.assertEqual(snap_depth((1.15, 1.), g, d, self.grid), (1.15, 1.))


class SemanticIOTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        snapshot(self.folder, np.zeros((40, 40), dtype=np.int8), (0., 0., 0., .05))

    def test_roundtrip_and_resolve(self):
        entries = [dict(label="bottle", score=.9, x=1.2, y=1.3, count=3,
                        stamp_s=100., source="ground"),
                   dict(label="person", score=.6, x=.8, y=.8, count=1,
                        stamp_s=100., source="grid")]
        write_semantic(self.folder, entries)
        self.assertEqual(read_semantic(self.folder), entries)
        self.assertEqual(resolve_semantic(entries, "Bottle"), (1.2, 1.3))
        with self.assertRaises(ValueError):
            resolve_semantic(entries, "cat")
        bad = dict(label="", score=2., x=1., y=1., source="ground")
        write_semantic(self.folder, [bad])
        with self.assertRaises(ValueError):
            read_semantic(self.folder)

    def test_cluster(self):
        rows = [("bottle", .9, 1., 1., 10., "ground"),
                ("bottle", .8, 1.02, 1.01, 11., "ground"),
                ("bottle", .7, 1.03, .99, 12., "grid"),
                ("bottle", .9, 1.8, 1.8, 13., "ground"),
                ("person", .9, 1., 1., 14., "ground")]
        merged = cluster(rows, .15)
        self.assertEqual(len(merged), 3)
        counts = sorted(e["count"] for e in merged if e["label"] == "bottle")
        self.assertEqual(counts, [1, 3])                   # 近处三个并成一个，远处独立
        self.assertEqual([e["count"] for e in merged if e["label"] == "person"], [1])
        self.assertEqual(max(e["score"] for e in merged if e["label"] == "bottle"), .9)

    def test_build_pipeline(self):
        camera = (0., 0., 0.5, 0., math.radians(30))
        samples = [{"stamp_s": 100., "pose": [0., 0., 0.],
                    "detections": [{"label": "bottle", "score": .9,
                                    "box": [.4, .6, .6, .8]}]},
                   {"stamp_s": 101., "pose": [0., 0., 0.],
                    "detections": [{"label": "bottle", "score": .8,
                                    "box": [.4, .6, .6, .8]},
                                   {"label": "person", "score": .5,
                                    "box": [.4, .05, .6, .12]}]}]
        entries = build(self.folder, samples, camera, (100., 100., 100., 100.), (200, 200))
        self.assertEqual([e["label"] for e in entries], ["bottle"])   # person 在地平线上被跳过
        self.assertEqual(entries[0]["count"], 2)
        self.assertEqual(read_semantic(self.folder), entries)

    def test_route_semantic_target(self):
        write_semantic(self.folder, [dict(label="bottle", score=.9, x=1.2, y=1.3,
                                          count=1, stamp_s=100., source="grid")])
        arena = Arena(self.folder, .25)
        self.assertEqual(arena.target({"semantic": "bottle"}), (1.2, 1.3))
        with self.assertRaises(ValueError):
            arena.target({"semantic": "cat"})
        with self.assertRaises(ValueError):
            arena.target({"place": "bottle"})
        # 没有语义层时仍可点导航。
        (Path(self.folder)/"semantic.json").unlink()
        arena = Arena(self.folder, .25)
        self.assertEqual(arena.target({"x": .8, "y": .9}), (.8, .9))


if __name__ == "__main__":
    unittest.main()
