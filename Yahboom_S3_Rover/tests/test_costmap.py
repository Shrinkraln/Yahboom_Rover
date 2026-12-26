import tempfile
import unittest
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"host"))
import costmap as cm


class CostmapTest(unittest.TestCase):
    def setUp(self):
        self.origin = (-1., -1., 0., .1)
        self.grid = np.zeros((21, 21), dtype=np.int8)
        self.grid[:, 0] = -1
        self.grid[:, 1] = 100

    def test_observations(self):
        layer = cm.Layer()
        layer.observe(1., (np.array([.05]), np.array([.05])))
        other = (np.array([2.]), np.array([2.]))
        layer.observe(100., other)
        def current():
            return cm.costs(self.grid, self.origin, (p for _, p in layer.frames), .3)
        self.assertEqual(current()[10, 10], 100)
        self.assertTrue(0 < current()[10, 11] < 100)
        for i in range(1, 13):
            layer.observe(100.+i*.5, other)
        self.assertEqual(current()[10, 10], 0)
        self.assertEqual(current()[10, 1], 100)
        self.assertEqual(current()[10, 0], -1)
        self.assertEqual(self.grid[10, 10], 0)

    def test_semantics(self):
        with tempfile.TemporaryDirectory() as d:
            f = Path(d)
            cm.snapshot(f, self.grid, self.origin)
            cm.mark(f, "客厅门口", .05, .05, ["客厅入口"], .3)
            for x in [-1.1, -.95, -.85, -.75]:
                with self.assertRaises(ValueError):
                    cm.mark(f, "门", x, .05, [], .3)
            cm.snapshot(f, self.grid, self.origin)
            self.assertEqual(cm.resolve(f, "去客厅入口")["name"], "客厅门口")
            cm.mark(f, "厨房", .55, .55, [], .3)
            with self.assertRaises(ValueError):
                cm.resolve(f, "厨房和客厅入口")

    def test_export_on_stop(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/"run"
            grid=np.array([[-1,0],[100,50]],dtype=np.int8)
            cost=np.array([[-1,30],[100,80]],dtype=np.int8)
            self.assertFalse(cm.save_result(path, None, None, None, .3))
            self.assertFalse(cm.save_result(path, grid*0-1, self.origin, cost, .3))
            self.assertFalse(path.exists())
            self.assertTrue(cm.save_result(path, grid, self.origin, cost, .3))
            self.assertEqual((path/"map.pgm").read_bytes(), b"P5\n2 2\n255\n"+bytes([0,205,205,254]))
            self.assertIn("image: map.pgm", (path/"map.yaml").read_text())
            with np.load(path/"map.npz") as saved:
                np.testing.assert_array_equal(saved["grid"],grid)
                np.testing.assert_array_equal(saved["cost"],cost)
            with self.assertRaises(FileExistsError):
                cm.save_result(path, grid, self.origin, cost, .3)

    def test_rotated(self):
        self.assertEqual(cm.cells(-.25, .75, (0., 0., np.pi/2, .5)), (1, 0))
