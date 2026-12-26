import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"host"))
from costmap import mark, snapshot
from route import Arena


class Routes(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.grid = np.zeros((40, 40), dtype=np.int8)
        self.origin = (0., 0., 0., .05)

    def arena(self):
        snapshot(self.folder, self.grid, self.origin)
        return Arena(self.folder, .25)

    def test_metres_and_exact_names(self):
        self.arena()
        mark(self.folder, "纸箱旁", 1.413, .74, ["A"], .3)
        a = self.arena()
        goal = a.target({"place":"A"})
        self.assertEqual(a.plan((.8, .8), goal), [(.8, .8), (1.413, .74)])
        for data in ({"place":"不要去A"}, {"x":True,"y":.9}, {"x":float('nan'),"y":.9}, {}):
            with self.assertRaises(ValueError):
                a.target(data)

    def test_detour_with_footprint(self):
        self.grid[:20, 20] = 100
        a = self.arena()
        path = a.plan((.52, .8), (1.55, .8))
        self.assertGreater(max(p[1] for p in path), 1.25)
        self.assertTrue(all(a.clear(p,q) for p,q in zip(path,path[1:])))

    def test_live_hit_and_no_saved_transients(self):
        self.grid[0,0] = 100
        snapshot(self.folder, self.grid, self.origin, np.full_like(self.grid, 100))
        a = Arena(self.folder, .25)
        self.assertEqual(len(a.plan((.5,.8), (1.5,.8))), 2)
        self.assertGreater(len(a.plan((.5,.8), (1.5,.8), np.array([[1.,.8]]))), 2)

    def test_unknown_narrow_gap_and_edges(self):
        self.grid[:, 20] = -1
        self.grid[15:24, 20] = 0
        a = self.arena()
        for point in ((1.5, .8), (.25, .7), (.9, .7), (2., 1.), (.5, float('nan'))):
            with self.assertRaises(ValueError):
                a.plan((.5, .8), point)
        self.grid[:, 20] = 26
        with self.assertRaises(ValueError):
            self.arena().plan((.5, .8), (1.5, .8))

    def test_wrong_geometry(self):
        self.origin = (-1., -1., 0., .05)
        with self.assertRaises(ValueError):
            self.arena()
