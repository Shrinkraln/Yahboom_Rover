"""Disc-footprint A* and collision checks in the fixed survey map (metres)."""
import heapq
import math
from pathlib import Path

import numpy as np

from arena import EDGE, GRID_SIZES, SIDE
from costmap import costs, places, read_map
from semantic import read_semantic, resolve_semantic


def clear_segment(points, start, end, radius):
    """Check a swept disc against point obstacles, including both endpoints."""
    if not len(points):
        return True
    dx, dy = end[0]-start[0], end[1]-start[1]
    x, y = points[:, 0]-start[0], points[:, 1]-start[1]
    t = np.clip((x*dx+y*dy)/(dx*dx+dy*dy), 0, 1) if dx or dy else 0.
    return bool(np.all((x-t*dx)**2+(y-t*dy)**2 > radius**2))


class Arena:
    def __init__(self, directory, clearance):
        folder = Path(directory)
        self.grid, origin = read_map(folder)
        self.size = self.grid.shape[0] if self.grid.ndim == 2 else 0
        self.res = SIDE/self.size if self.size else 0
        if (self.size not in GRID_SIZES or self.grid.shape != (self.size, self.size) or self.grid.dtype.kind not in 'iu'
                or self.grid.min() < -1 or self.grid.max() > 100
                or origin.shape != (4,) or not np.allclose(origin, (0, 0, 0, self.res), rtol=0, atol=1e-7)):
            raise ValueError("需要原点 (0,0)、100×100 或 40×40 的建图快照")
        self.clearance = clearance = max(EDGE, clearance)
        self.folder = folder

        # Every non-free cell is covered by its circumcircle, even at corners.
        unknown = (self.grid < 0) | (self.grid > 25)
        self.blocked = (np.argwhere(unknown)[:, ::-1]+.5)*self.res
        self.pad = clearance + self.res/math.sqrt(2)
        self.landmarks = costs(self.grid, origin, [], .11)
        risk = costs(np.where(unknown, 100, 0).astype(np.int8), origin, [], self.pad+.01)
        row, col = np.indices(self.grid.shape)
        edge = (np.minimum.reduce([row, col, self.size-1-row, self.size-1-col])+.5)*self.res
        # Rounding up the buffer also covers the sag between adjacent centres.
        self.free = (risk == 0) & (edge > clearance)
        self.display = np.where(self.grid < 0, -1, np.where(edge <= clearance, 99, risk))
        self.display[self.grid >= 65] = 100

    @property
    def labels(self):
        labels = places(self.folder)
        for p in labels:
            if (p["frame"] != "map" or not all(math.isfinite(p[k]) for k in ("x", "y"))
                    or not all(isinstance(n, str) and n.strip() for n in [p["name"], *p["aliases"]])):
                raise ValueError("地点数据无效")
        return labels

    @property
    def semantics(self):
        return read_semantic(self.folder)

    def target(self, data):
        if type(data) is dict and set(data) == {"place"} and type(data["place"]) is str:
            found = [p for p in self.labels if data["place"] in [p["name"], *p["aliases"]]]
            if len(found) != 1:
                raise ValueError("请输入唯一的完整地点名或别名")
            return found[0]["x"], found[0]["y"]
        if type(data) is dict and set(data) == {"semantic"} and type(data["semantic"]) is str:
            # 语义目标是标签层：导航前的净空与障碍检查仍然照常。
            return resolve_semantic(self.semantics, data["semantic"])
        if (type(data) is not dict or set(data) != {"x", "y"}
                or any(type(z) not in (int, float) or not 0 <= z < SIDE for z in data.values())):
            raise ValueError("目标须在 2 m 地图内")
        return data["x"], data["y"]

    def clear(self, a, b, hits=()):
        return (all(self.clearance < z < SIDE-self.clearance for z in (*a, *b))
                and clear_segment(self.blocked, a, b, self.pad)
                and clear_segment(hits, a, b, self.clearance))

    def plan(self, start, goal, hits=()):
        for point, name in ((start, "起点"), (goal, "目标")):
            if not self.clear(point, point, hits):
                raise ValueError(name+"靠近边界、障碍或未知区，净空不足")
        if self.clear(start, goal, hits):
            return [start, goal]

        def centre(cell):
            return tuple((v+.5)*self.res for v in cell)

        free = self.free.copy()
        if len(hits):
            row, col = np.indices(free.shape)
            for x, y in hits:
                free &= ((col+.5)*self.res-x)**2+((row+.5)*self.res-y)**2 > (self.clearance+.01)**2

        def usable(x, y):
            return 0 <= x < self.size and 0 <= y < self.size and free[y, x]

        def connect(point):
            i, j = (math.floor(v/self.res) for v in point)
            # Connect exact metre coordinates without snapping across a wall.
            return [(x, y) for x in range(i-1, i+2) for y in range(j-1, j+2)
                    if usable(x, y) and self.clear(point, centre((x, y)), hits)]

        ends = set(connect(goal))
        parent, best, queue = {}, {}, []
        for cell in connect(start):
            d = math.dist(start, centre(cell))
            best[cell], parent[cell] = d, None
            heapq.heappush(queue, (d+math.dist(centre(cell), goal), d, cell))
        while queue and ends:
            _, d, cell = heapq.heappop(queue)
            if d > best[cell]:
                continue
            if cell in ends:
                chain = [goal]
                while cell is not None:
                    chain.append(centre(cell))
                    cell = parent[cell]
                result = [start]
                while chain:
                    for i, point in enumerate(chain):
                        if self.clear(result[-1], point, hits):
                            result.append(point)
                            del chain[i:]
                            break
                    else:
                        raise ValueError("路径净空复核失败")
                return result
            x, y = cell
            for dx, dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                nxt = x+dx, y+dy
                if not (usable(*nxt) and usable(x+dx, y) and usable(x, y+dy)):
                    continue
                nd = d+self.res*math.hypot(dx, dy)
                if nd < best.get(nxt, math.inf):
                    best[nxt], parent[nxt] = nd, cell
                    heapq.heappush(queue, (nd+math.dist(centre(nxt), goal), nd, nxt))
        raise ValueError("没有足够宽的已知通路，请补图或更换目标")
