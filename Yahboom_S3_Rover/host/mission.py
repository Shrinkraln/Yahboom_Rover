"""One explicit map address, one action. No model can fill in missing coordinates."""
import math
import re
from dataclasses import dataclass
import numpy as np
from arena import EDGE, SIDE
from route import clear_segment

NUM = r"[0-9](?:\.[0-9]{1,4})?"
COMMAND = re.compile(
    rf"\s*去\s*[(（]\s*({NUM})\s*[,，]\s*({NUM})\s*[)）]\s*(?:点\s*)?"
    r"(转圈|拍照)\s*[。！!]?\s*")
LABELS = ("黑色水杯", "木纸箱", "黄色障碍物")
MIN_RANGE, MAX_RANGE = .35, .70


@dataclass(frozen=True)
class Mission:
    target: tuple
    action: str

    @classmethod
    def parse(cls, data):
        if isinstance(data, dict) and set(data)=={"text"} and isinstance(data["text"], str):
            m = COMMAND.fullmatch(data["text"]) if len(data["text"]) < 100 else None
            if not m:
                raise ValueError("须完整指定一个坐标和动作，例如 去(1.2,1)点转圈 或 去(1,1)拍照")
            x,y,action = m.groups()
            target = float(x), float(y)
        elif (isinstance(data, dict) and set(data)=={"x","y"}
              and all(type(v) in (int,float) for v in data.values())):
            target, action = (data["x"],data["y"]), "导航"
        else:
            raise ValueError("请指定唯一的地图坐标，禁止用地名或标签代替")
        if not all(EDGE <= z <= SIDE-EDGE for z in target):
            raise ValueError("坐标超出 0.20～1.80 m 安全边界")
        return cls(target,action)

    def obstacles(self, hits):
        if self.action != "拍照":
            return hits
        # A small cup may be below the laser plane. Never drive through it.
        return np.vstack((np.asarray(hits).reshape(-1,2), self.target))

    def visible(self, arena, point, hits):
        distance = math.dist(point,self.target)
        if not MIN_RANGE <= distance <= MAX_RANGE:
            return False
        # Allow the target itself to occupy the final 12 cm of the ray.
        end = tuple(z+(v-z)*.12/distance for z,v in zip(self.target,point))
        return (clear_segment(arena.blocked,point,end,arena.res/math.sqrt(2))
                and clear_segment(hits,point,end,.03))

    def plan(self, arena, pos, hits):
        start = pos[:2]
        if self.action != "拍照":
            return arena.plan(start,self.target,hits)
        x,y = self.target
        obstacles = self.obstacles(hits)
        candidates = [start] if .4 <= math.dist(start,self.target) <= .64 else []
        for radius in (.42,.52,.64):
            for i in range(24):
                a = i*math.tau/24
                candidates.append((x-radius*math.cos(a),y-radius*math.sin(a)))
        def cost(p):
            heading = math.atan2(y-p[1],x-p[0])
            return math.dist(start,p)+.12*abs(math.remainder(heading-pos[2],math.tau))
        attempts = 0
        for point in sorted(candidates, key=cost):
            if not (arena.clear(point,point,obstacles) and self.visible(arena,point,hits)):
                continue
            try:
                return arena.plan(start,point,obstacles)
            except ValueError:
                attempts += 1
                if attempts >= 12:
                    break
        raise ValueError("未找到可达、视线无遮挡且净空合格的拍摄点")
