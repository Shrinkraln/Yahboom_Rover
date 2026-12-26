"""语义地图：相机检测投影、雷达骨架锚定、聚合与 semantic.json。

采集流程（两段式）：
1. 雷达先扫描建图，保存静态栅格/代价图（map.npz）——语义层的位置骨架；
2. 相机在已知位姿下识别物品（tools/semantic_pass.py 记录
   {stamp, pose, detections} jsonl），随后用本模块离线投影聚合。

坐标约定：地图为 2 m 场地坐标（米）；车体 x 前、y 左、z 上；图像 x 右、y 下；
相机外参 (fwd, left, up) 米，yaw 相对车头（弧度，左正），pitch 为正表示低头。
检测框为归一化 0..1。语义结果只做标签层，不参与避障和限域检查。
"""
import json
import math
import os
from pathlib import Path

import numpy as np

VALID_SOURCES = ("ground", "grid")


def camera_ray(pixel, pose, camera, calib):
    """像素 (u, v) → 世界坐标下的相机光心 G 与单位方向 d。

    pose=(x, y, yaw)；camera=(fwd, left, up, yaw_cam, pitch)；calib=(fx, fy, cx, cy)。
    """
    x, y, a = pose
    fwd, left, up, yc, pitch = camera
    fx, fy, cx, cy = calib
    u, v = pixel
    hc = (math.cos(a+yc), math.sin(a+yc), 0.)
    rc = (-math.sin(a+yc), math.cos(a+yc), 0.)
    zc = (math.cos(pitch)*hc[0], math.cos(pitch)*hc[1], -math.sin(pitch))
    dc = (math.sin(pitch)*hc[0], math.sin(pitch)*hc[1], -math.cos(pitch))
    d = np.asarray([(u-cx)/fx*rc[i]+(v-cy)/fy*dc[i]+zc[i] for i in range(3)])
    d = d/np.linalg.norm(d)
    g = np.asarray([x+fwd*hc[0]+left*rc[0], y+fwd*hc[1]+left*rc[1], up])
    return g, d


def project_detection(box, size, pose, camera, calib):
    """归一化框 → 框底中心视线与地面 (z=0) 的交点；地平线以上返回 None。"""
    u = (box[0]+box[2])/2*size[0]
    v = box[3]*size[1]
    g, d = camera_ray((u, v), pose, camera, calib)
    if d[2] >= -1e-9:
        return None
    t = -g[2]/d[2]
    return (g[0]+t*d[0], g[1]+t*d[1])


def snap_depth(point, g, d, grid, tol=.30):
    """沿射线把投影点深度锚定到保存地图的障碍/未知格（静态雷达骨架）。

    首个占据/未知格比投影点近（超过 tol）时认为目标贴着该格，返回格心；
    否则保持投影点。grid 为 (40, 40) 栅格，格值 <0 或 >25 视为实体。
    """
    grid = np.asarray(grid)
    if grid.size == 0:
        return point
    origin = np.asarray(g)
    target = np.asarray([point[0], point[1], 0.])
    dist = float(np.linalg.norm(target-origin))
    for t in np.arange(0., dist+.21, .025):
        q = origin+d*(t if t <= dist else dist)
        col, row = int(q[0]/.05), int(q[1]/.05)
        if 0 <= col < grid.shape[1] and 0 <= row < grid.shape[0] and (grid[row, col] < 0 or grid[row, col] > 25):
            if dist-t > tol:
                centre = ((col+.5)*.05, (row+.5)*.05)
                return centre
            return point
    return point


def cluster(projected, tol=.15):
    """[(label, score, x, y, stamp_s, source)] → 按标签与距离贪心合并。"""
    merged = []
    for label, score, x, y, stamp_s, source in sorted(projected, key=lambda e: -e[1]):
        for m in merged:
            if m["label"] == label and math.hypot(m["x"]-x, m["y"]-y) < tol:
                m["score"] = max(m["score"], score)
                m["count"] += 1
                m["stamp_s"] = max(m["stamp_s"], stamp_s)
                break
        else:
            merged.append(dict(label=label, score=float(score), x=float(x), y=float(y),
                               count=1, stamp_s=float(stamp_s), source=source))
    return merged


def read_semantic(folder):
    path = Path(folder)/"semantic.json"
    if not path.exists():
        return []
    data = json.loads(path.read_text())
    for e in data:
        if not (isinstance(e, dict) and isinstance(e.get("label"), str) and e["label"].strip()
                and math.isfinite(e.get("score", math.nan)) and 0 <= e["score"] <= 1
                and all(math.isfinite(e.get(k, math.nan)) for k in ("x", "y"))
                and e.get("source") in VALID_SOURCES):
            raise ValueError("semantic.json 条目无效")
    return data


def write_semantic(folder, entries):
    folder = Path(folder)
    tmp = folder/"semantic.tmp"
    tmp.write_text(json.dumps(entries, ensure_ascii=False, indent=2))
    os.replace(tmp, folder/"semantic.json")


def resolve_semantic(entries, query):
    """按标签查询语义层，返回 (x, y) 或抛 ValueError。大小写不敏感，取置信度最高。"""
    q = query.strip().lower()
    hits = [e for e in entries if e["label"].lower() == q]
    if not hits:
        raise ValueError(f"语义目标 {query} 不存在")
    best = max(hits, key=lambda e: e["score"])
    return best["x"], best["y"]


def build(folder, samples, camera, calib, size, tol=.15):
    """jsonl 样本 → 投影（地面假设）→ 栅格锚定 → 聚合 → semantic.json。

    samples: [{"stamp_s", "pose": [x,y,yaw], "detections": [{"label","score","box"}]}]
    返回写入的条目列表。
    """
    from costmap import read_map
    grid, _ = read_map(Path(folder))
    projected = []
    for s in samples:
        pose = s["pose"]
        for d in s["detections"]:
            hit = project_detection(d["box"], size, pose, camera, calib)
            if hit is None:
                continue
            g, ray = camera_ray(((d["box"][0]+d["box"][2])/2*size[0], d["box"][3]*size[1]),
                                pose, camera, calib)
            point = snap_depth(hit, g, ray, grid, tol)
            source = "grid" if point is not hit else "ground"
            projected.append((d["label"], d["score"], point[0], point[1],
                              s["stamp_s"], source))
    entries = cluster(projected, tol)
    write_semantic(folder, entries)
    return entries


def main():
    import argparse
    p = argparse.ArgumentParser(description="语义样本投影聚合：session.jsonl → 地图目录/semantic.json")
    p.add_argument("session", help="semantic_pass.py 记录的 jsonl")
    p.add_argument("folder", help="地图目录（含 map.npz，用于深度锚定）")
    p.add_argument("--camera", nargs=5, type=float, metavar=("FWD_M", "LEFT_M", "UP_M", "YAW_DEG", "PITCH_DEG"),
                   required=True, help="相机外参：相对车心 前/左/上（米）、偏航与俯仰（度，俯仰正=低头）")
    p.add_argument("--calib", nargs=4, type=float, metavar=("FX", "FY", "CX", "CY"),
                   required=True, help="相机内参（像素）")
    p.add_argument("--size", nargs=2, type=int, metavar=("W", "H"), default=(640, 480),
                   help="图像尺寸，默认 640 480")
    p.add_argument("--tol", type=float, default=.15, help="同类合并半径（米）")
    args = p.parse_args()
    fwd, left, up, yaw_deg, pitch_deg = args.camera
    camera = (fwd, left, up, math.radians(yaw_deg), math.radians(pitch_deg))
    samples = []
    for line in Path(args.session).read_text().splitlines():
        if not line.strip():
            continue
        try:
            row = json.loads(line)
            if all(k in row for k in ("stamp_s", "pose", "detections")):
                samples.append(row)
        except ValueError:
            continue
    entries = build(Path(args.folder), samples, camera, tuple(args.calib),
                    tuple(args.size), args.tol)
    print(f"写入 {len(entries)} 个语义条目到 {args.folder}/semantic.json")
    for e in entries:
        print(f"  {e['label']} ({e['x']:.2f}, {e['y']:.2f}) score={e['score']:.2f} "
              f"count={e['count']} source={e['source']}")


if __name__ == "__main__":
    main()
