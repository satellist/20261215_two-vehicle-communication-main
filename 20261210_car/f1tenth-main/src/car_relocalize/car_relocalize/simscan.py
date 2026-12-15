"""用地圖做光線投射，產生「假雷達」（測試用，不需要車）。"""
import math

import numpy as np


def raycast(grid, pose, fov_deg=270.0, n=541, max_range=8.0, noise=0.0, rng=None, step=None):
    """回傳 (ranges, angle_min, angle_increment)。pose = 雷達在地圖上的 (x, y, yaw)。
    打不到牆（超過 max_range 或跑出地圖）的光束回傳 inf。"""
    step = step or grid.res * 0.5
    fov = math.radians(fov_deg)
    angles = np.linspace(-fov / 2, fov / 2, n)
    a = pose[2] + angles
    dist = np.arange(step, max_range, step)
    x = pose[0] + np.outer(np.cos(a), dist)
    y = pose[1] + np.outer(np.sin(a), dist)
    col = np.floor((x - grid.ox) / grid.res).astype(np.int64)
    row = np.floor((y - grid.oy) / grid.res).astype(np.int64)
    inside = (col >= 0) & (col < grid.w) & (row >= 0) & (row < grid.h)
    hit = np.zeros(col.shape, dtype=bool)
    hit[inside] = grid.occ[row[inside], col[inside]]
    first = hit.argmax(axis=1)
    r = np.where(hit.any(axis=1), dist[first], np.inf)
    if noise and rng is not None:
        r = r + rng.normal(0.0, noise, r.shape)
    return r, float(angles[0]), float(angles[1] - angles[0])


def random_free_pose(grid, rng, clearance=0.25):
    """在可走、離牆至少 clearance 的地方隨機取一個位姿。"""
    from .core import distance_to_walls
    ok = grid.free & (distance_to_walls(grid.occ, grid.res) >= clearance)
    idx = np.flatnonzero(ok)
    r, c = divmod(int(rng.choice(idx)), grid.w)
    return (grid.ox + (c + 0.5) * grid.res, grid.oy + (r + 0.5) * grid.res,
            float(rng.uniform(-math.pi, math.pi)))
