"""全域重定位：座標換算、lua 解析、在真的地圖上從隨機位置找回位置。"""
import glob
import math
import os
from pathlib import Path

import numpy as np
import pytest

from car_relocalize import poses
from car_relocalize.core import GridMap, Relocalizer, assess, scan_to_points
from car_relocalize.simscan import random_free_pose, raycast

ROOT = Path(__file__).resolve().parents[4]          # <根目錄>/f1tenth-main/src/car_relocalize/test
MAPS = sorted(glob.glob(os.path.join(glob.escape(str(ROOT)), 'map', 'map_2*.yaml')))


def test_pose_algebra():
    a, b = (1.0, 2.0, 0.7), (0.3, -0.4, -1.2)
    i = poses.compose(a, poses.inverse(a))
    assert i == pytest.approx((0, 0, 0), abs=1e-12)
    assert poses.compose(poses.inverse(a), poses.compose(a, b)) == pytest.approx(b)
    # 朝 +y 的車，車身後方 0.1 m 的 IMU 在地圖上是 y 少 0.1
    assert poses.compose((1.0, 2.0, math.pi / 2), (-0.1, 0.0, 0.0)) == pytest.approx((1.0, 1.9, math.pi / 2))


def test_initial_pose_for_both_cars():
    base = (2.0, 1.0, math.pi / 2)
    # 我們這台：追蹤座標就是 base_link，地圖起點在原點 -> 直接是地圖座標
    assert poses.initial_pose(base) == pytest.approx(base)
    # 另一台：追蹤座標是 IMU（車身後方 0.1 m），地圖第一個節點不在原點、也有轉角
    ref = (0.079296, 0.086504, 0.05)
    ip = poses.initial_pose(base, (-0.1, 0.0, 0.0), ref)
    # 反過來驗證：ref ∘ ip 必須等於 IMU 在地圖上的位置
    assert poses.compose(ref, ip) == pytest.approx((2.0, 0.9, math.pi / 2))


def test_tracking_frame_from_lua(tmp_path):
    (tmp_path / 'hokuyo_2d.lua').write_text(
        'options = {\n  map_frame = "map",\n  tracking_frame = "imu",  -- imu / base_link\n}\n')
    (tmp_path / 'loc.lua').write_text('include "hokuyo_2d.lua"\n-- tracking_frame = "nope"\nreturn options\n')
    assert poses.tracking_frame_from_lua(str(tmp_path), 'loc.lua') == 'imu'
    assert poses.tracking_frame_from_lua(str(tmp_path), 'missing.lua') is None
    # 兩台車實際的設定檔
    ours = ROOT / 'f1tenth-main/src/my_cartographer_config/config'
    if ours.is_dir():
        assert poses.tracking_frame_from_lua(str(ours), 'hokuyo_2d_localization.lua') == 'base_link'


def test_find_map(tmp_path):
    with pytest.raises(FileNotFoundError):
        poses.find_map('', str(tmp_path))
    old, new = tmp_path / 'map_a_11111111', tmp_path / 'map_b_22222222'
    for d, stem, t in ((old, 'map_a', 100), (new, 'map_b', 200)):
        d.mkdir()
        for n in (f'{stem}.pbstream', f'{stem}.yaml', f'{stem}.pgm', f'{stem}_centerline_reversed.csv',
                  f'{stem}_centerline.csv'):
            (d / n).write_text('x')
        os.utime(d, (t, t))
    m = poses.find_map('', str(tmp_path))                 # 最新收到的
    assert m['pbstream'] == str(new / 'map_b.pbstream') and m['centerline'] == str(new / 'map_b_centerline.csv')
    assert poses.find_map(str(old), str(tmp_path))['yaml'] == str(old / 'map_a.yaml')
    assert poses.find_map(str(old / 'map_a.pbstream'))['yaml'] == str(old / 'map_a.yaml')
    (old / 'map_a.yaml').unlink()
    with pytest.raises(FileNotFoundError):
        poses.find_map(str(old))


# 雷達規格：我們這台（UST-10LX 270°）；另一台的設定是序列埠 Hokuyo、lua 最遠 5 m，用比較差的規格測
LIDARS = {'270deg_8m': dict(fov_deg=270.0, n=541, max_range=8.0),
          '240deg_5m': dict(fov_deg=240.0, n=341, max_range=5.0)}
LASER_IN_BASE = {'ours': (0.275, 0.0, 0.0369), 'other': (0.11, 0.0, 0.0)}


@pytest.mark.skipif(not MAPS, reason='沒有地圖檔')
@pytest.mark.parametrize('lidar', sorted(LIDARS))
@pytest.mark.parametrize('map_yaml', MAPS, ids=[os.path.basename(m) for m in MAPS])
def test_random_pose_recovery(map_yaml, lidar):
    """車子放在賽道任意位置：要嘛找到正確位置，要嘛說「有歧義 / 不確定」，不可以很有把握地給錯的位置。"""
    grid = GridMap.from_yaml(map_yaml)
    rl = Relocalizer(grid)
    rng = np.random.default_rng(7)
    laser = LASER_IN_BASE['ours' if lidar.startswith('270') else 'other']
    n, right, unsure, wrong = 12, 0, 0, []
    for _ in range(n):
        base = random_free_pose(grid, rng)
        r, a0, da = raycast(grid, poses.compose(base, laser), noise=0.01, rng=rng, **LIDARS[lidar])
        pts = scan_to_points(r, a0, da, laser, max_range=LIDARS[lidar]['max_range'])
        cands = rl.search(pts)
        level, _ = assess(cands)
        c = cands[0]
        good = math.hypot(c.x - base[0], c.y - base[1]) < 0.10 and abs(poses.wrap(c.yaw - base[2])) < math.radians(3)
        if level != 'ok':
            unsure += 1
        elif good:
            right += 1
        else:
            wrong.append((base, c))
    print(f'\n{os.path.basename(map_yaml)} {lidar}: 正確 {right}/{n}，不確定 {unsure}，有把握但錯 {len(wrong)}')
    assert not wrong
    assert right >= n * 0.6
