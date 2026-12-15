"""平面位姿 (x, y, yaw) 的運算，以及 Cartographer /start_trajectory 要的初始位置換算。"""
import glob
import math
import os
import re


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def compose(a, b):
    """a ∘ b：先做 b（在 a 的座標裡），再做 a。"""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), wrap(-a[2])


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def initial_pose(map_base, base_tracking=(0.0, 0.0, 0.0), map_reference=(0.0, 0.0, 0.0)):
    """/start_trajectory 的 initial_pose。

    Cartographer 要的不是「車身在地圖上的位置」，而是
        「追蹤座標（lua 的 tracking_frame）相對於凍結地圖軌跡第一個節點」的位置：
            inverse(T_map_reference) ∘ T_map_base ∘ T_base_tracking
    map_base：車身 base_link 在地圖上的位置（重定位找到的）
    base_tracking：base_link -> tracking_frame 的固定 TF（tracking_frame 就是 base_link 時是 0）
    map_reference：凍結軌跡第一個節點在地圖上的位置（/trajectory_query 的第一筆）
    """
    return compose(inverse(map_reference), compose(map_base, base_tracking))


def tracking_frame_from_lua(config_dir, basename, _depth=0):
    """從 Cartographer 的 lua 設定讀 tracking_frame（會跟著 include 找）。找不到回傳 None。"""
    try:
        with open(os.path.join(config_dir, basename), encoding='utf-8') as f:
            text = re.sub(r'--.*', '', f.read())
    except OSError:
        return None
    m = re.search(r'tracking_frame\s*=\s*"([^"]+)"', text)
    if m:
        return m.group(1)
    if _depth < 3:
        for inc in re.findall(r'include\s+"([^"]+)"', text):
            r = tracking_frame_from_lua(config_dir, inc, _depth + 1)
            if r:
                return r
    return None


def find_map(path=None, received_dir='~/maps/v2v_received'):
    """回傳 dict(pbstream, yaml, centerline, dir)。

    path 可以是 .yaml、.pbstream 或資料夾；沒給就用 received_dir 底下最新收到的地圖包。
    """
    if not path:
        root = os.path.expanduser(received_dir)
        dirs = [d for d in glob.glob(os.path.join(glob.escape(root), '*', ''))
                if glob.glob(os.path.join(glob.escape(d), '*.pbstream'))]
        if not dirs:
            raise FileNotFoundError(f'{root} 裡沒有收到的地圖包（先請對方傳地圖，或用 --map 指定）')
        path = max(dirs, key=os.path.getmtime)
    path = os.path.abspath(os.path.expanduser(path))
    if os.path.isdir(path):
        pbs = sorted(glob.glob(os.path.join(glob.escape(path), '*.pbstream')), key=os.path.getmtime)
        if not pbs:
            raise FileNotFoundError(f'{path} 裡沒有 .pbstream')
        path = pbs[-1]
    stem, ext = os.path.splitext(path)
    if ext not in ('.yaml', '.pbstream'):
        raise ValueError(f'地圖要給 .yaml、.pbstream 或資料夾：{path}')
    out = {'dir': os.path.dirname(path), 'pbstream': stem + '.pbstream', 'yaml': stem + '.yaml'}
    if not os.path.isfile(out['yaml']):
        raise FileNotFoundError(f'找不到 {out["yaml"]}（重定位要用跟 .pbstream 同名的 .yaml / .pgm）')
    cl = [c for c in sorted(glob.glob(glob.escape(stem) + '_centerline*.csv'))]
    main = [c for c in cl if c == stem + '_centerline.csv']
    out['centerline'] = (main or cl or [''])[0]
    return out
