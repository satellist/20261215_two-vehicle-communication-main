"""從地圖影像算賽道中心線：到內牆（島）和到外牆「等距離」的那條封閉曲線。

2026-12-03 改寫。舊算法（最大兩個白色輪廓逐點取中點）在兩種情況會算出穿過島的線：
  1. 島是「空心」的（雷達掃到島的內側，黑色內牆裡面還有一圈白色）；
  2. 內牆只有 1~2 格寬，被形態學 close 抹掉。
新算法先把島整個填實，所以不受這兩點影響，賽道寬度不均勻也可以。
"""
import numpy as np
import cv2
from scipy.interpolate import splev, splprep
from scipy.ndimage import binary_fill_holes, distance_transform_edt

FREE_MIN = 250        # pgm 灰階 >= 這個值 = 可走


class CenterlineError(Exception):
    pass


def compute(img, res, origin_x, origin_y, n_points=500, smooth=0.03, clockwise=True):
    """img：pgm 灰階（上方 = y 最大）。回傳 (Nx2 世界座標點, 資訊 dict)。"""
    h, w = img.shape
    free = img >= FREE_MIN
    # 賽道 = 最大的一塊可走區
    n, lab = cv2.connectedComponents(free.astype(np.uint8), connectivity=4)
    if n < 2:
        raise CenterlineError('地圖上沒有可走的區域')
    sizes = np.bincount(lab.ravel())
    sizes[0] = 0
    track = lab == sizes.argmax()
    # 外面 = 從影像邊界連得到的「非賽道」；島 = 被賽道包住的其他東西（空心的也整個算進來）
    pad = np.pad(~track, 1, constant_values=True).astype(np.uint8)
    _, lab_o = cv2.connectedComponents(pad, connectivity=8)
    outside = (lab_o == lab_o[0, 0])[1:-1, 1:-1]
    enclosed = binary_fill_holes(~outside) & ~track
    n_i, lab_i = cv2.connectedComponents(enclosed.astype(np.uint8), connectivity=8)
    if n_i < 2:
        raise CenterlineError('找不到被賽道包圍的內牆（島）：賽道要是封閉的一圈，中間有東西')
    s_i = np.bincount(lab_i.ravel())
    s_i[0] = 0
    island = lab_i == s_i.argmax()
    if island.sum() * res * res < 0.05:
        raise CenterlineError('中間的島太小（< 0.05 m²），可能只是雜點：地圖有掃完整嗎？')

    d_in = distance_transform_edt(~island) * res
    d_out = distance_transform_edt(~outside) * res
    near_in = ((d_in <= d_out) & ~outside).astype(np.uint8)
    cs, _ = cv2.findContours(near_in, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    c = max(cs, key=cv2.contourArea)[:, 0, :].astype(np.float64)
    x = origin_x + (c[:, 0] + 0.5) * res
    y = origin_y + (h - c[:, 1] - 0.5) * res
    step = max(1, len(x) // 250)
    x, y = x[::step], y[::step]
    if len(x) < 8:
        raise CenterlineError('中心線的點太少')
    tck, _ = splprep([x, y], s=len(x) * smooth ** 2, per=True)
    sx, sy = splev(np.linspace(0.0, 1.0, n_points, endpoint=False), tck)
    pts = np.stack([sx, sy], axis=1)
    area = 0.5 * np.sum(pts[:, 0] * np.roll(pts[:, 1], -1) - np.roll(pts[:, 0], -1) * pts[:, 1])
    if (area < 0) != clockwise:          # 舊版輸出是順時針，維持一樣
        pts = pts[::-1].copy()

    col = np.clip(np.floor((pts[:, 0] - origin_x) / res).astype(int), 0, w - 1)
    row = np.clip(np.floor(h - (pts[:, 1] - origin_y) / res).astype(int), 0, h - 1)
    seg = np.hypot(*(np.roll(pts, -1, axis=0) - pts).T)
    info = {
        'length': float(seg.sum()),
        'off_track': int((~track[row, col]).sum()),
        'clearance_min': float(np.minimum(d_in, d_out)[row, col].min()),
        'width_min': float((d_in + d_out)[row, col].min()),
        'width_max': float((d_in + d_out)[row, col].max()),
        'island_area': float(island.sum() * res * res),
        'other_islands': int(n_i - 2),
    }
    return pts, info
