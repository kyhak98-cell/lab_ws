import math

import numpy as np
from scipy.spatial import cKDTree


def long_inf_runs(ranges, min_run):
    r = np.asarray(ranges, dtype=float)
    inf = np.isinf(r)
    mask = np.zeros(r.size, dtype=bool)
    i = 0
    n = r.size
    while i < n:
        if inf[i]:
            j = i
            while j < n and inf[j]:
                j += 1
            if j - i >= min_run:
                mask[i:j] = True
            i = j
        else:
            i += 1
    return mask


def scan_points_odom(ranges, angle_min, angle_increment, range_min, range_max, pose):
    r = np.asarray(ranges, dtype=float)
    a = angle_min + np.arange(r.size) * angle_increment
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    x, y = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
    px, py, th = pose
    c, s = math.cos(th), math.sin(th)
    return np.column_stack((px + c * x - s * y, py + s * x + c * y)), np.where(ok)[0]


def sanitize(ranges, angle_min, angle_increment, range_min, range_max, pose, prev_points,
             confirm_dist=0.2, min_inf_run=30):
    r = np.asarray(ranges, dtype=float).copy()
    missing = long_inf_runs(r, min_inf_run)
    r[missing] = np.nan
    pts, idx = scan_points_odom(ranges, angle_min, angle_increment, range_min, range_max, pose)
    unconfirmed = 0
    if prev_points is not None and len(prev_points) and len(pts):
        d, _ = cKDTree(prev_points).query(pts, k=1)
        bad = idx[d > confirm_dist]
        r[bad] = np.nan
        unconfirmed = int(bad.size)
    stats = dict(missing=int(missing.sum()), unconfirmed=unconfirmed, points=int(len(pts)))
    return r, pts, stats
