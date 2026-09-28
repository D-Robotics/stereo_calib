# -*- coding: utf-8 -*-
"""校正后立体几何的通用工具（纯函数，无包内依赖）。"""
from typing import NamedTuple

import numpy as np


class RectifiedParams(NamedTuple):
    """校正后的立体参数，用于视差转深度。"""
    Focal: float
    B: float
    cx: float
    cy: float
    doffs: float


def compute_rectified_3d_points(pts_l, pts_r, rectified, eps=1e-6, vertical=False):
    """Compute 3D points from rectified stereo correspondences.

    vertical=True 时极线为垂直方向，视差沿 y 轴（vl - vr）。
    """
    pts_l = np.asarray(pts_l, dtype=np.float64).reshape(-1, 2)
    pts_r = np.asarray(pts_r, dtype=np.float64).reshape(-1, 2)

    pts3d = []

    for (ul, vl), (ur, vr) in zip(pts_l, pts_r):
        if vertical:
            disp = float(vl - vr + rectified.doffs)
        else:
            disp = float(ul - ur + rectified.doffs)

        if abs(disp) < eps:
            pts3d.append([np.nan, np.nan, np.nan])
            continue

        z = rectified.Focal * rectified.B / disp
        x = (ul - rectified.cx) * z / rectified.Focal
        y = (vl - rectified.cy) * z / rectified.Focal

        pts3d.append([x, y, z])

    return np.asarray(pts3d, dtype=np.float64)


def distance_stats(values, target_size):
    """Compute distance error statistics."""
    values = np.asarray(values, dtype=np.float64)
    values = values[~np.isnan(values)]

    if values.size == 0:
        return None

    err = values - target_size
    abs_err = np.abs(err)
    ratio = abs_err / target_size * 100.0

    return {
        "count": int(values.size),
        "mean": float(np.mean(values)),
        "min": float(np.min(values)),
        "max": float(np.max(values)),
        "mean_abs_err": float(np.mean(abs_err)),
        "max_abs_err": float(np.max(abs_err)),
        "mean_abs_err_ratio": float(np.mean(ratio)),
        "max_abs_err_ratio": float(np.max(ratio)),
    }
