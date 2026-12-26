"""Validate model geometry for PiPER teleoperation.

The separate read-only home_check utility uses the capsule estimates below.
Following and homing do not check clearance between the arms.
"""
import math

import numpy as np


_RADII = np.array([.075, .065, .060, .055, .090])
_CLEARANCE = _RADII[:, None] + _RADII[None, :] + .015
_TOOL = .145


def _chain(points, offset_y, yaw):
    p = np.asarray(points, dtype=float)
    if p.shape != (5, 3) or not np.isfinite(p).all():
        raise ValueError("连杆坐标异常，无法验证运动学模型")
    links = np.diff(p, axis=0)
    lengths = np.linalg.norm(links, axis=1)
    if not np.all((lengths > 1e-6) & (lengths < 1.)):
        raise ValueError("连杆长度异常，请核对运动学模型及单位")
    tip = p[-1] + links[-1] * (_TOOL / lengths[-1])
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
    return np.vstack((p, tip)) @ rotation.T + [0., offset_y, 0.]


def _distances(left, right):
    """Shortest distances for all pairs of finite segments in two chains."""
    u = np.diff(left, axis=0)[:, None, :]
    v = np.diff(right, axis=0)[None, :, :]
    w = left[:-1, None, :] - right[None, :-1, :]
    # Minimize ||w + s*u - t*v|| over 0 <= s,t <= 1. First constrain s,
    # then project onto the right segment and recompute s for that t.
    a = (u * u).sum(-1)
    b = (u * v).sum(-1)
    c = (v * v).sum(-1)
    d = (u * w).sum(-1)
    e = (v * w).sum(-1)
    det = a * c - b * b
    # Parallel segments have a minimum with at least one endpoint involved.
    s = np.divide(b * e - c * d, det, out=np.zeros_like(det),
                  where=det > 1e-12 * a * c).clip(0., 1.)
    t = ((e + b * s) / c).clip(0., 1.)
    s = ((b * t - d) / a).clip(0., 1.)
    return np.linalg.norm(w + s[..., None] * u - t[..., None] * v, axis=-1)


def check_scene(model, positions, separation, left_yaw, right_yaw):
    """Validate mounting parameters and finite link geometry (m, rad)."""
    if not all(map(math.isfinite, (separation, left_yaw, right_yaw))) or separation <= 0:
        raise ValueError("双臂基座间距或安装角度无效")
    left = _chain(model.points("left", positions), separation / 2, left_yaw)
    right = _chain(model.points("right", positions), -separation / 2, right_yaw)
    if not np.isfinite(left).all() or not np.isfinite(right).all():
        raise ValueError("双臂坐标变换异常")
