"""PiPER flange kinematics in each arm's own base frame. Metres and radians.

Geometry (modified DH, dh_is_offset=1):
https://github.com/agilexrobotics/piper_sdk/blob/master/piper_sdk/kinematics/piper_fk.py
The URDF is a schematic viewer model only. It has no collision geometry.
"""
from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET

import numpy as np

STROKE = .050  # single finger, 100 mm full travel on this pair
SIDES = ("left", "right")
JOINTS = {s: tuple(f"piper_{s}_joint{i}" for i in range(1, 7)) for s in SIDES}
FINGERS = {s: f"piper_{s}_finger1" for s in SIDES}
ARM_JOINTS = JOINTS["left"] + JOINTS["right"]
_TRUST = 0.20  # local numerical step, independent of absolute joint positions
_ROT_WEIGHT = 0.12  # metres per radian
_DAMPING = 0.014

# MDH: Tx(a) Rx(alpha) Tz(d) Rz(bias) Rz(q). Origins are in the parent frame.
_A = np.array([0., 0., .28503, -.02198, 0., 0.])
_D = np.array([.123, 0., 0., .25075, 0., .091])
_ALPHA = np.deg2rad([0., -90., 0., 90., -90., 90.])
_BIAS = np.deg2rad([0., -172.22, -102.78, 0., 0., 0.])
_XYZ = np.column_stack((_A, -_D * np.sin(_ALPHA), _D * np.cos(_ALPHA)))


@dataclass
class Pose:
    rotation: np.ndarray
    translation: np.ndarray


def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


_FIXED = tuple(_rx(a) @ _rz(b) for a, b in zip(_ALPHA, _BIAS))


def _chain(q):
    r, p = np.eye(3), np.zeros(3)
    origins, axes = np.empty((6, 3)), np.empty((6, 3))
    for i, theta in enumerate(q):
        p = p + r @ _XYZ[i]
        r = r @ _FIXED[i] @ _rz(theta)
        origins[i], axes[i] = p, r[:, 2]
    return Pose(r, p), origins, axes


def _error(goal, actual):
    r = goal.rotation @ actual.rotation.T
    v = .5 * np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    s, c = np.linalg.norm(v), .5 * (np.trace(r) - 1.)
    if s > 1e-8:
        v *= math.atan2(s, c) / s
    elif c < 0:  # At pi the antisymmetric part vanishes.
        axis = np.linalg.eigh(r + r.T)[1][:, -1]
        v = math.copysign(math.pi, axis @ v) * axis
    return np.concatenate((goal.translation - actual.translation, _ROT_WEIGHT * v))


def _step(jac, error, lo, hi):
    """Re-solve free axes after saturating the most constrained joint."""
    free = np.ones(6, dtype=bool)
    step = np.zeros(6)
    for _ in range(6):
        j = jac[:, free]
        rhs = error - jac[:, ~free] @ step[~free]
        step[free] = np.linalg.solve(j.T @ j + _DAMPING**2 * np.eye(j.shape[1]), j.T @ rhs)
        clipped = np.clip(step, lo, hi)
        i = np.argmax(np.abs(step - clipped))
        if step[i] == clipped[i]:
            break
        free[i], step[i] = False, clipped[i]
    return step


class Model:
    @staticmethod
    def _q(side, positions):
        q = np.array([positions[name] for name in JOINTS[side]], dtype=float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError("Invalid joint positions")
        return q

    def fk(self, side, positions):
        return _chain(self._q(side, positions))[0]

    def points(self, side, positions):
        """Base, shoulder, elbow, wrist, flange in the individual base frame."""
        origins = _chain(self._q(side, positions))[1]
        return np.vstack((np.zeros(3), origins[[0, 2, 3, 5]]))

    def solve(self, side, goal, positions):
        """Bounded local DLS. Distant goals converge across multiple control ticks."""
        r, p = np.asarray(goal.rotation), np.asarray(goal.translation)
        if (p.shape != (3,) or r.shape != (3, 3) or not np.isfinite(p).all()
                or not np.isfinite(r).all() or abs(np.linalg.det(r) - 1.) > 1e-5
                or np.max(np.abs(r.T @ r - np.eye(3))) > 1e-5):
            raise ValueError("Invalid IK target")
        q = self._q(side, positions)
        lo, hi = q - _TRUST, q + _TRUST
        current, origins, axes = _chain(q)
        error = _error(goal, current)
        for _ in range(4):
            if error @ error < 1e-12:
                break
            linear = np.cross(axes, current.translation - origins)
            jac = np.vstack((linear.T, _ROT_WEIGHT * axes.T))
            step = _step(jac, error, lo - q, hi - q)
            if np.max(np.abs(step)) < 1e-8:
                break
            for factor in (1., .5, .25):
                trial = np.clip(q + factor * step, lo, hi)
                pose, pts, dirs = _chain(trial)
                diff = _error(goal, pose)
                if diff @ diff < error @ error:
                    q, current, origins, axes, error = trial, pose, pts, dirs, diff
                    break
            else:
                break
        return dict(zip(JOINTS[side], map(float, q)))


def _vec(values):
    return " ".join(f"{v:.12g}" for v in values)


def _rpy(r):
    return (math.atan2(r[2, 1], r[2, 2]), math.asin(-r[2, 0]), math.atan2(r[1, 0], r[0, 0]))


def urdf(separation: float, left_yaw: float, right_yaw: float) -> str:
    """Mesh-free, two-colour PiPER viewer. Left base lies on the +Y side."""
    if not all(map(math.isfinite, (separation, left_yaw, right_yaw))) or separation <= 0:
        raise ValueError("Invalid arm layout")
    root = ET.Element("robot", name="piper_pair")
    ET.SubElement(root, "link", name="world")
    dark = "0.19 0.23 0.29 1"

    def visual(link, xyz, rpy, colour, kind, **size):
        vis = ET.SubElement(link, "visual")
        ET.SubElement(vis, "origin", xyz=_vec(xyz), rpy=_vec(rpy))
        ET.SubElement(ET.SubElement(vis, "geometry"), kind, **size)
        mat = ET.SubElement(vis, "material", name=f"paint_{link.get('name')}_{len(link)}")
        ET.SubElement(mat, "color", rgba=colour)

    def joint(parent, child, name, kind, xyz, rpy, axis=None, limits=None):
        link = ET.SubElement(root, "link", name=child)
        j = ET.SubElement(root, "joint", name=name, type=kind)
        ET.SubElement(j, "parent", link=parent)
        ET.SubElement(j, "child", link=child)
        ET.SubElement(j, "origin", xyz=_vec(xyz), rpy=_vec(rpy))
        if axis is not None:
            ET.SubElement(j, "axis", xyz=_vec(axis))
            if limits is not None:
                ET.SubElement(j, "limit", lower=str(float(limits[0])), upper=str(float(limits[1])),
                              effort="10", velocity="1")
        return link, j

    zero = (0., 0., 0.)
    for side, sign, yaw, colour in (("left", 1, left_yaw, "0.14 0.62 0.90 1"),
                                    ("right", -1, right_yaw, "0.97 0.49 0.12 1")):
        prefix = f"piper_{side}_"
        link, _ = joint("world", prefix + "base", prefix + "mount", "fixed",
                        (0., sign * separation / 2, 0.), (0., 0., yaw))
        for i, name in enumerate(JOINTS[side]):
            xyz = _XYZ[i]
            length = np.linalg.norm(xyz)
            if length > 1e-6:
                tilt = math.atan2(math.hypot(*xyz[:2]), xyz[2])
                azimuth = math.atan2(xyz[1], xyz[0])
                radius = (.046, 0., .026, .023, 0., .022)[i]
                visual(link, xyz / 2, (0., tilt, azimuth), colour, "cylinder",
                       radius=str(float(radius)), length=str(float(length)))
            link, _ = joint(link.get("name"), prefix + f"link{i+1}", name, "continuous",
                            xyz, _rpy(_FIXED[i]), (0., 0., 1.))
            if i in (1, 2, 4):
                visual(link, zero, zero, dark, "sphere", radius="0.036")
        visual(link, (0, 0, .032), zero, dark, "box", size="0.048 0.102 0.064")
        for k, direction in ((1, -1), (2, 1)):
            finger, j = joint(link.get("name"), prefix + f"jaw{k}", prefix + f"finger{k}",
                              "prismatic", (0., direction * .005, .064), zero,
                              (0., direction, 0.), (0., STROKE))
            if k == 2:
                ET.SubElement(j, "mimic", joint=FINGERS[side], multiplier="1", offset="0")
            visual(finger, (0., 0., .036), zero, colour, "box", size="0.021 0.010 0.072")
    return ET.tostring(root, encoding="unicode")
