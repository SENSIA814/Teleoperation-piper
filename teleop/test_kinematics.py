"""Offline tests. The reference snapshots were captured with passive CAN reads."""
import math
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from kinematics import FINGERS, JOINTS, SIDES, Model, Pose, urdf


def rpy(angles):
    x, y, z = angles
    cx, cy, cz = np.cos(angles)
    sx, sy, sz = np.sin(angles)
    return np.array([[cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
                     [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
                     [-sy, cy * sx, cy * cx]])


def positions(degrees, side="left"):
    return dict(zip(JOINTS[side], np.deg2rad(degrees)))


class KinematicsTest(unittest.TestCase):
    def setUp(self):
        self.m = Model()

    def test_firmware_pose_feedback(self):
        # CAN bus order does not imply which physical arm is on the left.
        samples = [
            ([-1851, -2002, 1677, 6910, 26392, -10224],
             [49067, 3283, 164431], [-172549, 68943, -170593]),
            ([-1544, -1997, 810, 3960, 26894, 1319],
             [48510, 1536, 168515], [165658, 68662, 165020]),
        ]
        for joints, xyz, angles in samples:
            q = positions(np.array(joints) / 1000)
            p = self.m.fk("left", q)
            np.testing.assert_allclose(p.translation, np.array(xyz) / 1e6, atol=5e-6)
            np.testing.assert_allclose(p.rotation, rpy(np.deg2rad(angles) / 1000), atol=6e-5)
            np.testing.assert_allclose(self.m.points("left", q)[-1], p.translation)
            self.assertEqual(self.m.solve("left", p, q), q)

    def test_escape_singularity(self):
        for state in ([0] * 6, [-1.851, -2.002, 1.677, 6.910, 26.392, -10.224]):
            q = positions(state)
            p = self.m.fk("left", q)
            goal = Pose(p.rotation, p.translation + [0., 0., .01])
            moved = self.m.solve("left", goal, q)
            self.assertGreater(moved[JOINTS["left"][1]], q[JOINTS["left"][1]])
            self.assertLess(moved[JOINTS["left"][2]], q[JOINTS["left"][2]])
            p2 = self.m.fk("left", moved)
            np.testing.assert_allclose(p2.translation, goal.translation, atol=3e-5)
            np.testing.assert_allclose(p2.rotation, goal.rotation, atol=2e-4)

    def test_local_rotation_and_position(self):
        for side in SIDES:
            q = positions([15, 85, -65, 30, 35, -50], side)
            target = positions([15.5, 84, -65, 29, 36.5, -49], side)
            goal = self.m.fk(side, target)
            for _ in range(5):
                q = self.m.solve(side, goal, q)
            p = self.m.fk(side, q)
            np.testing.assert_allclose(p.translation, goal.translation, atol=1e-5)
            np.testing.assert_allclose(p.rotation, goal.rotation, atol=1e-4)

    def test_unreachable_and_local_step(self):
        q = positions([149.9, -2, 1.5, 99.8, -69.9, -119.9])
        for delta in ([1, 0, 1], [-1, 1, -1], [-1, -1, 1]):
            p = self.m.fk("left", q)
            goal = Pose(rpy([math.pi, 0., 0.]) @ p.rotation, p.translation + delta)
            moved = self.m.solve("left", goal, q)
            for name, a in moved.items():
                self.assertTrue(math.isfinite(a))
                self.assertLessEqual(abs(q[name] - a), .2000001)
            q = moved

    def test_invalid_data(self):
        q = positions([0] * 6)
        for goal in (Pose(np.zeros((3, 3)), np.zeros(3)),
                     Pose(np.eye(3), np.array([np.nan, 0., 0.]))):
            with self.assertRaises(ValueError):
                self.m.solve("left", goal, q)
        for a in (float("inf"), math.nan):
            with self.assertRaises(ValueError):
                self.m.solve("left", self.m.fk("left", q), positions([0, a, 0, 0, 0, 0]))

    def test_urdf_matches_fk(self):
        root = ET.fromstring(urdf(.68, .37, -.92))
        self.assertEqual(len(root.findall("joint[@type='continuous']")), 12)
        self.assertEqual(len(root.findall("joint[@type='prismatic']")), 4)
        self.assertFalse(root.findall(".//mesh"))
        for side, sign, yaw in (("left", 1, .37), ("right", -1, -.92)):
            q = positions([15, 85, -65, 30, 35, -50], side)
            r, p = np.eye(3), np.zeros(3)
            for name in (f"piper_{side}_mount", *JOINTS[side]):
                t = root.find(f"joint[@name='{name}']/origin")
                p += r @ np.fromstring(t.get("xyz"), sep=" ")
                r = r @ rpy(np.fromstring(t.get("rpy"), sep=" ")) @ rpy([0, 0, q.get(name, 0)])
            base = rpy([0, 0, yaw])
            expected = self.m.fk(side, q)
            np.testing.assert_allclose(p, [0., sign * .34, 0.] + base @ expected.translation, atol=1e-10)
            np.testing.assert_allclose(r, base @ expected.rotation, atol=1e-10)
            m = root.find(f"joint[@name='piper_{side}_finger2']/mimic")
            self.assertEqual(m.get("joint"), FINGERS[side])


if __name__ == "__main__":
    unittest.main()
