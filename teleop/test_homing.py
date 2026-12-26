"""Offline right A/B tests. Fake uses the SDK encoder but opens no CAN bus."""
import math
import struct
import unittest
from unittest.mock import patch

from control import Control
from homing import HOME_SPEED, HOME_LEAD
from kinematics import FINGERS, JOINTS, SIDES
from test_control import Fake, frame


class HomingTest(unittest.TestCase):
    def start(self, real=False):
        self.t = 100.
        self.ports = {s: Fake(s) for s in SIDES} if real else {}
        self.c = Control("real" if real else "simulate", self.ports, (.55, 0., 0.))
        for i, side in enumerate(SIDES):
            q = self.ports[side].data.q if real else self.c.actual
            q[FINGERS[side]] = .012 + i * .014
        if real:
            for _ in range(30):
                self.feed()
        self.feed(key="e")
        for p in self.ports.values():
            p.data.enabled = (True,) * 6
            p.data.mode = p.data.move_mode = 1
            p.writes.clear()
        self.feed()
        self.feed()
        self.assertEqual(self.c.state, "active", self.c.reason)
        self.assertIsNone(self.c.home)

    def feed(self, left=None, right=None, key="", fresh=True):
        self.t += .02
        with patch("control.time.monotonic", return_value=self.t):
            if fresh:
                self.c.receive(frame(left, right), "a", self.t)
            self.c.tick(key, self.t)

    def hold_a(self, n):
        for _ in range(n):
            self.feed(right=dict(a=True))

    def test_sim_reaches_zero_preserves_both_grippers_and_waits_for_release(self):
        self.start()
        initial = self.c.actual.copy()
        self.hold_a(24)
        self.assertIsNotNone(self.c.home)
        self.assertEqual(self.c.actual, initial)
        for _ in range(1500):
            before = self.c.actual.copy()
            self.hold_a(1)
            for s in SIDES:
                for n in JOINTS[s]:
                    self.assertLessEqual(abs(self.c.actual[n] - before[n]),
                                         min(HOME_SPEED * .02, HOME_LEAD) + 1e-8)
                self.assertEqual(self.c.actual[FINGERS[s]], initial[FINGERS[s]])
            if self.c.state != "active":
                break
        self.assertEqual(self.c.state, "holding", self.c.reason)
        self.assertIsNone(self.c.home)
        for side in SIDES:
            for n in JOINTS[side]:
                self.assertAlmostEqual(self.c.actual[n], 0., delta=1e-6)
        final = self.c.actual.copy()
        self.hold_a(24)
        self.assertEqual(self.c.state, "holding")
        for _ in range(12):
            self.feed()
        self.assertEqual(self.c.state, "holding")
        for _ in range(8):
            self.feed()
        self.assertEqual(self.c.state, "active")
        self.assertEqual(self.c.actual, final)

    def test_sim_release_and_conflicting_controls_interrupt_without_moving_claws(self):
        for left, right in (({}, {}), (dict(grip=True), dict(a=True)),
                            (dict(trigger=1.), dict(a=True)), ({}, dict(a=True, b=True))):
            with self.subTest(left=left, right=right):
                self.start()
                self.hold_a(35)
                self.assertIsNotNone(self.c.home)
                before = self.c.actual.copy()
                self.feed(left, right)
                self.hold_a(10)
                self.assertEqual(self.c.state, "holding")
                self.assertIsNone(self.c.home)
                self.assertEqual(self.c.actual, before)
                self.assertEqual(self.c.follow.scale, .5)

    def test_a_cannot_start_from_held_clutch_or_survive_release_between_ticks(self):
        self.start()
        self.feed(dict(grip=True))
        self.hold_a(35)
        self.assertIsNone(self.c.home)
        self.assertEqual(self.c.state, "holding")
        self.start()
        self.hold_a(35)
        before = self.c.actual.copy()
        self.c.receive(frame(), "a", self.t + .01)
        self.hold_a(1)
        self.assertEqual(self.c.state, "holding")
        self.assertIsNone(self.c.home)
        self.assertEqual(self.c.actual, before)

    def test_b_toggles_on_right_rising_edge_only(self):
        self.start()
        self.feed(left=dict(b=True))
        self.assertEqual(self.c.follow.scale, .5)
        self.feed()
        for expected in (1., .5):
            for _ in range(8):
                self.feed(right=dict(b=True))
                self.assertEqual(self.c.follow.scale, expected)
            self.feed()
            self.assertEqual(self.c.follow.scale, expected)
            self.assertIsNone(self.c.home)

    def counts(self):
        return [len(self.ports[s].writes) for s in SIDES]

    def test_fake_real_hold_delay_bounded_writes_and_frozen_input(self):
        self.start(real=True)
        self.hold_a(24)
        self.assertEqual(self.counts(), [0, 0])
        self.hold_a(7)
        for s in SIDES:
            messages = self.ports[s].writes
            self.assertGreater(len(messages), 0)
            self.assertEqual(len(messages) % 4, 0)
            for i in range(0, len(messages), 4):
                batch = messages[i:i+4]
                self.assertEqual(batch[0].data[2], 20)
                self.assertEqual([m.arbitration_id for m in batch], [0x151, 0x155, 0x156, 0x157])
                values = struct.unpack(">6i", b"".join(m.data for m in batch[1:]))
                for n, value in zip(JOINTS[s], values):
                    self.assertLessEqual(abs(value / 1000 - math.degrees(self.c.actual[n])), 3.001)
        counts = self.counts()
        for _ in range(13):
            self.feed(fresh=False)
        self.assertEqual(self.counts(), counts)
        self.assertEqual(self.c.state, "holding")
        self.assertIsNone(self.c.home)

    def test_fake_real_pause_disconnect_and_feedback_fault_stop_both(self):
        for cause, state in (("p", "paused"), ("disconnect", "locked"),
                             ("disabled", "locked"), ("fault", "locked")):
            with self.subTest(cause=cause):
                self.start(real=True)
                self.hold_a(31)
                self.assertIsNotNone(self.c.home)
                counts = self.counts()
                if cause == "disconnect":
                    self.c.disconnect("a")
                elif cause == "disabled":
                    self.ports["left"].data.enabled = (False,) * 6
                elif cause == "fault":
                    self.ports["right"].data.problems.append("电机故障")
                self.feed(right=dict(a=True), key="p" if cause == "p" else "")
                self.assertEqual(self.c.state, state)
                self.assertIsNone(self.c.home)
                self.assertEqual(self.counts(), counts)

    def test_bad_path_or_unreachable_zero_sends_nothing(self):
        self.start(real=True)
        self.ports["left"].travel[JOINTS["left"][0]] = (.01, 2.)
        self.hold_a(40)
        self.assertEqual(self.c.state, "locked")
        self.assertEqual(self.counts(), [0,0])
        self.start(real=True)
        with patch("homing.check_scene", side_effect=ValueError("路径过近")):
            self.hold_a(40)
        self.assertEqual(self.c.state, "locked")
        self.assertEqual(self.counts(), [0,0])

    def test_stalled_drive_is_not_a_completed_home(self):
        self.start(real=True)
        self.hold_a(110)
        self.assertEqual(self.c.state, "locked")
        self.assertIn("未跟进", self.c.reason)

    def test_b_after_e(self):
        self.start()
        self.feed(key="p")
        self.feed(key="e")
        self.feed(right=dict(b=True))
        self.assertEqual(self.c.follow.scale, 1.)


if __name__ == "__main__":
    unittest.main()
