"""Offline V3 mode handoff tests. No real CAN sockets."""
import math
import unittest
from unittest.mock import Mock, patch

import test_control as fixtures
from hardware import (RX, STATUS, DRIVES, ExternalControl, Monitor, decode,
                      enabled_can_pair, preflight)
from kinematics import FINGERS, JOINTS, SIDES


class EnabledCanTest(unittest.TestCase):
    feed = fixtures.ControlTest.feed
    network = fixtures.ControlTest.network
    counts = fixtures.ControlTest.counts

    def setUp(self):
        self.t = 400.
        self.log = Mock()
        self.network(journal=self.log)
        self.left, self.right = (self.ports[s].data for s in SIDES)
        for side, p in self.ports.items():
            f = p.data
            f.mode = f.move_mode = 1
            f.enabled = (True,) * 6
            f.teach_status = 2 if side == "left" else 0
            f.q[FINGERS[side]] = .018
            f.grip_enabled = True
            p.channel = "can1" if side == "left" else "can0"

    def idle(self, n=106):
        for _ in range(n):
            self.feed()

    def take(self):
        self.idle()
        self.assertTrue(self.c.takeover.ready)
        self.assertFalse(any(p.touched for p in self.ports.values()))
        self.feed(key="e")
        self.assertEqual(self.c.state, "active", self.c.fault or self.c.reason)
        self.assertTrue(self.c.require_can)
        self.assertTrue(all(p.touched for p in self.ports.values()))
        self.assertFalse(any(p.gripped for p in self.ports.values()))
        self.assertEqual(self.counts(), [0, 0])

    def test_no_write_or_jump_until_new_gesture(self):
        self.take()
        self.assertTrue(any(a.args[0]["event"] == "can_takeover"
                            for a in self.log.emit.call_args_list))
        self.assertFalse(self.c.follow.refs or self.c.follow.command or self.c.grips.engaged)
        self.idle(3)
        self.feed(dict(grip=True, x=.3))
        self.assertEqual(self.counts(), [0, 0])
        self.feed(dict(grip=True, x=.32), dict(trigger=.8))
        self.assertEqual(self.counts(), [4, 1])
        self.assertEqual([m.arbitration_id for m in self.ports["left"].writes],
                         [0x151, 0x155, 0x156, 0x157])
        self.assertEqual(self.ports["right"].writes[0].arbitration_id, 0x159)
        self.assertAlmostEqual(self.c.grips.held["right"], .022)

    def test_early_key_not_queued_and_neutral_required(self):
        self.idle(55)
        self.feed(key="e")
        self.idle(55)
        self.feed(dict(grip=True), key="e")
        self.feed(right=dict(trigger=.8), key="e")
        self.feed(right=dict(b=True), key="e")
        self.t += .25
        self.c.tick("e", self.t)
        self.assertEqual(self.c.state, "paused")
        self.assertFalse(any(p.touched for p in self.ports.values()))
        self.assertEqual(self.counts(), [0, 0])
        self.assertFalse(self.c.takeover.ready)
        self.take()

    def test_bad_modes_partial_enable_motion_and_fault_block(self):
        self.idle()
        for name, value in (("mode", 2), ("mode", 0), ("move_mode", 0),
                            ("move_mode", 4), ("teach_status", 1), ("motion_status", 1),
                            ("enabled", (True,)*5 + (False,)), ("enabled", (False,)*6),
                            ("problems", ["驱动异常"])):
            with self.subTest(name=name, value=value):
                original = getattr(self.right, name)
                setattr(self.right, name, value)
                self.feed(key="e")
                self.assertTrue(self.c.fault)
                self.assertFalse(self.c.takeover.ready)
                self.assertFalse(any(p.touched for p in self.ports.values()))
                self.assertEqual(self.counts(), [0, 0])
                setattr(self.right, name, original)
        self.feed(key="e")
        self.assertEqual(self.c.state, "paused")

    def test_position_and_width_restart_window(self):
        self.idle()
        self.left.q[JOINTS["left"][0]] += math.radians(.5)
        self.feed(key="e")
        self.assertFalse(self.c.takeover.ready)
        self.idle()
        self.assertTrue(self.c.takeover.ready)
        self.right.q[FINGERS["right"]] += .002
        self.feed(key="e")
        self.assertFalse(self.c.takeover.ready)
        self.assertEqual(self.counts(), [0, 0])

    def test_conflict_at_final_poll_then_requires_new_e(self):
        self.idle()
        with patch.object(self.ports["right"], "poll",
                          side_effect=[self.right, ExternalControl("其他控制")]):
            self.feed(key="e")
        self.assertIn("其他控制", self.c.fault)
        self.assertFalse(self.c.takeover.ready)
        self.idle(40)
        self.feed(key="e")
        self.idle(80)
        self.assertEqual(self.c.state, "paused")
        self.assertFalse(any(p.touched for p in self.ports.values()))
        self.feed(key="e")
        self.assertEqual(self.c.state, "active")
        self.assertEqual(self.counts(), [0, 0])

    def test_stale_or_missing_can_frame(self):
        self.idle()
        p = self.ports["left"]
        with patch.object(p, "poll", side_effect=ValueError("CAN 帧过期")):
            self.feed(key="e")
        self.assertFalse(self.c.takeover.ready)
        self.assertFalse(any(p.touched for p in self.ports.values()))
        self.assertEqual(self.counts(), [0, 0])

    def test_conflict_locks_both_and_revokes_disable(self):
        self.take()
        with patch.object(self.ports["left"], "poll", side_effect=ExternalControl("冲突")):
            self.feed(right=dict(trigger=.9))
        self.assertEqual(self.c.state, "locked")
        self.assertFalse(any(p.touched for p in self.ports.values()))
        self.feed(key="disable")
        self.assertEqual(self.counts(), [0, 0])

    def test_disable_and_conflict_during_disable(self):
        self.take()
        self.feed(key="disable")
        for p in self.ports.values():
            self.assertEqual(len(p.writes), 1)
            self.assertEqual(bytes(p.writes[0].data[:2]), bytes([7, 1]))
        with patch.object(self.ports["right"], "poll", side_effect=ExternalControl("冲突")):
            self.feed()
        self.assertFalse(self.c.disable_until)
        self.idle(12)
        self.assertEqual(self.counts(), [1, 1])

    def test_feedback_motion_bit_and_external_can_frames(self):
        rec = dict.fromkeys(RX, (5., bytes(8)))
        for i in DRIVES:
            rec[i] = (5., bytes.fromhex("0000000000400000"))
        for flag in (0, 1):
            rec[STATUS] = (5., bytes([1,0,1,2,flag,0,0,0]))
            readings = {s:decode(s, rec, 5.01) for s in SIDES}
            self.assertEqual(enabled_can_pair(readings), flag == 0)
        with patch("hardware.can.Bus") as factory:
            p = Monitor("left", "can1")
            bus = factory.return_value
            for i in (0x150, 0x151, 0x157, 0x159, 0x15A, 0x470, 0x471, 0x475):
                bus.recv.side_effect = [fixtures.can.Message(arbitration_id=i,
                                                             is_extended_id=False), None]
                with self.assertRaises(ExternalControl):
                    p.poll()
            bus.send.assert_not_called()
            p.close()


class HandoffTest(unittest.TestCase):
    feed = fixtures.ControlTest.feed
    network = fixtures.ControlTest.network
    counts = fixtures.ControlTest.counts

    def setUp(self):
        self.t = 400.
        self.log = Mock()
        self.network(journal=self.log)
        self.left, self.right = (self.ports[s].data for s in SIDES)
        for side, raw in zip(SIDES, ("0200010201000000", "0200010200000000")):
            records = dict.fromkeys(RX, (5., bytes(8)))
            records[STATUS] = (5., bytes.fromhex(raw))
            for ident in DRIVES:
                records[ident] = (5., bytes.fromhex("0000000000400000"))
            decoded = decode(side, records, 5.01)
            self.assertTrue(decoded.teach_ended)
            data = self.ports[side].data
            data.mode, data.move_mode = decoded.mode, decoded.move_mode
            data.enabled, data.teach_status = decoded.enabled, decoded.teach_status
            data.problems = decoded.problems
            self.assertTrue(preflight(self.c.model, side, data))
            self.assertFalse(preflight(self.c.model, side, data, allow_ended_teach=True))
        self.idle(30)
        self.assertEqual(self.counts(), [0,0])

    def idle(self, n):
        for _ in range(n):
            self.feed()

    def request(self):
        self.feed(key="e")
        self.assertEqual(self.c.state, "switching", self.c.fault)
        self.assertEqual(self.counts(), [1,1])
        for p in self.ports.values():
            self.assertFalse(p.touched)
            self.assertEqual(p.writes[0].arbitration_id, 0x151)
            self.assertEqual(bytes(p.writes[0].data), bytes.fromhex("0101010000000000"))

    def switch(self):
        self.request()
        self.left.mode = 1
        self.idle(4)
        self.assertEqual(self.c.state, "switching")
        self.assertTrue(self.ports["left"].touched)
        self.assertFalse(self.ports["right"].touched)
        self.right.mode, self.right.teach_status = 1, 0
        self.idle(10)
        self.assertEqual(self.c.state, "switching")
        self.idle(10)
        self.assertEqual(self.c.state, "active", self.c.reason)
        self.assertEqual(self.counts(), [1,1])

    def test_two_fresh_ack_then_new_gesture(self):
        self.switch()
        self.assertFalse(self.c.follow.refs or self.c.follow.command or self.c.grips.engaged)
        events = [a.args[0]["event"] for a in self.log.emit.call_args_list]
        self.assertEqual(events.count("switch_request"), 2)
        self.assertEqual(events.count("switch_ack"), 2)
        self.feed(dict(grip=True))
        self.assertEqual(self.counts(), [1,1])
        self.feed(dict(grip=True, x=.02), dict(trigger=.5))
        self.assertEqual(self.counts(), [5,2])

    def test_initial_guards_and_stability(self):
        self.feed(left=dict(grip=True), key="e")
        self.feed(right=dict(trigger=.8), key="e")
        self.left.teach_status = 1
        self.feed(key="e")
        self.left.teach_status = 2
        self.left.enabled = (True,)*5 + (False,)
        self.feed(key="e")
        self.left.enabled = (True,)*6
        self.right.mode = 1
        self.feed(key="e")
        self.left.mode = 1
        self.idle(32)
        self.feed(key="e")
        # Both now report CAN MOVE J, but were only observed for 0.64 s.
        self.assertIn("2 秒", self.c.reason)
        self.assertFalse(any(p.touched for p in self.ports.values()))
        self.left.mode = self.right.mode = 2
        self.feed(key="e")
        self.assertEqual(self.c.state, "paused")
        self.assertEqual(self.counts(), [0,0])
        self.idle(31)
        self.left.problems.append("驱动故障")
        self.feed(key="e")
        self.assertEqual(self.counts(), [0,0])

    def test_fault_and_teach_recording_never_permitted_by_decoder(self):
        for raw in ("0200010100000000","0200010300000000","0201010200000000",
                    "0200010200000001","0100010100000000"):
            records = dict.fromkeys(RX, (5., bytes(8)))
            records[STATUS] = (5., bytes.fromhex(raw))
            self.assertTrue(decode("left", records, 5.01).problems)

    def test_old_feedback_no_ack_and_no_repeat_on_e(self):
        self.request()
        self.left.mode = self.right.mode = 1
        with patch("control.time.time", return_value=min(self.c.switch_sent.values())-.01):
            for _ in range(30):
                self.feed(key="e")
        self.assertFalse(self.c.switch_ack)
        self.assertEqual(self.c.state, "switching")
        self.assertEqual(self.counts(), [1,1])

    def test_partial_timeout_then_disable_only_confirmed_side(self):
        self.request()
        self.left.mode = 1
        self.idle(110)
        self.assertEqual(self.c.state, "locked")
        self.assertIn("超时", self.c.reason)
        self.assertEqual(self.counts(), [1,1])
        self.feed(key="disable")
        self.assertEqual(self.counts(), [2,1])
        self.assertEqual(self.ports["left"].writes[-1].arbitration_id, 0x471)

    def test_send_error(self):
        with patch.object(self.ports["right"], "send", side_effect=OSError("offline")):
            self.feed(key="e")
        self.assertEqual(self.c.state, "locked")
        self.assertIn("切换未确认", self.c.reason)
        self.left.mode = 1
        self.idle(33)
        self.feed(key="e")
        self.assertEqual(self.c.state, "locked")
        self.assertEqual(self.counts(), [1,0])
        self.assertFalse(any(p.touched for p in self.ports.values()))

    def test_pc_stop_and_disconnect(self):
        self.request()
        self.feed(key="p")
        self.idle(30)
        self.assertEqual(self.c.state, "paused")
        self.assertEqual(self.counts(), [1,1])
        self.feed(key="e")
        self.c.disconnect("a")
        self.assertEqual(self.c.state, "locked")
        self.assertEqual(self.counts(), [2,2])

    def test_hand_input_during_switch_aborts(self):
        self.request()
        self.feed(right=dict(trigger=.7))
        self.assertEqual(self.c.state, "locked")
        self.assertEqual(self.counts(), [1,1])

    def test_movement_during_switch_aborts(self):
        self.request()
        self.left.q[JOINTS["left"][0]] += math.radians(.5)
        self.feed()
        self.assertEqual(self.c.state, "locked")
        self.assertIn("0.4°", self.c.reason)
        self.assertEqual(self.counts(), [1,1])

    def test_reentry_to_teach_revokes_previous_ownership(self):
        self.switch()
        self.left.mode = self.right.mode = 2
        self.left.teach_status = self.right.teach_status = 2
        self.feed()
        self.assertEqual(self.c.state, "locked")
        self.feed(key="disable")
        self.assertEqual(self.counts(), [1,1])

    def test_pause_resume_cannot_bypass_loss_of_can(self):
        self.switch()
        self.feed(key="p")
        self.idle(32)
        self.feed(key="e")
        self.assertEqual(self.c.state, "active")
        self.left.mode = 0
        self.feed()
        self.assertEqual(self.c.state, "locked")
        self.idle(32)
        self.feed(key="e")
        self.assertEqual(self.c.state, "locked")
        self.assertEqual(self.counts(), [1,1])
