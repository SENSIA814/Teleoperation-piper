"""No SocketCAN or real motors. Exercise operator gates through synthetic feedback."""
from contextlib import redirect_stderr
import io
import math
import struct
import time
import unittest
from unittest.mock import patch, Mock
import can

from scipy.spatial.transform import Rotation
from control import Control, virtual_pair
from follow import filter_step
from hardware import Encoder, Feedback, RX, Monitor, decode, preflight
from kinematics import SIDES, JOINTS, FINGERS, Model
from main import parse, key_from_bytes


def device(side, x=0., grip=False, trigger=0., a=False, b=False, pressed=None):
    buttons = [dict(pressed=bool(v), value=float(v)) for v in (trigger, grip, 0, 0, a, b)]
    if pressed is not None:
        buttons[0]["pressed"] = pressed
    pose = dict(position=dict(x=x, y=.1, z=.5), orientation=dict(x=0, y=0, z=0, w=1))
    return dict(handedness=side, role="controller", gamepad=dict(buttons=buttons), gripPose=pose)


def frame(left=None, right=None):
    return dict(devices=[device("left", **(left or {})), device("right", **(right or {}))])


class Fake:
    def __init__(self, s):
        q = virtual_pair()
        pose = Model().fk(s, q)
        self.data = Feedback({n: q[n] for n in (*JOINTS[s], FINGERS[s])}, pose.translation,
                             Rotation.from_matrix(pose.rotation).as_euler("xyz"),
                             (False,)*6, 0, False, [], time.time())
        self.encoder = Encoder()
        self.travel = dict(zip(JOINTS[s], [(math.radians(l), math.radians(h)) for l,h in
            [(-150,150),(0,180),(-170,0),(-100,100),(-70,70),(-180,180)]]))
        self.touched = self.gripped = False
        self.writes = []

    def poll(self):
        self.data.stamp = time.time()
        return self.data

    def send(self, commands):
        self.writes.extend(commands)
        if any(m.arbitration_id != 0x151 for m in commands):
            self.touched = True

    def disable(self):
        if self.touched:
            self.send([self.encoder.enable(False)])


class ControlTest(unittest.TestCase):
    def setUp(self):
        self.t = 400.
        self.c = Control("simulate", {}, (.55, 0, 0))

    def feed(self, left=None, right=None, key="", session="a"):
        self.t += .02
        self.c.receive(frame(left, right), session, self.t)
        with patch("control.time.monotonic", return_value=self.t):
            self.c.tick(key, self.t)

    def test_enable_gate_clutch_and_reanchor(self):
        self.feed(dict(grip=True), key="e")
        self.assertEqual(self.c.state, "paused")
        self.feed(key="e")
        start = self.c.actual.copy()
        for i in range(50):
            self.feed(dict(grip=True, x=i*.001))
        self.assertEqual(self.c.state, "active")
        held = self.c.actual.copy()
        self.assertGreater(self.c.model.fk("left", held).translation[0] -
                           self.c.model.fk("left", start).translation[0], .01)
        self.assertTrue(all(held[n] == start[n] for n in JOINTS["right"]))
        self.feed(dict(x=.45))
        self.feed(dict(grip=True, x=.45))
        self.assertEqual(self.c.actual, held)
        self.feed(dict(grip=True, x=.45), dict(b=True))
        self.assertEqual(self.c.follow.scale, 1.)
        self.assertEqual(self.c.actual, held)
        self.feed(right=dict(a=True))
        self.assertEqual(self.c.state, "holding")
        for _ in range(20):
            self.feed()
        self.assertEqual(self.c.state, "active")

    def test_loss_jump_session_and_malformed_input(self):
        self.feed(key="e")
        self.feed(dict(grip=True))
        self.feed(dict(grip=True, x=.15))
        self.assertEqual(self.c.state, "holding")
        self.feed(session="b")
        self.assertEqual(self.c.state, "locked")
        self.feed(key="e", session="b")
        for _ in range(13):
            self.t += .02
            self.c.tick(now=self.t)
        self.assertEqual(self.c.state, "holding")
        self.assertIn("超时", self.c.reason)
        for _ in range(21):
            self.feed(session="b")
        self.assertEqual(self.c.state, "active")
        self.c.receive({"devices": [device("left")]}, "b", self.t+.01)
        self.assertEqual(self.c.state, "holding")
        for _ in range(21):
            self.feed(session="b")
        self.assertEqual(self.c.state, "active")
        self.feed(key="e", session="a")
        self.feed(dict(x=math.nan))
        self.assertEqual(self.c.state, "holding")
        self.c.disconnect("a")
        self.assertEqual(self.c.state, "locked")

    def test_trigger_pickup_and_pause(self):
        self.c.actual[FINGERS["right"]] = .018
        self.feed(key="e")
        self.feed(right=dict(trigger=.3, pressed=False))
        self.assertEqual(self.c.actual[FINGERS["right"]], .018)
        self.feed(right=dict(trigger=.1, pressed=True))
        self.assertAlmostEqual(self.c.actual[FINGERS["right"]], .022)
        self.feed(right=dict(trigger=.3, pressed=False))
        self.assertAlmostEqual(self.c.actual[FINGERS["right"]], .018)
        self.feed(key="p")
        self.feed(key="e")
        self.assertEqual(self.c.grips.engaged, set())
        self.assertAlmostEqual(self.c.actual[FINGERS["right"]], .018)

    def test_digital_gripper_full_travel_and_bad_button(self):
        self.feed(key="e")
        for _ in range(13):
            self.feed(dict(trigger=.17, pressed=True))
        self.assertAlmostEqual(self.c.actual[FINGERS["left"]], .05)
        self.assertEqual(self.c.actual[FINGERS["right"]], 0.)
        for _ in range(13):
            self.feed(right=dict(trigger=.2, pressed=True))
        self.assertEqual(self.c.actual[FINGERS["left"]], 0.)
        self.assertAlmostEqual(self.c.actual[FINGERS["right"]], .05)
        f = frame()
        del f["devices"][1]["gamepad"]["buttons"][0]["pressed"]
        self.c.receive(f, "a", self.t + .01)
        self.assertEqual(self.c.state, "holding")
        self.assertFalse(self.c.grips.engaged)
        self.feed(key="e")
        self.assertAlmostEqual(self.c.actual[FINGERS["right"]], .05)

    def test_reference_speed_and_accel(self):
        q = v = 0.
        for _ in range(30):
            new_q, new_v = filter_step(q, v, q+.20, .02)
            self.assertLessEqual(abs(new_v - v), .040000001)
            self.assertLessEqual(abs(new_q - q), .014000001)
            q, v = new_q, new_v
        self.assertAlmostEqual(v, .70)
        self.assertAlmostEqual(filter_step(q, v, q-.20, .02)[1], .66)

    def network(self, mode="real", **kwargs):
        self.ports = {s: Fake(s) for s in SIDES}
        self.c = Control(mode, self.ports, (.55, 0, 0), **kwargs)
        for _ in range(30):
            self.feed()

    def live(self, **kwargs):
        self.network(**kwargs)
        self.feed(key="e")
        for p in self.ports.values():
            p.data.enabled = (True,)*6
        self.feed()
        self.assertEqual(self.c.state, "active")

    def counts(self):
        return [len(p.writes) for p in self.ports.values()]

    def test_hold_requires_continuous_neutral_then_a_new_gesture(self):
        log = Mock()
        self.live(journal=log)
        self.feed(dict(grip=True), dict(trigger=.5))
        self.feed(dict(grip=True, x=.02), dict(trigger=.5))
        written = self.counts()
        self.assertGreater(written[0], 1)
        self.assertGreater(written[1], 1)
        for _ in range(22):
            self.t += .02
            self.c.receive(dict(devices=[device("right")]), "a", self.t)
            self.c.tick(now=self.t)
        self.assertEqual(self.c.state, "holding")
        self.assertFalse(self.c.follow.command or self.c.follow.velocity or self.c.grips.engaged)
        for _ in range(24):
            self.feed(dict(grip=True, x=.42), dict(trigger=.5))
        for _ in range(13):
            self.feed()
        self.feed(right=dict(trigger=.2, pressed=False))
        for _ in range(12):
            self.feed()
        self.assertEqual(self.c.state, "holding")
        for _ in range(9):
            self.feed()
        self.assertEqual(self.c.state, "active")
        self.feed(dict(grip=True, x=.42))
        self.assertEqual(self.counts(), written)
        self.feed(dict(grip=True, x=.43), dict(trigger=.4))
        self.assertGreater(self.counts()[0], written[0])
        self.assertGreater(self.counts()[1], written[1])
        transitions = [call.args[0] for call in log.emit.call_args_list
                       if call.args[0]["event"] == "transition"]
        self.assertEqual([r["state"] for r in transitions], ["arming","active","holding","active"])
        self.assertIn("不完整", transitions[-2]["reason"])
        self.assertIn("lead_deg", transitions[-2]["left"])

    def test_stale_hold_and_pc_pause_never_resume_on_held_input(self):
        self.live()
        self.feed(right=dict(trigger=.7))
        written = self.counts()
        for _ in range(25):
            self.t += .02
            with patch("control.time.monotonic", return_value=self.t):
                self.c.tick(now=self.t)
        self.assertEqual(self.c.state, "holding")
        for _ in range(22):
            self.feed(right=dict(trigger=.7))
        self.assertEqual(self.c.state, "holding")
        self.feed(key="p")
        for _ in range(40):
            self.feed()
        self.feed(dict(grip=True,trigger=.3))
        self.assertEqual(self.c.state, "paused")
        self.assertEqual(self.counts(), written)

    def test_fault_during_hold_latched_disconnect_and_rearm(self):
        self.live()
        self.feed(right=dict(a=True))
        written = self.counts()
        f = self.ports["left"].data
        f.enabled = (False,)*6
        self.feed()
        f.enabled = (True,)*6
        for _ in range(36):
            self.feed()
        self.assertEqual(self.c.state, "locked")
        self.assertIn("失能", self.c.reason)
        self.feed(key="e")
        self.assertEqual(self.c.state, "active")
        self.c.disconnect("a")
        for _ in range(36):
            self.feed(session="new")
        self.assertEqual(self.c.state, "locked")
        self.assertEqual(self.counts(), written)
        self.feed(session="new", key="e")
        self.assertEqual(self.c.state, "active")
        self.assertEqual(self.counts(), written)

    def test_pace_without_tripping_and_stop_if_actuator_stalls(self):
        self.live()
        self.feed(dict(grip=True))
        n = JOINTS["left"][0]
        def target(side, goal, base):
            return {**base, n: base[n]+.18}
        with patch.object(self.c.model, "solve", side_effect=target):
            for _ in range(20):
                self.feed(dict(grip=True, x=.02))
                self.assertEqual(self.c.state, "active", self.c.reason)
            self.assertAlmostEqual(math.degrees(self.c.follow.command[n]), 2.25)
            for _ in range(35):
                self.feed(dict(grip=True, x=.02))
        self.assertEqual(self.c.state, "locked")
        self.assertIn("未跟进", self.c.reason)

    def test_existing_large_lead_and_overrun_lock(self):
        self.live()
        self.c.follow.command[JOINTS["right"][1]] = math.radians(62)
        self.t += .02
        self.c.tick(now=self.t)  # no new XR frame
        self.assertEqual(self.c.state, "locked")
        self.assertIn("偏差", self.c.reason)
        self.live()
        self.t += .11
        self.feed()
        self.assertEqual(self.c.state, "locked")
        self.assertIn("周期", self.c.reason)

    def test_fake_drive_100mm_open_and_close_at_50hz(self):
        self.live()
        port = self.ports["left"]
        for direction in (1,-1):
            for i in range(1,14):
                self.feed(dict(trigger=1. if direction > 0 else 0.))
                msg = port.writes[-1]
                self.assertEqual(msg.arbitration_id, 0x159)
                width, torque, on, mode = struct.unpack(">iHBB", msg.data)
                self.assertEqual((torque, on, mode), (500,1,0))
                travel = min(100000, 8000*i)
                self.assertEqual(width, travel if direction > 0 else 100000-travel)
                port.data.q[FINGERS["left"]] = width/2e6
        self.assertEqual(self.counts(), [27,1])

    def test_gripper_measurement_by_feedback_timestamp(self):
        journal = Mock()
        self.live(journal=journal)
        f = self.ports["right"].data
        f.raw_width_mm = .1
        self.feed(right=dict(trigger=1.))
        start = self.c.grip_trials["right"]["start"]
        f.grip_stamp, f.raw_width_mm = start+.38, 98.6
        self.feed(right=dict(trigger=1.))
        self.feed()
        start = self.c.grip_trials["right"]["start"]
        f.grip_stamp, f.raw_width_mm = start+.51, 35.
        self.feed()
        self.feed()
        f.grip_stamp, f.raw_width_mm = start+.68, .1
        self.feed()
        events = [call.args[0] for call in journal.emit.call_args_list
                  if call.args[0]["event"] in ("grip_end","grip_overdue")]
        self.assertEqual([event["elapsed_ms"] for event in events], [380.,510.,680.])
        self.assertEqual([event["under_500ms"] for event in events], [True,False,False])

    def test_hold_ignores_left_face_key_until_released(self):
        self.live()
        self.feed(right=dict(a=True))
        for _ in range(24):
            self.feed(dict(b=True))
        self.assertEqual(self.c.state, "holding")
        for _ in range(22):
            self.feed()
        self.assertEqual(self.c.state, "active")
        self.assertEqual(self.counts(), [1,1])

    def test_pc_keys(self):
        for data, key in [(b"e\n", "e"), (b"\x1b[A", ""), (b"p\r\n", "p"), (b"", "q"),
                          (b"ey", "cancel"), (b"dy", "cancel"), (b"PE", "p")]:
            self.assertEqual(key_from_bytes(data), key)

    def test_preview_has_no_commands(self):
        self.network("preview")
        self.feed(key="e")
        self.feed(dict(grip=True))
        self.feed(dict(grip=True, x=.025))
        self.assertNotEqual(self.c.display(), self.c.actual)
        self.assertEqual(self.c.state, "paused")
        self.feed()
        self.assertEqual(self.c.display(), self.c.actual)
        self.feed(right=dict(trigger=.25))
        self.assertAlmostEqual(self.c.display()[FINGERS["right"]], .004)
        self.feed()
        self.assertAlmostEqual(self.c.display()[FINGERS["right"]], 0.)
        self.assertFalse(any(p.writes for p in self.ports.values()))

    def test_real_gate_feedback_and_stop(self):
        self.network(arms_only=True)
        self.assertFalse(any(p.writes for p in self.ports.values()))
        self.feed(key="e")
        self.assertEqual(self.c.state, "arming")
        for p in self.ports.values():
            self.assertEqual([x.arbitration_id for x in p.writes], [0x471])
            p.data.enabled = (True,)*6
        self.feed()
        self.assertEqual(self.c.state, "active")
        self.feed(dict(grip=True, trigger=.8))
        self.assertEqual(len(self.ports["left"].writes), 1)
        self.feed(dict(grip=True, trigger=.8, x=.01))
        self.assertEqual([m.arbitration_id for m in self.ports["left"].writes],
                         [0x471, 0x151, 0x155, 0x156, 0x157])
        self.assertEqual(len(self.ports["right"].writes), 1)
        self.ports["right"].data.problems.append("故障")
        self.feed(dict(grip=True, x=.01))
        self.assertEqual(self.c.state, "locked")
        self.assertEqual(len(self.ports["left"].writes), 5)
        self.feed(key="disable")
        for p in self.ports.values():
            self.assertEqual(p.writes[-1].data[:2], b"\x07\x01")
            p.data.enabled = (False,)*6
        self.feed()
        self.assertIn("已确认", self.c.reason)

    def test_motion_during_readiness_restarts_gate(self):
        self.network()
        f = self.ports["left"].data
        f.q[JOINTS["left"][0]] += math.radians(.6)
        self.feed(key="e")
        self.assertEqual(self.c.state, "paused")
        self.assertFalse(any(p.writes for p in self.ports.values()))
        for _ in range(28):
            self.feed()
        self.feed(key="e")
        self.assertEqual(self.c.state, "arming")

    def test_delayed_activation_does_not_send(self):
        self.network()
        self.t += .02
        self.c.receive(frame(), "a", self.t)
        with patch("control.time.monotonic", return_value=self.t+.25):
            self.c.tick("e", self.t)
        self.assertEqual(self.c.state, "locked")
        self.assertFalse(any(p.writes for p in self.ports.values()))

    def test_natural_rest_can_clutch_without_jump(self):
        self.network()
        f = self.ports["left"].data
        f.q.update(dict(zip(JOINTS["left"], [math.radians(x) for x in (-1.5,-2.,1.,4.,25.,4.)])))
        pose = self.c.model.fk("left", f.q)
        f.xyz = pose.translation
        f.rpy = Rotation.from_matrix(pose.rotation).as_euler("xyz")
        self.assertEqual(preflight(self.c.model, "left", f), [])
        for _ in range(30):
            self.feed()
        self.feed(key="e")
        self.assertEqual(self.c.state, "arming")
        for p in self.ports.values():
            p.data.enabled = (True,)*6
        self.feed()
        self.feed(dict(grip=True))
        self.feed(dict(grip=True, x=.001))
        port = self.ports["left"]
        self.assertEqual(len(port.writes), 1)
        self.feed(dict(grip=True, x=.01))
        self.assertEqual(self.c.state, "active", self.c.reason)
        self.assertEqual(port.writes[1].data[2], 1)
        raw = struct.unpack(">iiiiii", b"".join(x.data for x in port.writes[2:]))
        self.assertGreaterEqual(raw[1], 0)
        self.assertLessEqual(raw[2], 0)
        self.assertAlmostEqual(math.degrees(f.q[JOINTS["left"][1]]), -2.)
        self.assertEqual(len(self.ports["right"].writes), 1)

    def test_missing_ack(self):
        self.network()
        self.feed(key="e")
        for _ in range(104):
            self.feed()
        self.assertEqual(self.c.state, "locked")
        self.assertTrue(all(x.arbitration_id == 0x471 for p in self.ports.values() for x in p.writes))

    def test_disarm_cannot_confirm_from_an_old_zero_frame(self):
        self.network()
        self.feed(key="e")
        self.feed(key="disable")
        self.assertTrue(self.c.disable_until)
        for p in self.ports.values():
            self.assertEqual(bytes(p.writes[-1].data[:2]), b"\x07\x01")
        with patch("control.time.time", return_value=self.c.disable_sent-.01):
            self.feed()
        self.assertTrue(self.c.disable_until)
        self.feed()
        self.assertEqual(self.c.disable_until, 0.)

    def test_cli_must_specify_hardware(self):
        for args in (["real"], ["preview", "--left-can", "can0"], ["real", "--left-can",
                     "can0", "--right-can", "can1", "--pico-ip", "10.1.1.2"]):
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parse(args)

    def test_real_gripper_is_independent(self):
        self.network()
        self.feed(key="e")
        for p in self.ports.values():
            p.data.enabled = (True,)*6
        self.feed()
        self.feed(right=dict(trigger=.9))
        self.assertEqual([x.arbitration_id for x in self.ports["right"].writes], [0x471, 0x159])
        self.assertEqual(struct.unpack(">iHBB", self.ports["right"].writes[1].data), (8000,500,1,0))
        self.feed(right=dict(trigger=.9))
        self.assertEqual(struct.unpack(">iHBB", self.ports["right"].writes[2].data)[0], 16000)
        self.feed(right=dict(trigger=.9))
        self.assertEqual(struct.unpack(">iHBB", self.ports["right"].writes[3].data)[0], 20000)
        self.feed(right=dict(trigger=.9))
        self.assertEqual(len(self.ports["right"].writes), 4)
        self.feed()
        self.assertEqual(struct.unpack(">iHBB", self.ports["right"].writes[-1].data)[0], 0)
        self.assertEqual(len(self.ports["left"].writes), 1)


class HardwareTest(unittest.TestCase):
    def test_controller_query_and_fail_closed(self):
        e = Encoder()
        with patch("hardware.can.Bus") as factory:
            bus = factory.return_value.__enter__.return_value
            bus.recv.side_effect = [can.Message(timestamp=time.time()+.2, is_extended_id=False,
                arbitration_id=0x473, data=struct.pack(">BhhHB", i,1800,-1800,300,0))
                for i in range(1,7)]
            travel = e.read_travel("right", "can0")
            self.assertEqual(len(travel), 6)
            self.assertAlmostEqual(travel[JOINTS["right"][-1]][1], math.pi)
            bus.recv.side_effect = None
            bus.recv.return_value = None
            with self.assertRaises(ValueError):
                e.read_travel("left", "can1")
            for call in bus.send.call_args_list:
                self.assertEqual(call.args[0].arbitration_id, 0x472)
                self.assertEqual(call.args[0].data[1:], bytes([1]+[0]*6))

    def test_move_speed_limits(self):
        self.assertEqual(parse(["simulate"]).speed, 20)
        e = Encoder()
        for speed in (1, 20, 40):
            self.assertEqual(parse(["real","--host","10.0.0.1","--left-can","can1",
                "--right-can","can0","--separation",".535","--pico-ip","10.0.0.2",
                "--speed",str(speed)]).speed, speed)
            self.assertEqual(e.move("right", virtual_pair(), speed)[0].data[2], speed)
        for speed in (0, 41):
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parse(["simulate", "--speed", str(speed)])
            with self.assertRaises(ValueError):
                e.move("right", virtual_pair(), speed)
    def test_monitor_never_sends_and_blocks_external_controllers(self):
        with patch("hardware.can.Bus") as factory:
            p = Monitor("left", "can0")
            bus = factory.return_value
            bus.recv.side_effect = [Encoder().enable(True), None]
            with self.assertRaisesRegex(ValueError, "其他控制"):
                p.poll()
            p.close()
            bus.send.assert_not_called()
            bus.shutdown.assert_called_once()

    def test_can_wire_format(self):
        e = Encoder()
        q = virtual_pair()
        q[JOINTS["left"][0]] = math.radians(-10.)
        frames = e.move("left", q, 10)
        self.assertEqual([f.arbitration_id for f in frames], [0x151, 0x155, 0x156, 0x157])
        self.assertTrue(all(not f.is_extended_id and f.dlc == 8 for f in frames))
        self.assertEqual(bytes(frames[0].data), bytes([1, 1, 10, 0, 0, 0, 0, 0]))
        self.assertEqual(struct.unpack(">iiiiii", b"".join(f.data for f in frames[1:])),
                         (-10000, 58000, -65000, 0, 32000, 0))
        self.assertEqual(struct.unpack(">iHBB", e.grip(.014).data), (28000, 500, 1, 0))
        self.assertEqual(bytes(e.enable(True).data)[:2], b"\x07\x02")
        q[JOINTS["left"][5]] = math.radians(135.)
        self.assertEqual(struct.unpack(">ii", e.move("left", q, 20)[3].data)[1], 135000)

    def test_v3_100_mm_width_and_raw_overtravel(self):
        e = Encoder()
        self.assertEqual(struct.unpack(">iHBB", e.grip(.050).data), (100000, 500, 1, 0))
        with self.assertRaises(ValueError):
            e.grip(.0501)
        rec = dict.fromkeys(RX, (5., bytes(8)))
        rec[0x2a8] = (5., struct.pack(">ihBB", 100000, 0, 0x80, 0))
        f = decode("left", rec, 5.01)
        self.assertFalse(f.problems)
        self.assertAlmostEqual(f.q[FINGERS["left"]], .050)
        rec[0x2a8] = (5., struct.pack(">ihBB", 102800, 0, 0, 0))
        over = decode("left", rec, 5.01)
        self.assertTrue(over.problems)
        self.assertAlmostEqual(over.raw_width_mm, 102.8)
        self.assertAlmostEqual(over.q[FINGERS["left"]], .050)
        rec[0x2a8] = (5., struct.pack(">ihBB", 45000, 0, 0, 1))
        with self.assertRaises(ValueError):
            decode("left", rec, 5.01)

    def test_preview_mapping_does_not_authorize_real(self):
        opts = parse(["preview"])
        self.assertEqual((opts.left_can, opts.right_can), ("can1", "can0"))
        self.assertAlmostEqual(opts.separation, .535)
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            parse(["real", "--host", "10.0.0.1", "--pico-ip", "10.0.0.2"])

    def test_stale_single_id_and_fault(self):
        rec = dict.fromkeys(RX, (5., bytes(8)))
        rec[0x2a5] = (5., struct.pack(">ii", -1000, -2000))
        rec[0x2a8] = (5., struct.pack(">ihBB", 24000, 0, 0, 0))
        rec[0x261] = (5., bytes([0]*5 + [0x40, 0, 0]))
        f = decode("left", rec, 5.01)
        self.assertAlmostEqual(f.q[FINGERS["left"]], .012)
        self.assertAlmostEqual(f.q[JOINTS["left"][0]], -math.pi/180)
        self.assertEqual(sum(f.enabled), 1)
        self.assertTrue(preflight(Model(), "left", f))
        rec[0x2a1] = (5., bytes([0, 1] + [0]*6))
        self.assertTrue(decode("left", rec, 5.01).problems)
        rec[0x2a6] = (4.8, bytes(8))
        with self.assertRaises(ValueError):
            decode("left", rec, 5.01)


if __name__ == "__main__":
    unittest.main()
