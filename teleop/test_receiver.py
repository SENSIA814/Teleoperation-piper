"""Drive the TeleopXR ASGI app in memory. No sockets or PiPER connections."""
import asyncio
import json
import unittest
from unittest.mock import Mock, call

from kinematics import urdf
from receiver import Session, create_teleop


HOST = "127.0.0.1"
MODEL = "/robot_assets/robot.urdf"


async def request(app, path, events=None, ip=HOST):
    ws = events is not None
    scope = dict(type="websocket" if ws else "http", method="GET", path=path,
                 scheme="wss" if ws else "https", query_string=b"", headers=[],
                 client=(ip, 1), server=(HOST, 4443), root_path="")
    incoming = iter(events if ws else [{"type": "http.request", "body": b""}])
    sent = []

    async def receive():
        await asyncio.sleep(0)
        return next(incoming)

    async def send(event):
        sent.append(event)

    await asyncio.wait_for(app(scope, receive, send), timeout=5.)
    return sent


def headset_events():
    def message(kind, data):
        obj = dict(type=kind, client_id="same-headset", data=data)
        return dict(type="websocket.receive", text=json.dumps(obj))

    controller = dict(
        role="controller", handedness="left",
        gamepad=dict(buttons=[dict(pressed=False, value=.35), dict(pressed=True, value=1)]),
        gripPose=dict(position=dict(x=1, y=2, z=3), orientation=dict(x=0, y=0, z=0, w=1)))
    frame = message("xr_state", dict(timestamp_unix_ms=1760000000000, devices=[controller]))
    return [{"type": "websocket.connect"}, message("control_check", {}),
            message("video_request", {}), frame, frame,
            {"type": "websocket.disconnect", "code": 1000}]


class ClockTest(unittest.TestCase):
    def test_duplicates_invalid_and_late_samples(self):
        session = Session()
        session.received = 5.
        self.assertTrue(session.accept(1000))
        for bad in (1000, 990, None, True, float("nan"), float("inf")):
            self.assertFalse(session.accept(bad))
        session.received += .25
        self.assertFalse(session.accept(1010))
        self.assertTrue(session.accept(1250))
        self.assertEqual(session.dropped, 7)


class ReceiverTest(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.ctrl = Mock(spec=["receive", "disconnect"])
        self.xml = urdf(.55, 0., 0.)
        self.app = create_teleop(HOST, 4443, self.xml, HOST, self.ctrl).app

    async def test_pico_input_replay_and_reconnect(self):
        sessions = []
        for n in (1, 2):
            output = await request(self.app, "/ws", headset_events())
            self.assertIn("websocket.accept", [evt["type"] for evt in output])
            self.assertNotIn("video_offer", str(output))
            self.assertEqual(self.ctrl.receive.call_count, n)
            frame, session, stamp = self.ctrl.receive.call_args.args
            self.assertGreater(stamp, 0.)
            self.assertNotIn(session, sessions)
            sessions.append(session)
            device, = frame["devices"]
            self.assertEqual(device["handedness"], "left")
            pos = device["gripPose"]["position"]
            for axis, value in zip("xyz", (-3., -1., 2.)):
                self.assertAlmostEqual(pos[axis], value)
            trigger, clutch = device["gamepad"]["buttons"][:2]
            self.assertAlmostEqual(trigger["value"], .35)
            self.assertTrue(clutch["pressed"])
        self.assertEqual(self.ctrl.disconnect.call_args_list, [call(s) for s in sessions])

    async def test_peer_filter_for_http_and_websocket(self):
        denied = "192.0.2.1"
        response = await request(self.app, MODEL, ip=denied)
        self.assertEqual(response[0]["status"], 403)
        ws = await request(self.app, "/ws", headset_events(), denied)
        self.assertEqual(ws, [dict(type="websocket.close", code=1008)])
        self.ctrl.receive.assert_not_called()
        self.ctrl.disconnect.assert_not_called()

    async def test_only_the_generated_urdf_is_served(self):
        response = await request(self.app, MODEL)
        self.assertEqual(response[0]["status"], 200)
        self.assertEqual(b"".join(m.get("body", b"") for m in response), self.xml.encode())
        for path in ("/robot_assets/other.urdf", "/robot_assets/../receiver.py"):
            self.assertEqual((await request(self.app, path))[0]["status"], 404)
        passthrough = create_teleop(HOST, 4443, None, HOST, self.ctrl).app
        self.assertEqual((await request(passthrough, MODEL))[0]["status"], 404)


if __name__ == "__main__":
    unittest.main()
