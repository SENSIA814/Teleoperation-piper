"""Run a real TLS + WebSocket loopback and terminal test. Hardwired to simulation."""
import asyncio
import json
import os
from pathlib import Path
import pty
import socket
import ssl
import subprocess
import time
import urllib.request

from websockets.asyncio.client import connect

from kinematics import SIDES, JOINTS, FINGERS
from test_control import device


async def run():
    root = Path(__file__).resolve().parent
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    ctx = ssl.create_default_context(cafile=str(root / ".tls/cert.pem"))
    addr = f"127.0.0.1:{port}"
    master, slave = pty.openpty()
    proc = subprocess.Popen([str(root/"start.sh"), "simulate", "--host", "127.0.0.1",
                             "--port", str(port)], cwd=root, stdin=slave, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True)
    os.close(slave)
    states = []
    try:
        http = urllib.request.build_opener(urllib.request.ProxyHandler({}),
                                           urllib.request.HTTPSHandler(context=ctx))
        for _ in range(60):
            try:
                with http.open(f"https://{addr}/", timeout=1) as r:
                    assert r.status == 200 and b"<html" in r.read().lower()
                break
            except urllib.error.URLError:
                if proc.poll() is not None:
                    raise RuntimeError("simulate exited")
                await asyncio.sleep(.1)
        else:
            raise TimeoutError("HTTPS server did not start")
        with http.open(f"https://{addr}/robot_assets/robot.urdf", timeout=1) as r:
            assert b"piper_left_joint6" in r.read()

        async with connect(f"wss://{addr}/ws", ssl=ctx, proxy=None) as ws:
            async def message(kind, **data):
                await ws.send(json.dumps(dict(type=kind, client_id="offline-sim", data=data)))

            async def collect():
                async for raw in ws:
                    m = json.loads(raw)
                    if m["type"] == "robot_state":
                        states.append(m["data"]["joints"])

            reader = asyncio.create_task(collect())
            await message("control_check")
            await message("video_request")
            for i in range(180):
                # A partial analog value with pressed=True must still open fully.
                held = 14 <= i < 95
                hands = [device(s, grip=held, trigger=.25 if held and s == "right" else 0.)
                         for s in SIDES]
                for h in hands:
                    h["gripPose"]["position"]["z"] = -.3 - .0006 * min(60, max(i-14, 0))
                await message("xr_state", timestamp_unix_ms=int(time.time()*1000), devices=hands)
                if i == 7:
                    os.write(master, b"e\n")
                await asyncio.sleep(.018)
            await asyncio.sleep(.35)
            after_loss = len(states)
            for i in range(86):
                # Held on return, neutral, then a new press. No second PC enable.
                trigger = .6 if i < 17 or 45 <= i < 61 else 0.
                await message("xr_state", timestamp_unix_ms=int(time.time()*1000),
                              devices=[device("left"), device("right", trigger=trigger)])
                if i == 41:
                    after_neutral = len(states)
                await asyncio.sleep(.018)
            assert after_neutral > after_loss
            assert all(q[FINGERS["right"]] == 0. for q in states[after_loss:after_neutral])
            assert max(q[FINGERS["right"]] for q in states[after_neutral:]) > .01
            before_home = states[-1]
            for i in range(268):
                await message("xr_state", timestamp_unix_ms=int(time.time()*1000),
                              devices=[device("left"), device("right", b=i<6, a=12<=i<244)])
                await asyncio.sleep(.018)
            assert all(abs(states[-1][n]) < 1e-6 for side in SIDES for n in JOINTS[side])
            await ws.close()
            await reader
        assert len(states) > 10, len(states)
        for side in SIDES:
            delta = max(abs(before_home[n] - states[0][n]) for n in JOINTS[side])
            assert delta > .005, (side, delta)
            print(f"{side}: largest simulated joint change {delta:.4f} rad")
        assert max(q[FINGERS["right"]] for q in states) >= .04999
        assert states[-1][FINGERS["right"]] <= .00001
        assert all(q[FINGERS["left"]] == 0. for q in states)
        print(f"TLS, URDF, WSS, terminal E, both clutches, right trigger OK ({len(states)} states)")
    finally:
        if proc.poll() is None:
            os.write(master, b"q")
        try:
            stdout = proc.communicate(timeout=6)[0]
        except subprocess.TimeoutExpired:
            proc.terminate()
            stdout = proc.communicate(timeout=4)[0]
        os.close(master)
        if proc.returncode or "active" not in stdout:
            print(stdout[-2000:].replace("\033", ""))
            raise RuntimeError("simulation never activated or did not exit cleanly")
    assert "手柄数据超时" in stdout, "missing timeout indication"
    assert "holding" in stdout and "跟随已就绪" in stdout
    assert "倍率 1×" in stdout and "双臂已到零位" in stdout
    print("Right B scale and hold-to-run right A zeroing OK")
    print("Timeout hold, neutral re-clutch without PC re-enable and clean exit OK")


if __name__ == "__main__":
    asyncio.run(run())
