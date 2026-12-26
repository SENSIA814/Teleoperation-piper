"""PICO 4 Ultra → two PiPER arms. Local terminal owns the enable/pause controls."""
import argparse
import asyncio
from contextlib import ExitStack, contextmanager
import fcntl
import ipaddress
import math
import os
from pathlib import Path
import select
import ssl
import sys
import termios
import time
import tty

import uvicorn

from control import Control, FRESH
from eventlog import EventLog
from guard import check_scene
from hardware import (CanTakeover, CAN_QUIET, enabled_can_pair,
                      Monitor, LiveArm, check_pose, preflight, teach_pair,
                      DEFAULT_MOVE_SPEED, MAX_MOVE_SPEED)
from kinematics import FINGERS, JOINTS, SIDES, Model, urdf
from receiver import create_teleop

ROOT = Path(__file__).resolve().parent


def ipv4(value):
    return str(ipaddress.IPv4Address(value))


def parse(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode", choices=["simulate", "check", "preview", "real"])
    p.add_argument("--host", type=ipv4, default="127.0.0.1", help="电脑的局域网 IPv4")
    p.add_argument("--port", type=int, default=4443)
    p.add_argument("--pico-ip", type=ipv4, help="允许访问的头显 IPv4")
    p.add_argument("--left-can")
    p.add_argument("--right-can")
    p.add_argument("--separation", type=float, help="基座中心横向间距，米")
    p.add_argument("--left-yaw", type=float, default=0., help="左基座偏航角，度")
    p.add_argument("--right-yaw", type=float, default=0., help="右基座偏航角，度")
    p.add_argument("--scale", type=float, default=.5)
    p.add_argument("--speed", type=int, default=DEFAULT_MOVE_SPEED,
                   help=f"PiPER MOVE J 速度百分比，1 至 {MAX_MOVE_SPEED}，默认 {DEFAULT_MOVE_SPEED}")
    p.add_argument("--arms-only", action="store_true")
    p.add_argument("--no-model", action="store_true", help="不向头显发送简化模型")
    a = p.parse_args(argv)
    if a.mode == "real" and not all((a.left_can, a.right_can, a.pico_ip, a.separation)):
        p.error("real 需要显式指定 --left-can --right-can --separation --pico-ip")
    if a.mode == "real" and (a.host == "127.0.0.1" or a.host == a.pico_ip):
        p.error("real 需要不同的电脑和头显 IPv4")
    if a.host == "0.0.0.0" or not 1 <= a.port <= 65535:
        p.error("请使用指定电脑 IP 和有效的端口")
    a.left_can, a.right_can = a.left_can or "can1", a.right_can or "can0"
    if a.left_can == a.right_can:
        p.error("两臂必须使用不同的 CAN 接口")
    if a.separation is None:
        a.separation = .535
    if not (.17 < a.separation < 5 and abs(a.left_yaw) <= 180 and abs(a.right_yaw) <= 180):
        p.error("请检查间距（米）和安装角（度）")
    a.layout = (a.separation, math.radians(a.left_yaw), math.radians(a.right_yaw))
    if not 0 < a.scale <= 1 or not 1 <= a.speed <= MAX_MOVE_SPEED:
        p.error(f"scale 取 (0,1]，speed 取 1 到 {MAX_MOVE_SPEED}")
    return a


def status_line(s, q, feedback=None):
    width = feedback.raw_width_mm if feedback and feedback.raw_width_mm is not None else q[FINGERS[s]]*2000
    values = " ".join(f"{math.degrees(q[n]):6.1f}" for n in JOINTS[s])
    return f"J1–6° [{values}]  爪 {width:4.1f} mm"


def check(ports, layout=(.535, 0., 0.)):
    model = Model()
    print("被动监听两路 SocketCAN，无查询、使能或控制帧。左右映射需现场核实。")
    seen, errors = {}, {}
    watch = CanTakeover()
    start = time.monotonic()
    while True:
        for s, port in ports.items():
            try:
                seen[s] = port.poll()
                errors.pop(s, None)
            except ValueError as exc:
                errors[s] = exc
        now = time.monotonic()
        if not errors and enabled_can_pair(seen):
            try:
                check_scene(model, {k:v for f in seen.values() for k,v in f.q.items()}, *layout)
                if any(preflight(model, s, f) for s, f in seen.items()):
                    watch.reset()
                else:
                    watch.observe(seen, now)
            except ValueError as exc:
                print("真机接管受阻", exc)
                return 2
        else:
            watch.reset()
        if (watch.ready or now - start >= CAN_QUIET + .5
                or (now - start >= 1. and (errors or not enabled_can_pair(seen)))):
            break
        time.sleep(.015)
    ok = True
    teaching = not errors and teach_pair(seen)
    for s, p in ports.items():
        if s in errors:
            print(p.channel, errors[s])
            ok = False
            continue
        f = seen[s]
        mm, deg = check_pose(model, s, f)
        print(f"{p.channel}  {status_line(s, f.q, f)}")
        print(f"  电机使能 {sum(f.enabled)}/6  末端反馈与 FK 差 {mm:.4f} mm / {deg:.4f}°")
        problems = preflight(model, s, f, allow_ended_teach=teaching)
        if any(f.enabled) and not teaching:
            if not enabled_can_pair(seen):
                problems.append("直接接管要求双臂均为 CAN MOVE J、已到位且 6/6 使能")
            elif not watch.ready:
                problems.append("两臂反馈尚未连续稳定 2 秒，请排查后重试")
        print("  " + ("真机接管受阻 " + " / ".join(problems) if problems else "反馈检查通过"))
        ok = ok and not problems
    # Report contention even if the existing operator is paused without transmitting.
    try:
        with (ROOT / ".real.lock").open("r") as fd:
            fcntl.flock(fd, fcntl.LOCK_SH | fcntl.LOCK_NB)
    except FileNotFoundError:
        pass
    except BlockingIOError:
        print("已有真机程序运行，请使用原终端，禁止重复接管")
        return 2
    if ok and watch.ready:
        print("双臂 CAN MOVE J 已使能，连续 2 秒停稳且未检测到其他控制指令。"
              "确认没有其他控制器后，真机模式按 E 直接接管。此次检查未发送指令。")
    if ok and teaching:
        print("双臂示教记录已结束且仍使能。真机模式按 E 可请求切换到 CAN。此次检查未切换。")
    return 0 if ok else 2


def key_from_bytes(data):
    if not data:
        return "q"
    # E with Enter often arrives together. A pasted sequence must never arm
    # the robot or confirm disable. Preserve an explicit stop in mixed input.
    key = data.rstrip(b"\r\n").lower()
    if key in (b"p", b"e", b"d", b"y", b"q"):
        return key.decode("ascii")
    if key.startswith(b"\x1b[") and len(key) == 3:
        return ""
    return "p" if b"p" in key or b"q" in key else ("cancel" if key else "")


@contextmanager
def keyboard():
    if not sys.stdin.isatty():
        yield lambda: ""
        return
    fd = sys.stdin.fileno()
    settings = termios.tcgetattr(fd)
    def read():
        if not select.select([fd], [], [], 0.)[0]:
            return ""
        return key_from_bytes(os.read(fd, 128))
    try:
        tty.setcbreak(fd)
        yield read
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, settings)


def panel(c, args, warning):
    age = time.monotonic() - c.stamp
    tracking = f"{len(c.hands)}/2  {age * 1000:.0f} ms" if age < FRESH else "等待输入"
    clear = "\033[H\033[J" if sys.stdout.isatty() else ""
    print(clear + f"PiPER × PICO   {args.mode}    https://{args.host}:{args.port}/")
    print(f"手柄 {tracking}   帧 {c.frames}   倍率 {c.follow.scale:g}×    {c.state}")
    for s in SIDES:
        f, h = c.feedback.get(s), c.hands.get(s) if age < FRESH else None
        label = ("左" if s == "left" else "右") + " " + (c.ports[s].channel if c.ports else "模拟")
        if f:
            label += f"  使能 {sum(f.enabled)}/6"
            label += "  " + {0:"待机",1:"CAN",2:"示教"}.get(f.mode, f"模式 {f.mode:#x}")
            if f.teach_ended:
                label += "（记录已结束）"
        if h:
            label += f"  握键 {int(h.grip)}  扳机 {'按下' if h.index_pressed else '松开'} ({h.trigger:.0%})"
            if not args.arms_only:
                label += "  夹爪接管" if s in c.grips.engaged else "  夹爪等待"
        if s in c.grip_result:
            label += "  上次" + c.grip_result[s]
        print(label)
        print("  " + (status_line(s, c.actual, f) if c.actual else "等待反馈"))
    if args.mode == "preview":
        print(c.fault or ("当前显示预览目标" if c.follow.preview or c.grips.engaged else "当前显示实测姿态"))
        print("只读。头显握住预览手臂，食指按下全开、松开全合，右 A 恢复实测。Q 退出", flush=True)
    else:
        print(warning or c.fault or c.reason)
        print("E 开启或确认恢复  P 暂停  持续单按右 A 双臂回零，松手中断  右 B 切换 0.5×/1×  Q 退出")
        if args.mode == "real":
            label = {"paused":"未开启", "arming":"请求使能中", "holding":"已保留，等待松键",
                     "switching":"切换 CAN 中，请保持松键",
                     "locked":"已锁停，检查后在电脑按 E", "active":"已开启"}
            print("跟随会话" + label[c.state] + "  日志 logs/real.jsonl")
            if c.state in ("paused", "locked") and not c.fault and teach_pair(c.feedback):
                print("确认已停止示教、人员远离且无其他控制器，双手松键后按 E 切换至 CAN")
            if c.state in ("paused", "locked") and not c.fault and c.needs_takeover():
                if c.takeover.ready:
                    print("双臂 CAN 已使能，确认无其他控制程序、双手松键后按 E 直接接管")
                else:
                    print("正在监听两路 CAN，等待双臂连续停稳且无其他控制指令 2 秒")
            if c.journal and c.journal.error:
                print(c.journal.error)
            print("先支撑双臂再按 D、Y 请求失能。暂停和退出均不会自动失能。")
        sys.stdout.flush()


async def serve(a, c, cert, key):
    xml = None if a.no_model else urdf(*a.layout)
    xr = create_teleop(a.host, a.port, xml, a.pico_ip, c)
    config = uvicorn.Config(xr.app, host=a.host, port=a.port, ssl_certfile=str(cert),
                            ssl_keyfile=str(key), proxy_headers=False, access_log=False,
                            lifespan="on", log_level="warning", timeout_graceful_shutdown=2)
    server = uvicorn.Server(config)
    task = asyncio.create_task(server.serve())
    async def publish():
        while True:
            if xml and c.actual:
                joints = c.display().copy()
                for s in SIDES:
                    joints[f"piper_{s}_finger2"] = joints[FINGERS[s]]
                await xr.publish_joint_state(joints)
            await asyncio.sleep(.05)
    updates = asyncio.create_task(publish())
    last_panel, confirm, previous = 0., 0., None
    print(f"PICO https://{a.host}:{a.port}/  模式 {a.mode}", flush=True)
    try:
        with keyboard() as getkey:
            while not task.done() and not server.should_exit:
                if updates.done():
                    updates.result()
                now = time.monotonic()
                k = getkey()
                if k == "q":
                    c.record("pc_quit")
                    break
                if k and k != "cancel":
                    c.record("pc_key", key=k)
                if k == "d" and a.mode == "real":
                    k, confirm = "p", now + 5.
                elif k and confirm:
                    k, confirm = ("disable" if k == "y" and now < confirm else "p"), 0.
                c.tick(k, now)
                snapshot = (c.state, c.reason, c.follow.scale)
                if previous != snapshot or now - last_panel >= (.20 if sys.stdout.isatty() else 3.):
                    panel(c, a, "确认已支撑两臂，5 秒内按 Y 请求失能，其他键取消" if now < confirm else "")
                    last_panel, previous = now, snapshot
                await asyncio.sleep(max(.001, .02 - (time.monotonic() - now)))
    finally:
        c.pause("退出")
        c.record("exit")
        updates.cancel()
        server.should_exit = True
        await asyncio.gather(updates, return_exceptions=True)
        await task
        if a.mode == "real":
            print("停止下发。退出不会自动失能，请核实电机状态。")


def main(argv=None):
    a = parse(argv)
    cert, key = ROOT / ".tls/cert.pem", ROOT / ".tls/key.pem"
    if a.mode != "check":
        if not cert.exists() or not key.exists():
            raise SystemExit(f"请先运行 ./cert.sh {a.host}")
        ctx = ssl.create_default_context(cafile=str(cert))
        ctx.load_cert_chain(str(cert), str(key))
        import subprocess
        for match in (["-checkip", a.host], ["-checkend", "0"]):
            result = subprocess.run(["openssl", "x509", "-in", str(cert), "-noout", *match],
                                    capture_output=True, text=True, check=False)
            if result.returncode or "does NOT match" in result.stdout:
                raise SystemExit(f"证书过期或与电脑地址不匹配，请运行 ./cert.sh {a.host}")
    if a.mode == "real":
        if not sys.stdin.isatty():
            raise SystemExit("real 需要本地交互终端")
        print(f"左 {a.left_can} 右 {a.right_can} 间距 {a.separation} m，安装角 {a.left_yaw}° / {a.right_yaw}°")
        print("仅限水平、左右并排、等高安装。请确认映射、支撑、净空和独立急停，电机使能可能产生运动。")
        print(f"MOVE J {a.speed}%  夹爪控制 " + ("关闭" if a.arms_only else "开启（100 mm，食指按下全开，松开全合）"))
        print("确认后将读取控制器行程。握住并开始移动后，超出行程的关节可能低速回到最近边界。")
        print("两臂已使能且示教记录均结束时，E 将请求切换到 CAN。切换可能产生运动，请确保人员远离。")
        print("双臂已在 CAN MOVE J 且全使能时，E 直接接管。按 E 前确认其他控制程序均已退出。")
        print("注意：单独长按右 A 半秒会使双臂回零。夹爪开合已提速。请确认整个路径和夹爪附近无人无障碍。")
        if input("确认后输入 real 并回车，连接双手柄后按 E 请求接管 > ").strip() != "real":
            return 1
    with ExitStack() as stack:
        ports = {}
        journal = None
        if a.mode == "real":
            fd = stack.enter_context((ROOT / ".real.lock").open("a"))
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise SystemExit("已有真机程序运行，请使用原终端，禁止重复接管")
            journal = stack.enter_context(EventLog(ROOT))
            journal.emit(dict(event="start", left=a.left_can, right=a.right_can,
                              speed=a.speed, arms_only=a.arms_only, scale=a.scale, layout=a.layout))
        if a.mode != "simulate":
            cls = LiveArm if a.mode == "real" else Monitor
            for s, channel in zip(SIDES, (a.left_can, a.right_can)):
                port = ports[s] = cls(s, channel)
                stack.callback(port.close)
        if a.mode == "check":
            return check(ports, a.layout)
        controller = Control(a.mode, ports, a.layout, a.scale, a.speed, a.arms_only, journal)
        asyncio.run(serve(a, controller, cert, key))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("控制已退出。请核实电机状态。")
