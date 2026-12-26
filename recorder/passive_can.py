"""Two independent SocketCAN receivers. No SDK, CAN writes or interface setup."""
import csv
import select
import socket
import struct
import time
from contextlib import ExitStack
from itertools import chain

from armdata import REQUIRED_IDS, COMMAND_IDS

HEADER = ["side", "t_ns", "kernel_ns", "can_id", "data_hex"]
SO_TIMESTAMPNS = getattr(socket, "SO_TIMESTAMPNS", 35)  # Linux amd64
SO_RXQ_OVFL = getattr(socket, "SO_RXQ_OVFL", 40)
FRAME = struct.Struct("=IB3x8s")
SPEC = struct.Struct("@ll")
IDS = sorted(REQUIRED_IDS | COMMAND_IDS)


def open_sockets(stack, buses):
    readers = {}
    for side, channel in buses.items():
        sock = stack.enter_context(socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW))
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 2**20)
        sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMPNS, 1)
        sock.setsockopt(socket.SOL_SOCKET, SO_RXQ_OVFL, 1)
        filters = b"".join(struct.pack("=II", i, 0xc00007ff) for i in IDS)
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
        sock.bind((channel,))
        sock.setblocking(False)
        readers[sock] = side
    return readers


def receive(readers, stop, warn):
    drops = dict.fromkeys(readers, 0)
    offset = time.monotonic_ns() - time.time_ns()
    next_check = time.monotonic() + 1.
    while not stop.is_set():
        if time.monotonic() >= next_check:
            update = time.monotonic_ns() - time.time_ns()
            if abs(update-offset) > 2_000_000:
                warn("clock", "主机系统时钟发生跳变，请检查对齐结果")
            offset = update
            next_check = time.monotonic() + 1.
        ready, _, _ = select.select(list(readers), [], [], .05)
        for sock in ready:
            side = readers[sock]
            for _ in range(64):
                try:
                    wire, ancillary, _, _ = sock.recvmsg(16, 128)
                except BlockingIOError:
                    break
                if len(wire) != FRAME.size:
                    warn(side+"-wire", f"{side} CAN 帧长度异常")
                    continue
                ident, size, data = FRAME.unpack(wire)
                if size != 8 or ident not in IDS:
                    warn(side+"-dlc", f"{side} CAN {ident:#x} 长度或 ID 异常")
                    continue
                epoch = 0
                for level, kind, payload in ancillary:
                    if level != socket.SOL_SOCKET:
                        continue
                    if kind == SO_TIMESTAMPNS:
                        sec, ns = SPEC.unpack_from(payload)
                        epoch = sec*1_000_000_000 + ns
                    elif kind == SO_RXQ_OVFL:
                        count = struct.unpack_from("=I", payload)[0]
                        if count != drops[sock]:
                            warn(side+"-overflow", f"{side} CAN 内核累计丢包 {count}")
                            drops[sock] = count
                if not epoch:
                    warn(side+"-timestamp", f"{side} 缺少内核时间戳，使用主机接收时间")
                yield side, epoch+offset if epoch else time.monotonic_ns(), epoch, ident, data


def simulated(stop):
    step = 0
    while not stop.wait(.009):
        now, epoch = time.monotonic_ns(), time.time_ns()
        for side in ("left","right"):
            for i in chain(sorted(REQUIRED_IDS), (0x151,0x155,0x156,0x157,0x159)):
                if 0x261 <= i <= 0x266 and step % 5:
                    continue
                data = bytes(8)
                if i == 0x2a1:
                    data = bytes.fromhex("0100010000000000")
                if i == 0x2a8:
                    data = struct.pack(">ihBB", step%100*1000, 200, 64, 0)
                yield side, now, epoch, i, data
        step += 1


def collect(run, buses, simulate):
    with ExitStack() as stack:
        stream = stack.enter_context((run.root/"raw_can.csv").open("x",newline="",encoding="utf-8"))
        writer = csv.writer(stream)
        writer.writerow(HEADER)
        source = simulated(run.stop) if simulate else receive(
            open_sockets(stack, buses), run.stop, run.warn)
        flush_at = time.monotonic() + 1.
        initial = {}
        for side, mono, epoch, ident, data in source:
            if run.stop.is_set():
                break
            if ident in REQUIRED_IDS:
                run.seen[side,ident] = mono
                if initial is not None and (not run.start_ns or mono < run.start_ns):
                    initial[side,ident] = (side,mono,epoch or "",hex(ident),data.hex())
            if run.start_ns and mono >= run.start_ns:
                if initial is not None:
                    # Only the last measured initial condition per feedback ID.
                    # Keep its original time, including low-rate motor status.
                    writer.writerows(sorted(initial.values(), key=lambda r: r[1]))
                    initial = None
                writer.writerow((side, mono, epoch or "", hex(ident), data.hex()))
            if time.monotonic() >= flush_at:
                stream.flush()
                flush_at = time.monotonic() + 1.
