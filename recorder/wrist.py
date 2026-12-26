"""Two independent D405 colour streams. The SDK is imported only for real capture."""
from collections import deque
from contextlib import contextmanager, ExitStack
import math
import time
import warnings

import cv2
import numpy as np


_SIDES = ("left", "right")
_FPS = 30
_NS = 1_000_000_000
_CLOCK_NOTE = (
    "t_ns estimates host monotonic capture time. system_time/global_time use a "
    "paired host wall/monotonic sample. Hardware clocks use each camera's minimum "
    "arrival offset in the last 5 s. USB, buffering, clock drift and SDK timestamp "
    "bias remain. Independent cameras, no hardware synchronization or precision guarantee."
)


class _Clock:
    """One tracker per stream. Preserve raw values when translating clock domains."""
    def __init__(self):
        self.samples = deque()
        self.last = None

    def stamp(self, number, device_ms, domain, arrival_ns, wall_ns):
        if not math.isfinite(device_ms):
            raise ValueError("Non-finite RealSense timestamp")
        raw = round(device_ms * 1_000_000)
        old = self.last
        same = old is not None and old["domain"] == domain
        duplicate = int(old is not None and (number == old["frame_no"] or
                        (same and device_ms == old["device_ms"])))
        skipped = 0 if old is None else max(0, number - old["frame_no"] - 1)
        if not same or device_ms < old["device_ms"]:
            self.samples.clear()
        if duplicate and same:
            t = old["t_ns"]
        elif domain in ("system_time", "global_time"):
            t = raw + (arrival_ns - wall_ns)
        else:
            offset = arrival_ns - raw
            while self.samples and arrival_ns - self.samples[0][0] > 5 * _NS:
                self.samples.popleft()
            while self.samples and self.samples[-1][1] >= offset:
                self.samples.pop()
            self.samples.append((arrival_ns, offset))
            t = raw + self.samples[0][1]
        result = dict(t_ns=t, arrival_ns=arrival_ns, device_ms=device_ms, domain=domain,
                      frame_no=number, skipped=skipped, duplicate=duplicate)
        self.last = result.copy()
        return result


def _raw_metadata(rs, frame):
    values = {}
    for key, attr in (("sensor_us", "sensor_timestamp"),
                      ("frame_timestamp_us", "frame_timestamp"), ("counter", "frame_counter")):
        flag = getattr(rs.frame_metadata_value, attr, None)
        try:
            if flag is not None and frame.supports_frame_metadata(flag):
                values[key] = int(frame.get_frame_metadata(flag))
        except RuntimeError:
            pass  # Optional fields vary across firmware/USB backends.
    return values


class _Camera:
    def __init__(self, rs, pipeline):
        self.rs, self.pipeline = rs, pipeline
        self.clock = _Clock()

    def read(self):
        ok, frames = self.pipeline.try_wait_for_frames(500)
        if not ok:
            return None
        arrival = time.monotonic_ns()
        wall = time.time_ns()
        arrival = (arrival + time.monotonic_ns()) // 2
        color = frames.get_color_frame()
        if not color:
            return None
        domain = str(color.get_frame_timestamp_domain()).split(".")[-1]
        meta = self.clock.stamp(int(color.get_frame_number()), float(color.get_timestamp()),
                                 domain, arrival, wall)
        meta.update(_raw_metadata(self.rs, color))
        # Never retain an SDK-owned frame in the video writer queue.
        bgr = np.asanyarray(color.get_data()).copy(order="C")
        return bgr, meta


class _Sim:
    def __init__(self, side, start):
        self.side, self.start = side, start
        self.clock = _Clock()
        self.next = 0
        self.base = np.full((480, 848, 3), (36, 28, 22), np.uint8)
        self.base[::40] = self.base[:, ::40] = (62, 52, 44)
        self.color = (255, 190, 64) if side == "left" else (48, 160, 255)

    def read(self):
        due = self.start + self.next * _NS // _FPS
        wait = due - time.monotonic_ns()
        if wait > 0:
            time.sleep(wait / _NS)
        now = time.monotonic_ns()
        n = max(self.next, (now - self.start) * _FPS // _NS)
        self.next = n + 1
        t = self.start + n * _NS // _FPS
        image = self.base.copy()
        cv2.putText(image, f"SIM  {self.side.upper()}   frame {n}", (38, 72),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.25, self.color, 2, cv2.LINE_AA)
        cv2.putText(image, f"monotonic  {t / _NS:.6f} s", (38, 134),
                    cv2.FONT_HERSHEY_SIMPLEX, .85, (235, 235, 235), 2, cv2.LINE_AA)
        cv2.circle(image, (60 + n * 8 % 728, 280 + int(65 * math.sin(n / 15))),
                   28, self.color, -1, cv2.LINE_AA)
        meta = self.clock.stamp(n, (t - self.start) / 1e6, "simulated", now, 0)
        meta["t_ns"] = t
        return image, meta


def _devices(rs, ctx, serials):
    info = rs.camera_info
    wanted = set(serials.values())
    found = {}
    for device in ctx.query_devices():
        if not device.supports(info.serial_number):
            continue
        serial = device.get_info(info.serial_number)
        if serial not in wanted:
            continue
        name = device.get_info(info.name)
        if "D405" not in name.upper():
            raise ValueError(f"指定设备 {serial} 是 {name}，需要 D405")
        found[serial] = dict(name=name, serial=serial)
        for attr in ("usb_type_descriptor", "firmware_version"):
            token = getattr(info, attr, None)
            if token is not None and device.supports(token):
                found[serial][attr] = device.get_info(token)
    missing = wanted - found.keys()
    if missing:
        raise RuntimeError(f"未找到指定的 D405 {sorted(missing)}")
    return found


class _Unsupported(RuntimeError):
    pass


def _start(rs, ctx, serial, width, info, stack):
    pipe, config = rs.pipeline(ctx), rs.config()
    config.disable_all_streams()
    config.enable_device(serial)
    config.enable_stream(rs.stream.color, width, 480, rs.format.bgr8, _FPS)
    if not config.can_resolve(rs.pipeline_wrapper(pipe)):
        raise _Unsupported(f"{serial} 无法配置 {width}x480 BGR8 @ 30 Hz")
    try:
        active = pipe.start(config)
    except RuntimeError as exc:
        # A USB backend can reject bandwidth even after profile resolution.
        message = str(exc).lower()
        if any(token in message for token in ("resolve requests", "bandwidth",
                                               "no space left on device")):
            raise _Unsupported(f"{serial} {exc}") from exc
        raise
    stack.callback(pipe.stop)
    if active.get_device().get_info(rs.camera_info.serial_number) != serial:
        raise RuntimeError("RealSense 启动的设备与指定序列号不符")
    profile = active.get_stream(rs.stream.color).as_video_stream_profile()
    if ((profile.width(), profile.height(), profile.fps()) != (width, 480, _FPS)
            or profile.format() != rs.format.bgr8):
        raise _Unsupported(f"{serial} 未获得指定的 {width}x480 BGR8 @ 30 Hz")
    intr = profile.get_intrinsics()
    calibration = dict(width=intr.width, height=intr.height, fx=intr.fx, fy=intr.fy,
                       ppx=intr.ppx, ppy=intr.ppy, model=str(intr.model),
                       coeffs=list(intr.coeffs))
    meta = dict(info, width=width, height=480, fps=_FPS, format="BGR8",
                intrinsics=calibration, timestamp_method=_CLOCK_NOTE)
    return _Camera(rs, pipe), meta


@contextmanager
def open_pair(serials: dict[str, str], simulate: bool = False):
    """Yield ({side: source}, {side: metadata}). Call read from one worker per side."""
    if simulate:
        start = time.monotonic_ns()
        sources = {s: _Sim(s, start) for s in _SIDES}
        meta = {s: dict(serial=serials.get(s) or f"sim-{s}", name="SIM", width=848,
                        height=480, fps=_FPS, format="BGR8", intrinsics=None,
                        timestamp_method="Shared synthetic 30 Hz monotonic clock.")
                for s in _SIDES}
        yield sources, meta
        return
    if (set(serials) != set(_SIDES) or any(not isinstance(v, str) or not v.strip()
                                           for v in serials.values())
            or serials["left"] == serials["right"]):
        raise ValueError("必须明确指定左右两台不同的 D405 序列号")
    import pyrealsense2 as rs

    ctx = rs.context()
    devices = _devices(rs, ctx, serials)
    for width in (848, 640):
        with ExitStack() as stack:
            sources, meta = {}, {}
            try:
                for side in _SIDES:
                    serial = serials[side]
                    sources[side], meta[side] = _start(rs, ctx, serial, width, devices[serial], stack)
            except _Unsupported as exc:
                if width == 640:
                    raise RuntimeError("双 D405 无法同时配置 640x480 @ 30 Hz，拒绝降低帧率") from exc
                warnings.warn(f"{exc}。两侧改用 640x480 @ 30 Hz，请检查 USB 连接和带宽。",
                              RuntimeWarning, stacklevel=2)
                continue
            yield sources, meta
            return
