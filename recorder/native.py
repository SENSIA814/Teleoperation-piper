"""USB port/serial binding and standard UVC capture, without vendor control queries."""
from contextlib import contextmanager, ExitStack
import ctypes as c
import os
from pathlib import Path
import re
import subprocess
import warnings

import cv2
import numpy as np


def command(*args):
    return subprocess.run(args, text=True, capture_output=True, check=True, timeout=4,
                          env=dict(os.environ, LC_ALL="C")).stdout


def inventory():
    groups = {}
    metadata = {}
    for path in sorted(Path("/dev").glob("video[0-9]*")):
        d = dict(line.split("=", 1) for line in command(
            "udevadm","info","--query=property","--name",str(path)).splitlines() if "=" in line)
        if d.get("ID_VENDOR_ID") != "8086" or d.get("ID_MODEL_ID") != "0b5b":
            continue
        key = d["ID_PATH"]
        index = int((Path("/sys/class/video4linux") / path.name / "index").read_text())
        group = groups.setdefault(key, dict(path=key, serial=d.get("ID_SERIAL_SHORT")))
        if ":capture:" in d.get("ID_V4L_CAPABILITIES",""):
            formats = command("v4l2-ctl","-d",str(path),"--list-formats-ext")
            if "'YUYV'" not in formats:
                continue
            group["node"] = str(path)
            group["stream_index"] = index
            parts = re.split(r"Size: Discrete ", formats)[1:]
            group["widths"] = [w for w in (848,640) if any(
                p.startswith(f"{w}x480") and "(30.000 fps)" in p for p in parts)]
        elif "'UVCH'" in command("v4l2-ctl","-d",str(path),"--list-formats-meta"):
            metadata[key,index] = str(path)
    devices = [g for g in groups.values() if g.get("node")]
    for g in devices:
        g["meta_node"] = metadata.get((g["path"],g["stream_index"]+1),"")
    return devices


def select(devices, config):
    result = {}
    for side in ("left","right"):
        val = config[side]
        key = val.get("serial")
        path = val.get("path")
        if not key or not isinstance(key,str):
            raise ValueError(f"{side} 腕部相机尚未确认，请先核对 A/B 画面")
        matches = [d for d in devices if d.get("serial")==key]
        if not matches and path:
            matches = [d for d in devices if not d.get("serial") and d["path"]==path]
        if len(matches) != 1:
            raise ValueError(f"{side} 找不到唯一匹配的 D405 {key}，请检查 USB 接口及序列号")
        info = matches[0]
        method = "serial" if info.get("serial") else "physical_port"
        if method == "physical_port":
            warnings.warn(f"{side} D405 未报告 USB 序列号，按已确认接口 {path} 绑定。换线后请重新核对。")
        result[side] = dict(info, configured_serial=key, binding=method)
    if result["left"]["node"] == result["right"]["node"]:
        raise ValueError("两侧不能使用同一设备")
    widths = set(result["left"]["widths"]) & set(result["right"]["widths"])
    if not widths:
        raise RuntimeError("两侧没有共同的 30 FPS 彩色模式")
    return result, max(widths)


class Camera:
    def __init__(self, lib, info, width):
        self.lib = lib
        self.error = c.create_string_buffer(256)
        self.raw = np.empty((480,width,2),dtype=np.uint8)
        self.timing = (c.c_uint64 * 6)()
        self.prev = None
        self.handle = lib.camera_open(info["node"].encode(), info.get("meta_node","").encode(),
                                      width, 480, 30, self.error)
        if not self.handle:
            raise OSError(f'{info["node"]} {self.error.value.decode(errors="replace")}')
        if self.error.value:
            info["metadata_warning"] = self.error.value.decode(errors="replace")
            warnings.warn(info["metadata_warning"])

    def close(self):
        self.lib.camera_close(self.handle)

    def read(self):
        rc = self.lib.camera_read(self.handle, self.raw.ctypes.data, self.timing, self.error)
        if rc < 0:
            raise OSError(self.error.value.decode(errors="replace"))
        if rc == 0:
            return None
        num, ns, arrival, pts, header, flags = self.timing
        clock_ok = flags & 0xe000 == 0x2000 and abs(arrival-ns) <= 2_000_000_000
        step = (num-self.prev) % (1<<32) if self.prev is not None else 1
        self.prev = num
        meta = dict(t_ns=ns if clock_ok else arrival, arrival_ns=arrival,
                    frame_no=num, skipped=step-1 if 1 < step < 1<<31 else 0,
                    duplicate=int(step==0), domain="v4l2_monotonic" if clock_ok else "host_arrival",
                    v4l2_ns=ns, timestamp_flags=flags, uvc_header_ns=header or None,
                    uvc_pts=pts if pts < (1<<32) else None)
        return cv2.cvtColor(self.raw,cv2.COLOR_YUV2BGR_YUYV), meta


@contextmanager
def open_pair(config):
    infos,width = select(inventory(),config)
    if width < 848:
        warnings.warn("一侧不支持 848×480@30，两腕均使用 640×480@30。建议接 USB 3。")
    lib = c.CDLL(str(Path(__file__).with_name("native_rgb.so")))
    lib.camera_open.argtypes = [c.c_char_p,c.c_char_p,c.c_int,c.c_int,c.c_int,c.c_char_p]
    lib.camera_open.restype = c.c_void_p
    lib.camera_read.argtypes = [c.c_void_p,c.c_void_p,c.POINTER(c.c_uint64),c.c_char_p]
    lib.camera_read.restype = c.c_int
    lib.camera_close.argtypes = [c.c_void_p]
    lib.camera_close.restype = None
    sources = {}
    with ExitStack() as stack:
        for s,info in infos.items():
            info.update(width=width,height=480,fps=30,name="RealSense D405",format="YUYV",
                        timestamp_method="V4L2 monotonic when available; UVC PTS in native ticks",
                        intrinsics=None)
            sources[s] = Camera(lib,info,width)
            stack.callback(sources[s].close)
        yield sources,infos
