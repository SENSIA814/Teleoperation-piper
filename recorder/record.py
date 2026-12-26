"""One process per episode. No dependencies on the teleoperation program."""
import argparse
from collections import Counter
from contextlib import ExitStack
import csv
import json
import math
from pathlib import Path
from queue import Queue, Full, Empty
import shutil
import signal
import sys
import threading
import time

import cv2
import alignment
import armdata
import passive_can
from episode_output import recording_directory, snapshot

BASE = Path(__file__).resolve().parent
SIDES = ("left","right")
NS = 1_000_000_000
FRAME_FIELDS = ("index","t_ns","arrival_ns","device_ms","domain","frame_no",
                "skipped","duplicate","sensor_us","frame_timestamp_us","counter",
                "uvc_pts","uvc_header_ns","v4l2_ns","timestamp_flags")


def dump(path, obj):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=2, allow_nan=False)+"\n",encoding="utf-8")
    tmp.replace(path)


def parse(args=None):
    p = argparse.ArgumentParser(description="双腕 RGB + 双臂 CAN 单次录制。Ctrl+C 保存退出")
    p.add_argument("--output", required=True, type=Path, help="本条轨迹的保存目录")
    p.add_argument("--overwrite", action="store_true",
                   help="重录同名轨迹，录制并校验成功后替换旧版")
    p.add_argument("--task", choices=["Insert","Transfer","Select","Flip"])
    p.add_argument("--config",type=Path, default=BASE/"cameras.json")
    p.add_argument("--seconds",type=float,help="可选，自动结束时长（秒）")
    p.add_argument("--simulate",action="store_true",help="仅模拟，不打开 CAN 或相机")
    a=p.parse_args(args)
    if a.seconds is not None and (not math.isfinite(a.seconds) or a.seconds<=0):
        p.error("--seconds 必须大于零")
    a.output=a.output.expanduser().absolute()
    a.previous = None
    if a.output.exists() or a.output.is_symlink():
        if not a.overwrite:
            p.error(f"拒绝覆盖已有路径 {a.output}，要重录此条请加 --overwrite")
        try:
            a.previous = snapshot(a.output, a.simulate)
        except (ValueError, OSError) as exc:
            p.error(str(exc))
    return a


def health(seen, now):
    bad = {}
    for side in SIDES:
        if now-seen.get((side,"rgb"),-NS) > 150_000_000:
            bad[side+"-rgb"] = f"{side} 腕部 RGB 超过 150 ms 没有新帧"
        missing = []
        for cid in sorted(armdata.REQUIRED_IDS):
            limit = 500_000_000 if 0x261<=cid<=0x266 else 100_000_000
            if now-seen.get((side,cid),-NS)>limit:
                missing.append(hex(cid))
        if missing:
            bad[side+"-can"] = f"{side} 机械臂缺少新反馈 " + " ".join(missing)
    return bad


class Episode:
    def __init__(self,root):
        self.root = root
        self.stop = threading.Event()
        self.terminated = False
        self.start_ns = self.end_ns = 0
        self.seen = {}
        self.frames = Counter()
        self.counts = Counter()
        self.errors = []
        self.last_warn = {}
        self.warm = Counter()
        self.lock = threading.Lock()
        self.opened = set()

    def finish(self, signum=None, *_):
        if signum == signal.SIGTERM:
            self.terminated = True
        if not self.end_ns:
            self.end_ns = time.monotonic_ns()
            self.stop.set()

    def warn(self, key, message):
        with self.lock:
            now = time.monotonic_ns()
            self.counts[key] += 1
            if key in self.last_warn and now-self.last_warn[key] < 2*NS:
                return
            self.last_warn[key] = now
            print(f"[警告] {message}",file=sys.stderr,flush=True)
            with (self.root/"warnings.jsonl").open("a",encoding="utf-8") as out:
                print(json.dumps(dict(t_ns=now,code=key,message=message),
                                 ensure_ascii=False),file=out)

    def worker(self, name, func, *args):
        def work():
            try:
                func(*args)
            except Exception as exc:
                self.errors.append(f"{name}: {type(exc).__name__} {exc}")
                self.finish()
                print(f"[错误] {self.errors[-1]}",file=sys.stderr)
        t=threading.Thread(target=work,name=name,daemon=True)
        t.start()
        return t

    def capture(self,side,source,inbox):
        prev=None
        # The USB2 wrist can take almost a full frame period to deliver a frame.
        # Drain only pre-cutoff timestamps on stop, never append later movement.
        while not self.stop.is_set() or (self.start_ns and time.monotonic_ns()-self.end_ns < 180_000_000):
            try:
                item = source.read()
            except (RuntimeError,OSError) as exc:
                self.warn(side+"-read", f"{side} 相机读取异常 {exc}")
                self.stop.wait(.1)
                continue
            if item is None:
                continue
            image,meta = item
            stamp = meta["t_ns"]
            if self.end_ns and stamp >= self.end_ns:
                break
            if meta["skipped"]:
                self.warn(side+"-skip",f'{side} 相机帧号跳过 {meta["skipped"]} 帧，继续录制')
            if prev is not None and stamp-prev>52_000_000:
                self.warn(side+"-gap", f"{side} 相邻采集时间相差 {(stamp-prev)/1e6:.1f} ms，继续录制")
            prev=stamp
            if meta["duplicate"]:
                self.warn(side+"-dup",f"{side} 相机帧号或时间戳重复")
            else:
                self.seen[side,"rgb"] = meta["arrival_ns"]
                self.warm[side] += 1
            if not self.start_ns or stamp < self.start_ns:
                continue
            if meta["domain"]=="host_arrival":
                self.warn(side+"-clock", f"{side} 相机时间异常，使用主机接收时间")
            if "uvc_pts" in meta and meta["uvc_pts"] is None:
                self.warn(side+"-pts",f"{side} 缺少 UVC 原始时间戳，保留内核时间")
            try:
                inbox.put_nowait(item)
            except Full:
                self.warn(side+"-queue",f"{side} 写盘队列满，跳过一帧")

    def encode(self,side,info,inbox,done):
        size = info["width"],info["height"]
        writer = cv2.VideoWriter(str(self.root/f"{side}.avi"),cv2.VideoWriter_fourcc(*"MJPG"),30.,size)
        if not writer.isOpened():
            raise OSError(f"{side} 无法创建 MJPEG 视频")
        try:
            with (self.root/f"{side}_frames.csv").open("x",newline="",encoding="utf-8") as out:
                table=csv.DictWriter(out,fieldnames=FRAME_FIELDS)
                table.writeheader()
                self.opened.add(side)
                while not done.is_set() or not inbox.empty():
                    try:
                        image,meta=inbox.get(timeout=.1)
                    except Empty:
                        continue
                    if image.shape != (size[1],size[0],3):
                        raise ValueError(f"{side} 相机分辨率发生变化")
                    writer.write(image)
                    table.writerow(dict(meta,index=self.frames[side]))
                    self.frames[side]+=1
                    if self.frames[side] % 30 == 0:
                        out.flush()
        finally:
            writer.release()

    def monitor(self,args,info,buses):
        start=time.monotonic()
        while not self.stop.wait(.025):
            now=time.monotonic_ns()
            missing=health(self.seen, now)
            warmed=all(self.warm[s]>=10 and s in self.opened for s in SIDES)
            if not missing and warmed:
                break
            if time.monotonic()-start>6:
                for k,m in missing.items():
                    self.warn(k,m)
                raise RuntimeError("启动检查失败，双腕或双臂没有完整反馈")
        if self.stop.is_set():
            return
        self.start_epoch_ns=time.time_ns()
        self.start_ns=time.monotonic_ns()
        self.meta = dict(schema=1,simulation=args.simulate,start_ns=self.start_ns,
                         start_epoch_ns=self.start_epoch_ns,buses=buses,cameras=info,
                         clock="CLOCK_MONOTONIC ns", fps=30,third_camera="external",
                         can_initial="One last pre-start reading per feedback ID at original time",
                         video="MJPEG AVI, use frames.csv indices for timing, no image padding",
                         raw_camera_time="uvc_pts (device ticks) with v4l2_ns and arrival_ns (host)",
                         units="m, rad, s unless column suffix specifies otherwise")
        dump(self.root/"metadata.json",self.meta)
        print(f"正在录制 {args.output}   Ctrl+C 结束并保存",flush=True)
        show=0
        old=set()
        while not self.stop.wait(.025):
            now=time.monotonic_ns()
            missing=health(self.seen,now)
            for k,m in missing.items():
                self.warn(k,m+"，继续保存其余数据")
            for k in old-set(missing):
                print(f"[恢复] {k}",flush=True)
            old=set(missing)
            elapsed=(now-self.start_ns)/NS
            if elapsed >= show:
                print(f'{elapsed:6.1f}s   左 {self.frames["left"]} 帧  右 {self.frames["right"]} 帧  异常源 {len(missing)}',flush=True)
                show+=5
                if shutil.disk_usage(self.root).free < 256*1024**2:
                    raise OSError("磁盘剩余空间不足，提前结束")
            if args.seconds is not None and elapsed >= args.seconds:
                self.finish()

    def run(self,args,cams,info,buses):
        done=threading.Event()
        queues={s:Queue(45) for s in SIDES}
        encoders = [self.worker(s+"-video",self.encode,s,info[s],queues[s],done) for s in SIDES]
        readers = [self.worker("CAN",passive_can.collect,self,buses,args.simulate)]
        readers += [self.worker(s+"-rgb",self.capture,s,cams[s],queues[s]) for s in SIDES]
        try:
            self.monitor(args,info,buses)
        except Exception as exc:
            self.errors.append(str(exc))
        finally:
            self.finish()
            for t in readers:
                t.join()
            done.set()
            for t in encoders:
                t.join()

    def summarize(self, replacing=False):
        print("已停止采集，正在校验视频和对齐原始数据，请等待保存完成。",flush=True)
        length=self.end_ns-self.start_ns
        ticks=[self.start_ns+((2*k+1)*NS)//60 for k in range((length*30+NS//2)//NS)]
        self.meta.update(end_ns=self.end_ns,end_epoch_ns=self.start_epoch_ns+length,
                         duration_s=length/NS)
        dump(self.root/"metadata.json",self.meta)
        report=dict(duration_s=length/NS,warnings=dict(self.counts),errors=self.errors)
        for s in SIDES:
            cap=cv2.VideoCapture(str(self.root/f"{s}.avi"))
            try:
                n=int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
                if not cap.isOpened() or n!=self.frames[s] or not n or not cap.read()[0]:
                    self.errors.append(f"{s} 视频校验失败，视频 {n} 帧，索引 {self.frames[s]} 帧")
            finally:
                cap.release()
        for name,mod in (("video",alignment),("arms",armdata)):
            try:
                report[name]=mod.export(self.root,ticks)
            except Exception as exc:
                self.errors.append(f"{name} 导出失败 {exc}")
        if not ticks:
            self.errors.append("片段过短，无对齐样本")
        for s in SIDES:
            if "video" in report:
                row=report["video"][s]
                row["skip_percent"]=round(100*row["skipped"]/max(1,row["frames"]+row["skipped"]),3)
                row["missing_tick_percent"]=round(100*row["missing_ticks"]/max(1,len(ticks)),3)
        if replacing and "arms" in report and not report["arms"]["complete_feedback_rows"]:
            self.errors.append("双臂没有完整反馈样本，取消替换")
        if replacing and self.terminated:
            self.errors.append("重录收到终止信号，取消替换")
        report["saved"]=not self.errors
        dump(self.root/"report.json",report)
        if "video" in report:
            v=report["video"]
            for s in SIDES:
                row=v[s]
                print(f'{s}   {row["frames"]} 帧  {row["fps"]} FPS  跳帧 {row["skipped"]} ({row["skip_percent"]}%)  重复 {row["duplicates"]}  对齐缺失 {row["missing_ticks"]}/{len(ticks)}')
            print("双路有效配对时差 (ms)", v["fresh_pair_abs_ms"])
        if "arms" in report:
            print(f'双臂完整反馈 {report["arms"]["complete_feedback_rows"]}/{len(ticks)}，指令帧 {report["arms"]["command_frames"]}')
        print(f'时长 {length/NS:.3f} s')


def main(args=None):
    a=parse(args)
    cv2.setNumThreads(1)
    if a.simulate:
        from wrist import open_pair
        manager=open_pair({},simulate=True)
        buses={"left":"sim1","right":"sim0"}
    else:
        import native
        if not a.config.is_file():
            raise ValueError("缺少左右相机配置，先按画面确认 cameras.json")
        cfg=json.loads(a.config.read_text(encoding="utf-8"))
        buses=cfg["buses"]
        if set(buses)!=set(SIDES) or len(set(buses.values()))!=2:
            raise ValueError("左右 CAN 接口必须不同")
        for name in buses.values():
            if not name or not Path("/sys/class/net",name).is_dir():
                raise ValueError(f"未找到 {name}，请检查 CAN 连接")
        manager=native.open_pair(cfg)
    print("正在检查双腕 RGB 和双臂 CAN。此程序不下发控制指令。",flush=True)
    with ExitStack() as stack:
        with manager as (cams,info):
            root = stack.enter_context(recording_directory(a.output, a.previous, a.simulate))
            run=Episode(root)
            dump(root/"labels.json",dict(episode=a.output.name,task=a.task,experiment=None,
                 layout=None,required_pause_s=None,retried=None,success=None,notes=None))
            for s in SIDES:
                print(s,buses[s],info[s]["name"],info[s].get("serial") or info[s].get("path"),
                      info[s]["width"],"x",info[s]["height"],"@ 30 FPS")
            signal.signal(signal.SIGINT,run.finish)
            signal.signal(signal.SIGTERM,run.finish)
            run.run(a,cams,info,buses)
        if run.start_ns:
            run.summarize(replacing=a.previous is not None)
        else:
            run.errors.append("未开始录制，本目录不计入有效轨迹")
            dump(root/"report.json",dict(saved=False,errors=run.errors))
        if run.errors:
            raise RuntimeError(" / ".join(run.errors))
        if a.previous is not None and run.terminated:
            raise RuntimeError("重录收到终止信号，取消替换")
    if a.previous is not None:
        print(f"已替换原轨迹 {a.output}")
    print(f"质量报告 {a.output / 'report.json'}")
    print("已保存，程序退出。")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError,ValueError,RuntimeError,ImportError,KeyError) as exc:
        print(f"[警告] {exc}",file=sys.stderr)
        sys.exit(2)
