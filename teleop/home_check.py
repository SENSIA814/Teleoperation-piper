"""Passive home assessment. No transmit API, homing command, or calibration.

Uses measured base spacing and approximate geometry from the current pair.
The sampled model does not certify clearance, actuator state after enable,
self-collision, the actual controller trajectory or the physical environment.
"""
from contextlib import ExitStack
import time

import numpy as np

from guard import _chain, _distances, _CLEARANCE, _TOOL
from hardware import Monitor, preflight
from kinematics import Model, JOINTS, SIDES

BUSES = {"left": "can1", "right": "can0"}
BASE_SPACING = .535


def sample(model):
    readings = {}
    traces = {s: [] for s in SIDES}
    issues = set()
    with ExitStack() as stack:
        ports = {}
        for s in SIDES:
            ports[s] = Monitor(s, BUSES[s])
            stack.callback(ports[s].close)
        time.sleep(.075)
        for i in range(75):
            for side, port in ports.items():
                f = readings[side] = port.poll()
                traces[side].append([f.q[n] for n in JOINTS[side]])
                for issue in preflight(model, side, f):
                    issues.add(f"{side}: {issue}")
                if f.mode or any(f.enabled) or f.grip_enabled:
                    issues.add(f"{side}: 未处于全部失能待机状态")
            time.sleep(.02)
    for s, trace in traces.items():
        drift = np.max(np.ptp(np.rad2deg(trace), axis=0))
        if drift > .2:
            issues.add(f"{s}: 静止采样角度变化 {drift:.3f}°")
    return readings, issues


def estimate(model, side, q):
    """Sample normalized joint interpolation. Never pass these samples to a driver."""
    chains, tips = [], []
    for fraction in np.linspace(0., 1., 51):
        posture = {k: (1 - fraction) * q[k] for k in JOINTS[side]}
        offset = (.5 if side == "left" else -.5) * BASE_SPACING
        chains.append(_chain(model.points(side, posture), offset, 0.))
        pose = model.fk(side, posture)
        tips.append(pose.translation + _TOOL * pose.rotation[:, 2])
    return chains, np.array(tips) * 1000


def main():
    m = Model()
    print("仅接收 CAN 反馈。以下为关节插值估算，无法验证实际轨迹、同臂干涉或现场障碍。")
    readings, issues = sample(m)
    chains = {}
    for s, f in readings.items():
        chains[s], tips = estimate(m, s, f.q)
        angles = np.rad2deg([f.q[n] for n in JOINTS[s]])
        print(f"{s} {BUSES[s]} 关节 {angles.round(3)}° / 夹爪 {f.raw_width_mm:.1f} mm")
        print(f"  使能 {sum(f.enabled)}/6，夹爪使能 {f.grip_enabled}，模式 {f.mode}")
        print(f"  夹爪中心尖端位移估算 {np.linalg.norm(tips[-1]-tips[0]):.1f} mm "
              f"其中上下位移 {tips[-1,2]-tips[0,2]:+.1f} mm")
    margin = min(float((_distances(l, r) - _CLEARANCE).min())
                 for l in chains["left"] for r in chains["right"])
    print(f"不同步采样 51×51，估计双臂胶囊最小剩余间隙 {1000*margin:.1f} mm")
    if margin <= 0 or not np.isfinite(margin):
        issues.add("双臂近距离检查失败")
    for issue in sorted(issues):
        print("  检查未通过", issue)
    print("存在启动问题" if issues else "只读检查通过，仍需现场核对安全条件")
    return 2 if issues else 0


if __name__ == "__main__":
    raise SystemExit(main())
