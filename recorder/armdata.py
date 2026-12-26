"""Offline, receive-only PiPER V3 export. No CAN device or SDK dependency.

Wire fields: agilexrobotics/piper_sdk, piper_sdk/protocol/protocol_v3/
piper_protocol_v3.py and interface/piper_interface_v3.py (GetArmGripperMsgs_V3).
Motor SI scaling: agilexrobotics/pyAgxArm, pyAgxArm/protocols/can_protocol/
drivers/piper/default/parser.py. Torque model: docs/piper/firmware_reference.md
and pyAgxArm/api/constants.py, model 'piper' only. RPY: piper_sdk/kinematics/piper_fk.py.
"""
from bisect import bisect_left
import csv
import math
from pathlib import Path
import struct


SIDES = ("left", "right")
GROUPS = {
    "status": (0x2A1,), "pose": (0x2A2, 0x2A3, 0x2A4),
    "q": (0x2A5, 0x2A6, 0x2A7), "gripper": (0x2A8,),
    "motor": tuple(range(0x251, 0x257)), "driver": tuple(range(0x261, 0x267)),
    "cmd_mode": (0x151,), "cmd_pose": (0x152, 0x153, 0x154),
    "cmd_q": (0x155, 0x156, 0x157), "cmd_gripper": (0x159,),
}
REQUIRED_IDS = frozenset(i for g, ids in GROUPS.items() if not g.startswith("cmd") for i in ids)
COMMAND_IDS = frozenset({0x150, *(i for g, ids in GROUPS.items() if g.startswith("cmd") for i in ids)})
MAX_AGE_MS = {g: (500 if g == "driver" else 100) for g in GROUPS}
MD_RAD = math.pi / 180000.0
NM_PER_A = (1.18125 * 4.0,) * 3 + (0.9576 * 0.813252,) * 3
POSE_FIELDS = ("x_m", "y_m", "z_m", "roll_rad", "pitch_rad", "yaw_rad")
QUAT_FIELDS = ("qx", "qy", "qz", "qw")


def _quat(roll, pitch, yaw):
    """Quaternion xyzw for Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    sr, sp, sy = (math.sin(a / 2) for a in (roll, pitch, yaw))
    cr, cp, cy = (math.cos(a / 2) for a in (roll, pitch, yaw))
    return (sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy,
            cr*cp*sy - sr*sp*cy, cr*cp*cy + sr*sp*sy)


def _decode(cid, data):
    """Decode a single observed frame. Keep commands distinct from feedback."""
    if cid == 0x2A1:
        return dict(zip(("ctrl_mode", "arm_status", "mode_feed", "teach_status",
                         "motion_status", "trajectory_num", "err_code"), struct.unpack(">6BH", data)))
    if cid == 0x150:
        return dict(zip(("cmd_emergency_stop", "cmd_track_ctrl", "cmd_teach_ctrl"), data[:3]))
    if cid == 0x151:
        return dict(zip(("cmd_ctrl_mode", "cmd_move_mode", "cmd_speed_percent", "cmd_mit_mode",
                         "cmd_residence_s", "cmd_installation_pos"), data[:6]))
    if 0x251 <= cid <= 0x256:
        j = cid - 0x250
        speed, current, position = struct.unpack(">hhi", data)
        return {f"velocity{j}_rad_s": speed / 1000, f"motor_current{j}_A": current / 1000,
                f"motor_position{j}_rad": position / 1000,
                f"torque_est{j}_Nm": current / 1000 * NM_PER_A[j-1]}
    if 0x261 <= cid <= 0x266:
        j = cid - 0x260
        volt, foc, motor, status, bus = struct.unpack(">HhbBH", data)
        return {f"voltage{j}_V": volt / 10, f"driver_temp{j}_C": foc, f"motor_temp{j}_C": motor,
                f"driver_status{j}": status, f"enabled{j}": (status >> 6) & 1,
                f"bus_current{j}_A": bus / 1000}
    command = cid in COMMAND_IDS
    p = "cmd_" if command else ""
    if cid in (0x159, 0x2A8):
        value, effort, code, tail = struct.unpack(">ihBB", data)
        mode = (code >> 2) if command else tail
        result = {"cmd_gripper_code": code, "cmd_gripper_set_zero": tail} if command else {
            "gripper_status": code, "gripper_enabled": (code >> 6) & 1}
        result.update({p+"gripper_mode": mode, p+"gripper_value_raw": value,
                       p+"gripper_width_m": value / 1e6 if mode == 0 else None,
                       p+"gripper_angle_rad": value * MD_RAD if mode == 1 else None,
                       p+"gripper_effort_raw": effort, p+"gripper_effort_sdk_Nm": effort / 1000})
        return result
    a, b = struct.unpack(">ii", data)
    if 0x155 <= cid <= 0x157 or 0x2A5 <= cid <= 0x2A7:
        j = 1 + 2 * (cid - (0x155 if command else 0x2A5))
        return {f"{p}q{j}_rad": a * MD_RAD, f"{p}q{j+1}_rad": b * MD_RAD}
    if 0x152 <= cid <= 0x154 or 0x2A2 <= cid <= 0x2A4:
        i = 2 * (cid - (0x152 if command else 0x2A2))
        return {p+"ee_"+POSE_FIELDS[k]: v / 1e6 if k < 3 else v * MD_RAD
                for k, v in enumerate((a, b), i)}
    raise ValueError(f"unsupported ID {cid:#x}")


def _fields(ids):
    return [key for cid in ids for key in _decode(cid, bytes(8))]


def _index(root, ticks, report):
    """Keep only the last observation per ID per tick interval, even for unordered logs."""
    bins = [{side: {} for side in SIDES} for _ in ticks]
    with (root / "raw_can.csv").open(newline="", encoding="utf-8-sig") as src:
        rows = csv.reader(src)
        if next(rows, None) != ["side", "t_ns", "kernel_ns", "can_id", "data_hex"]:
            raise ValueError("unexpected raw_can.csv header")
        with (root / "commands.csv").open("w", newline="", encoding="utf-8") as dst:
            fields = ["side", "t_ns", "kernel_ns", "can_id"] + _fields(sorted(COMMAND_IDS))
            out = csv.DictWriter(dst, fields)
            out.writeheader()
            for row in rows:
                try:
                    side, stamp, kernel, raw_id, raw = row
                    t, cid = int(stamp), int(raw_id, 16)
                    if side not in SIDES or t < 0:
                        raise ValueError
                    if cid not in REQUIRED_IDS and cid not in COMMAND_IDS:
                        report["other_frames"] += 1
                        continue
                    data = bytes.fromhex(raw)
                    if len(data) != 8:
                        raise ValueError
                except ValueError:
                    report["invalid_frames"] += 1
                    continue
                stats = report["sides"][side]["ids"][f"{cid:#x}"]
                if not stats["frames"]:
                    stats["first_ns"] = stats["last_ns"] = t
                stats["frames"] += 1
                stats["first_ns"] = min(stats["first_ns"], t)
                stats["last_ns"] = max(stats["last_ns"], t)
                if cid in COMMAND_IDS:
                    out.writerow(dict(side=side, t_ns=t, kernel_ns=kernel,
                                      can_id=f"{cid:#x}", **_decode(cid, data)))
                    report["command_frames"] += 1
                i = bisect_left(ticks, t)
                if i < len(ticks):
                    bucket = bins[i][side]
                    if cid not in bucket or t >= bucket[cid][0]:
                        bucket[cid] = t, data
    return bins


def export(root: Path, ticks: list[int]) -> dict:
    """Write aligned observations and a per-command-frame timeline. Return JSON metrics."""
    if any(t < 0 for t in ticks) or any(a >= b for a, b in zip(ticks, ticks[1:])):
        raise ValueError("ticks must be nonnegative, strictly increasing monotonic ns")
    report = {
        "rows": len(ticks), "complete_feedback_rows": 0, "command_frames": 0,
        "invalid_frames": 0, "other_frames": 0, "max_age_ms": MAX_AGE_MS.copy(),
        "alignment": "Latest per ID at or before t_ns. Group t_ns=newest, oldest_ns=oldest. "
                     "Blank values if incomplete or stale. Commands are observed frames, not acknowledgements.",
        "pose": "Flange in arm base frame. Quaternion xyzw from Rz(yaw) Ry(pitch) Rx(roll).",
        "torque_est_Nm_per_A": list(NM_PER_A),
        "torque_model": "Standard PiPER pyAgxArm k*b*c estimate from signed motor current, not a torque sensor.",
        "gripper": "V3 mode 0=width, 1=angle. Effort uses piper_sdk 0.001 Nm; "
                   "pyAgxArm labels it N. Raw retained. No gripper current in 0x2A8.",
        "bus_current": "1.5 kg drives can report 0 without a bus current sensor.",
        "sides": {},
    }
    headers = []
    for group, ids in GROUPS.items():
        headers.extend(group+"_"+k for k in ("t_ns", "oldest_ns", "missing", "stale"))
        headers.extend(_fields(ids))
        if group.endswith("pose"):
            headers.extend(("cmd_ee_" if group == "cmd_pose" else "ee_")+k for k in QUAT_FIELDS)
    for side in SIDES:
        report["sides"][side] = {
            "ids": {f"{cid:#x}": {"frames": 0} for cid in sorted(REQUIRED_IDS | COMMAND_IDS)},
            "groups": {g: dict(fresh=0, missing=0, stale=0, max_fresh_age_ms=None,
                               max_fresh_spread_ms=None) for g in GROUPS},
            "width_rows": 0, "complete_feedback_rows": 0, "arm_error_rows": 0,
        }
    bins = _index(root, ticks, report)
    latest = {s: {} for s in SIDES}
    previous_quat = {}
    with (root / "arms_30hz.csv").open("w", newline="", encoding="utf-8") as dst:
        out = csv.writer(dst)
        out.writerow(["t_ns"] + [s+"_"+k for s in SIDES for k in headers])
        for tick, changes in zip(ticks, bins):
            row, complete = [tick], True
            for side in SIDES:
                stats, cache = report["sides"][side], latest[side]
                cache.update(changes[side])
                values, valid = {}, True
                for group, ids in GROUPS.items():
                    times = [cache[cid][0] for cid in ids if cid in cache]
                    missing = len(times) != len(ids)
                    oldest, newest = min(times, default=None), max(times, default=None)
                    stale = not missing and tick - oldest > MAX_AGE_MS[group] * 1_000_000
                    values.update({group+"_t_ns": newest, group+"_oldest_ns": oldest,
                                   group+"_missing": int(missing), group+"_stale": int(stale)})
                    quality = stats["groups"][group]
                    if missing or stale:
                        quality["missing" if missing else "stale"] += 1
                        if not group.startswith("cmd"):
                            valid = False
                        continue
                    quality["fresh"] += 1
                    for k, dt in (("max_fresh_age_ms", tick-oldest), ("max_fresh_spread_ms", newest-oldest)):
                        quality[k] = max(quality[k] or 0, dt / 1e6)
                    for cid in ids:
                        values.update(_decode(cid, cache[cid][1]))
                    if group.endswith("pose"):
                        p = "cmd_ee_" if group == "cmd_pose" else "ee_"
                        quat = _quat(*(values[p+k] for k in POSE_FIELDS[3:]))
                        prev = previous_quat.get((side, group))
                        if prev and sum(a*b for a, b in zip(quat, prev)) < 0:
                            quat = tuple(-v for v in quat)
                        previous_quat[side, group] = quat
                        values.update(zip((p+k for k in QUAT_FIELDS), quat))
                width_ok = values.get("gripper_width_m") is not None
                stats["width_rows"] += int(width_ok)
                stats["arm_error_rows"] += int(bool(values.get("arm_status") or values.get("err_code")))
                stats["complete_feedback_rows"] += int(valid and width_ok)
                complete = complete and valid and width_ok
                row.extend(values.get(k) for k in headers)
            report["complete_feedback_rows"] += int(complete)
            out.writerow(row)
    return report
