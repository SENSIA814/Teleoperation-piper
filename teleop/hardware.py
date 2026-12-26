"""Passive SocketCAN feedback. Only LiveArm has a transmitter, using AgileX SDK V3."""
from dataclasses import dataclass
import math
import struct
import time

import can
import numpy as np
from scipy.spatial.transform import Rotation

from kinematics import STROKE, FINGERS, JOINTS, SIDES

MDEG = math.pi / 180000
DEFAULT_MOVE_SPEED = 20
MAX_MOVE_SPEED = 40
STATUS = 0x2A1
POSE = (0x2A2, 0x2A3, 0x2A4)
ANGLES = (0x2A5, 0x2A6, 0x2A7)
CLAW = 0x2A8
DRIVES = tuple(range(0x261, 0x267))
RX = (STATUS, *POSE, *ANGLES, CLAW, *DRIVES)
COMMANDS = (*range(0x150, 0x160), 0x470, 0x471, 0x474, 0x475, 0x479, 0x47A, 0x47D)
CAN_QUIET = 2.0


class ExternalControl(ValueError):
    """Another sender was observed on a monitored control ID."""


@dataclass
class Feedback:
    q: dict
    xyz: np.ndarray
    rpy: np.ndarray
    enabled: tuple
    mode: int
    grip_enabled: bool
    problems: list
    stamp: float
    raw_width_mm: float | None = None
    move_mode: int = 0
    teach_status: int = 0
    grip_stamp: float | None = None
    motion_status: int = 0

    @property
    def teach_ended(self):
        # 0x2A1 byte 0 selects teaching, byte 3 must say recording ended.
        return self.mode == 2 and self.teach_status == 2 and all(self.enabled)


def teach_pair(readings):
    return set(readings) == set(SIDES) and all(f.teach_ended for f in readings.values())


def enabled_can_pair(readings):
    """Both controllers in CAN MOVE J, at target, with all six motors enabled."""
    return set(readings) == set(SIDES) and all(
        f.mode == 1 and f.move_mode == 1 and f.motion_status == 0
        and f.teach_status in (0, 2) and len(f.enabled) == 6 and all(f.enabled)
        and not f.problems for f in readings.values())


class CanTakeover:
    """Continuous observations, shared by passive check and the PC E gate."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.since = self.last = None
        self.reference = {}
        self.modes = None

    def observe(self, readings, now):
        # Call only after BOTH monitors have drained their receive queues and
        # passed feedback checks. A missing poll cannot count as quiet time.
        if not enabled_can_pair(readings):
            self.reset()
            return
        modes = tuple(readings[s].teach_status for s in SIDES)
        q = {k: v for f in readings.values() for k, v in f.q.items()}
        if (self.last is None or not 0 <= now - self.last < .1 or modes != self.modes
                or any(abs(q[n] - self.reference[n]) > math.radians(.4)
                       for side in SIDES for n in JOINTS[side])
                or any(abs(q[n] - self.reference[n]) > .0005 for n in FINGERS.values())):
            self.since, self.modes, self.reference = now, modes, q
        self.last = now

    @property
    def ready(self):
        return self.since is not None and self.last - self.since >= CAN_QUIET


def decode(side, records, now):
    """Check kernel RX timestamps individually. Never treat a partial refresh as fresh."""
    for ident in RX:
        if ident not in records:
            raise ValueError(f"{side} 缺少 CAN 帧 {ident:#x}")
        stamp, data = records[ident]
        if len(data) != 8 or not -.003 <= now - stamp < (.15 if ident in DRIVES else .10):
            raise ValueError(f"{side} CAN 帧过期或长度异常 {ident:#x}")
    def pairs(ids):
        return [v for i in ids for v in struct.unpack(">ii", records[i][1])]

    q = dict(zip(JOINTS[side], (x * MDEG for x in pairs(ANGLES))))
    grip, _, flags, mode = struct.unpack(">ihBB", records[CLAW][1])
    if mode != 0:
        raise ValueError(f'{side} 夹爪反馈不是行程模式，拒绝用角度推算宽度')
    q[FINGERS[side]] = min(STROKE, max(0., grip / 2e6))
    v = pairs(POSE)
    status = records[STATUS][1]
    drive = tuple(records[i][1][5] for i in DRIVES)
    problems = []
    if (status[1] or any(status[6:]) or status[0] not in (0, 1, 2)
            or status[3] not in (0, 2) or (status[0] == 2 and status[3] != 2)):
        problems.append(f"控制模式/状态异常 {status.hex()}")
    if any(b & 0xBF for b in drive):
        problems.append(f"电机告警 {bytes(drive).hex()}")
    if not -2000 <= grip <= round(2e6 * STROKE) + 2000 or flags & 0x3F:
        problems.append(f"夹爪异常 {grip/1000:.2f} mm，状态 {flags:#x}")
    return Feedback(q, np.array(v[:3]) * 1e-6, np.array(v[3:]) * MDEG,
                    tuple(bool(b & 64) for b in drive), status[0], bool(flags & 64),
                    problems, min(records[i][0] for i in RX), grip / 1000., status[2], status[3],
                    records[CLAW][0], motion_status=status[4])


def check_pose(model, side, feedback):
    p = model.fk(side, feedback.q)
    distance = 1000 * np.linalg.norm(p.translation - feedback.xyz)
    angle = math.degrees(Rotation.from_matrix(
        p.rotation @ Rotation.from_euler("xyz", feedback.rpy).as_matrix().T).magnitude())
    return float(distance), float(angle)


def preflight(model, side, feedback, *, allow_ended_teach=False):
    problems = list(feedback.problems)
    if feedback.mode not in (0, 1) and not (allow_ended_teach and feedback.teach_ended):
        problems.append(f"控制模式 {feedback.mode:#04x}，示教状态 {feedback.teach_status:#04x}，不可直接接管")
    mm, deg = check_pose(model, side, feedback)
    if mm > 8 or deg > 4:
        problems.append(f"末端反馈与运动学不符 {mm:.1f} mm / {deg:.1f}°")
    return problems


class Monitor:
    """No SDK connection, firmware queries, mode or enable frames in preview/check."""
    def __init__(self, side, channel):
        self.side, self.channel = side, channel
        self.records = {}
        self.external = None
        filters = [dict(can_id=i, can_mask=0x7ff, extended=False) for i in (*RX, *COMMANDS)]
        self.bus = can.Bus(interface="socketcan", channel=channel, can_filters=filters,
                           receive_own_messages=False, ignore_config=True)

    def poll(self):
        drained = False
        for _ in range(1500):
            msg = self.bus.recv(0.)
            if msg is None:
                drained = True
                break
            if msg.is_extended_id or msg.is_remote_frame or msg.is_error_frame:
                continue
            if msg.arbitration_id in COMMANDS:
                self.external = time.monotonic()
            elif msg.arbitration_id in RX:
                self.records[msg.arbitration_id] = (msg.timestamp, bytes(msg.data))
        if self.external is not None and time.monotonic() - self.external < CAN_QUIET:
            raise ExternalControl(f"{self.channel} 检测到其他控制指令，请关闭其它控制器")
        if not drained:
            raise ValueError(f"{self.channel} CAN 接收队列过长")
        return decode(self.side, self.records, time.time())

    def close(self):
        self.bus.shutdown()


class Encoder:
    """Use the SDK encoder with one SocketCAN handle per arm and checked sends."""
    def __init__(self):
        import piper_sdk.piper_msgs.msg_v3 as v3
        from piper_sdk.protocol.protocol_v3 import C_PiperParserV3
        self.v3, self.parser = v3, C_PiperParserV3()
        self.msg = v3.PiperMessage()

    def frame(self, kind, field, payload):
        self.msg.type_ = getattr(self.v3.ArmMsgType, "PiperMsg" + kind)
        setattr(self.msg, field, payload)
        raw = can.Message()
        if not self.parser.EncodeMessage(self.msg, raw) or len(raw.data) != 8:
            raise RuntimeError(f"编码失败 {kind}")
        return can.Message(arbitration_id=raw.arbitration_id, is_extended_id=False,
                           data=raw.data, check=True)

    def enable(self, on):
        return self.frame("MotorEnableDisableConfig", "arm_motor_enable",
                          self.v3.ArmMsgMotorEnableDisableConfig(7, 2 if on else 1))

    def read_travel(self, side, channel):
        """Read the controller configuration once, on real startup only.

        0x472, search_content=1 is a query, never a limit-setting packet.
        0x473 reports signed angles in 0.1 degrees, max first.
        """
        travel = {}
        with can.Bus(interface="socketcan", channel=channel, ignore_config=True,
                     receive_own_messages=False,
                     can_filters=[dict(can_id=0x473, can_mask=0x7ff, extended=False)]) as bus:
            for i, name in enumerate(JOINTS[side], 1):
                request = self.frame("SearchMotorMaxAngleSpdAccLimit",
                                     "arm_search_motor_max_angle_spd_acc_limit",
                                     self.v3.ArmMsgSearchMotorMaxAngleSpdAccLimit(i, 1))
                if request.arbitration_id != 0x472 or request.data != bytes([i, 1] + [0]*6):
                    raise ValueError("控制器参数查询帧不匹配")
                for _ in range(3):
                    started = time.time()
                    bus.send(request, timeout=.01)
                    reply = bus.recv(.12)
                    if (reply is None or reply.arbitration_id != 0x473 or
                            reply.is_extended_id or reply.is_remote_frame or reply.is_error_frame or
                            len(reply.data) != 8 or reply.timestamp < started or reply.data[0] != i):
                        continue
                    hi, lo = struct.unpack_from(">hh", reply.data, 1)
                    if lo >= hi:
                        raise ValueError(f"{channel} J{i} 控制器范围无效")
                    travel[name] = (lo * 100 * MDEG, hi * 100 * MDEG)
                    break
                else:
                    raise ValueError(f"{channel} J{i} 未读到控制器参数，未请求使能")
        return travel

    def can_mode(self, speed):
        """One V3 0x151 frame only. No joint, gripper, enable or trajectory command."""
        if not 1 <= speed <= MAX_MOVE_SPEED:
            raise ValueError("速度超出范围")
        return self.frame("MotionCtrl_2", "arm_motion_ctrl_2",
                          self.v3.ArmMsgMotionCtrl_2(1, 1, speed, 0, 0, 0))

    def move(self, side, q, speed):
        values = [round(q[n] / MDEG) for n in JOINTS[side]]
        mode = self.can_mode(speed)
        data = self.v3.ArmMsgJointCtrl(*values)
        return [mode] + [self.frame("JointCtrl_" + pair, "arm_joint_ctrl", data)
                         for pair in ("12", "34", "56")]

    def grip(self, single_finger, on=True):
        if not 0 <= single_finger <= STROKE:
            raise ValueError("夹爪目标超出范围")
        return self.frame("GripperCtrl", "arm_gripper_ctrl_v3",
                          self.v3.ArmMsgGripperCtrl_V3(round(single_finger * 2e6),
                                                   500 if on else 0, int(on), 0))


class LiveArm(Monitor):
    def __init__(self, side, channel):
        self.encoder = Encoder()
        self.travel = self.encoder.read_travel(side, channel)
        super().__init__(side, channel)
        self.touched = self.gripped = False

    def send(self, frames):
        for frame in frames:
            if frame.arbitration_id not in (0x471, 0x151, 0x155, 0x156, 0x157, 0x159):
                raise ValueError("意外的 CAN 控制帧")
            self.bus.send(frame, timeout=.004)
            # A mode request alone is not evidence that we own an enabled arm.
            if frame.arbitration_id != 0x151:
                self.touched = True
            if frame.arbitration_id == 0x159:
                self.gripped = True

    def disable(self):
        if self.touched:
            self.send([self.encoder.enable(False)])
            if self.gripped:
                self.send([self.encoder.grip(0., False)])
