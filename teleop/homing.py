"""Hold-to-run joint zeroing. No CAN access and no gripper targets."""
import math

from follow import filter_step
from guard import check_scene
from kinematics import ARM_JOINTS, JOINTS, FINGERS, SIDES

HOLD_TIME = .50
HOME_SPEED = .90
HOME_TIMEOUT_REFERENCE = .45  # Keep the original timeout independent of the faster A motion.
HOME_LEAD = math.radians(1.)
TOLERANCE = math.radians(.60)


class ZeroPath:
    def __init__(self, stamp):
        self.pressed = stamp
        self.origin = None
        self.started = self.settled = None
        self.position = self.speed = 0.
        self.sent_zero = False
        self.progress = {}
        self.boundary = False

    def prepare(self, actual, ports):
        self.snapshot = actual.copy()
        self.origin = {n: actual[n] for n in ARM_JOINTS}
        for side, port in ports.items():
            for n in JOINTS[side]:
                lo, hi = port.travel[n]
                if not lo <= 0. <= hi:
                    raise ValueError(f"{n} 控制器行程不包含零位")
                if not lo <= actual[n] <= hi:
                    # Encoders can read slightly past a zero end stop at rest.
                    # Only allow a small correction to the zero boundary itself.
                    if abs(actual[n]) > TOLERANCE or 0. not in (lo, hi):
                        raise ValueError(f"{n} 起点在行程外，不能回零")
                    self.origin[n] = 0.
                    self.boundary = True
        self.span = max(abs(x) for x in self.origin.values())
        self.samples = max(1, math.ceil(self.span / math.radians(2.)))
        self.checked = 0

    def ready(self, stamp, actual, ports, model, layout):
        if self.started is not None:
            return True
        if stamp-self.pressed < .15:
            return False
        if self.origin is None:
            self.prepare(actual, ports)
        if (any(abs(actual[n]-self.snapshot[n]) > math.radians(.4) for n in ARM_JOINTS)
                or any(abs(actual[n]-self.snapshot[n]) > .0005 for n in FINGERS.values())):
            raise ValueError("回零准备期间双臂或夹爪仍在移动")
        # Spread the path scan over several control cycles. Recheck each actual
        # and outgoing pair at runtime even after this nominal path passes.
        for _ in range(12):
            if self.checked > self.samples:
                break
            ratio = 1. - self.checked / self.samples
            check_scene(model, {n: x*ratio for n,x in self.origin.items()}, *layout)
            self.checked += 1
        if stamp-self.pressed < HOLD_TIME or self.checked <= self.samples:
            return False
        self.started = stamp
        return True

    def advance(self, actual, stamp, dt):
        if stamp-self.started > 4. + 4.*self.span/HOME_TIMEOUT_REFERENCE:
            raise ValueError("回零超时，检查实际关节位置")
        if self.sent_zero:
            if max(abs(actual[n]) for n in ARM_JOINTS) <= TOLERANCE:
                if self.settled is None:
                    self.settled = stamp
                return None, stamp - self.settled >= .2
            self.settled = None
        end, v = filter_step(self.position, self.speed, self.span, dt, HOME_SPEED)
        if self.span-end < .0001 and self.span-self.position <= HOME_SPEED*dt:
            end = self.span
        # Use one scalar for all 12 joints. The slowest joint sets the pace.
        for n, x in self.origin.items():
            if not x:
                continue
            slope = -x / self.span
            ahead = (x + self.position*slope - actual[n]) * math.copysign(1., slope)
            if ahead >= math.radians(.8):
                since, old = self.progress.setdefault(n, (stamp, actual[n]))
                if abs(old-actual[n]) >= math.radians(.10):
                    self.progress[n] = stamp, actual[n]
                elif stamp-since >= .75:
                    raise ValueError(f"{n} 回零时反馈未跟进")
            else:
                self.progress.pop(n, None)
            end = min(end, self.position + max(0., HOME_LEAD-ahead) / abs(slope))
        self.speed = min(v, (end-self.position)/dt)
        self.position = end
        if self.sent_zero:
            return None, False
        self.sent_zero = end >= self.span
        ratio = 0. if self.sent_zero else 1. - end/self.span
        q = {n: x*ratio for n,x in self.origin.items()}
        if any(not math.isfinite(q[n]) or abs(q[n]-actual[n]) > HOME_LEAD + 1e-8
               for n in ARM_JOINTS):
            raise ValueError("回零目标与反馈偏差超过 1°")
        return q, False
