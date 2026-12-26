"""Single-event-loop port of OpenArm's PICO follow / clutch / pickup state machine."""
import math
import time
import numpy as np

from follow import Follower, controllers, MAX_JOINT_SPEED
from guard import check_scene
from hardware import (DEFAULT_MOVE_SPEED, CanTakeover, ExternalControl,
                      enabled_can_pair, preflight, teach_pair)
from homing import ZeroPath
from kinematics import SIDES, JOINTS, ARM_JOINTS, FINGERS, STROKE, Model

FRESH = .20
MAX_LEAD = math.radians(3.)
SOFT_LEAD = math.radians(2.25)
NEUTRAL_TIME = .30
GRIP_SPEED = .200    # one finger, m/s; 400 mm/s full aperture
GRIP_LEAD = .010     # 20 mm total, at most two maximum 25 ms increments


class Grips:
    def __init__(self):
        self.held = {}
        self.engaged = set()

    def propose(self, hands, actual, candidate, dt):
        changed = {}
        for side in SIDES:
            n = FINGERS[side]
            measured = actual[n]
            q = self.held.get(side, measured)
            pressed = hands[side].index_pressed
            # A neutral hand at startup, reconnect or resume is not a close command.
            if side not in self.engaged:
                if not pressed:
                    continue
                self.engaged.add(side)
            target = STROKE if pressed else 0.
            limit = GRIP_SPEED * min(dt, .025)
            # Reverse from the measured position if the previous target still
            # leads in the opposite direction. Do not build a backlog on contact.
            if (pressed and q < measured) or (not pressed and q > measured):
                q = measured
            if pressed:
                new = min(target, q + limit, measured + GRIP_LEAD)
            else:
                new = max(target, q - limit, measured - GRIP_LEAD)
            if abs(new - self.held.get(side, measured)) >= 1e-7:
                candidate[n] = changed[side] = new
        return changed


def virtual_pair():
    pose = np.deg2rad([0., 58., -65., 0., 32., 0.])
    q = {n: float(a) for s in SIDES for n, a in zip(JOINTS[s], pose)}
    return {**q, **dict.fromkeys(FINGERS.values(), .0)}


class Control:
    def __init__(self, mode, ports, layout, scale=.5, speed=DEFAULT_MOVE_SPEED, arms_only=False,
                 journal=None):
        self.mode, self.ports, self.layout = mode, ports, layout
        self.model = Model()
        self.follow = Follower(self.model, scale)
        self.yaw = dict(zip(SIDES, layout[1:]))
        self.speed, self.arms_only = speed, arms_only
        self.actual = virtual_pair() if mode == "simulate" else {}
        self.feedback, self.hands = {}, {}
        self.grips = Grips()
        self.grip_trials = {}
        self.grip_edges = {}
        self.trigger_times = {}
        self.grip_result = {}
        self.home = None
        self.session = None
        self.stamp = self.last_tick = self.started = self.last_enable = 0.
        self.state, self.reason = "paused", "等待双手柄，松开全部按键后在电脑按 E"
        self.frames = 0
        self.last_step_frame = 0
        self.disable_until = 0.
        self.fault = ""
        self.ready_since = None
        self.ready_modes = None
        self.takeover = CanTakeover()
        self.switch_sent = {}
        self.switch_ack = set()
        self.can_since = None
        self.require_can = False
        self.neutral_since = None
        self.hold_reference = {}
        self.limited = {}
        self.lag_watch = {}
        self.recovering = set()
        self.journal = journal
        self.period = self.last_sample = 0.
        self.dropped = 0

    def record(self, event, **extra):
        if self.journal is None:
            return
        try:
            self._record(event, **extra)
        except Exception as exc:
            self.journal.error = f"日志采集失败 {exc}"

    def _record(self, event, **extra):
        now, wall = time.monotonic(), time.time()
        info = dict(event=event, state=self.state, reason=self.reason, frames=self.frames,
                    dropped=self.dropped, cycle_ms=round(self.period * 1000, 1),
                    input_ms=round((now-self.stamp)*1000, 1) if self.stamp else None,
                    hands={s: [h.grip, h.index_pressed, h.a, h.b] for s,h in self.hands.items()},
                    limited=list(self.limited), **extra)
        for s, f in self.feedback.items():
            targets = self.follow.command or self.hold_reference
            errors = [math.degrees(targets.get(n, f.q[n])-f.q[n]) for n in JOINTS[s]]
            worst = max(range(6), key=lambda i: abs(errors[i]))
            info[s] = dict(enabled=sum(f.enabled), mode=f.mode, teach=f.teach_status,
                           move_mode=f.move_mode, width_mm=f.raw_width_mm,
                           age_ms=round((wall-f.stamp)*1000, 1),
                           joint=worst+1, lead_deg=round(errors[worst], 3))
        self.journal.emit(info)

    def transition(self, state, reason):
        before = self.state
        if (state, reason) != (before, self.reason):
            if before == "switching" and state not in ("active", "switching"):
                self.record("switch_aborted", sent=list(self.switch_sent),
                            confirmed=sorted(self.switch_ack), cause=reason)
                reason += "。切换未确认，电机可能仍使能，请现场核对两侧模式"
                self.ready_since = None
            self.state, self.reason = state, reason
            if state == "active" and before != "active":
                self.follow.previous_hands = self.hands
            self.record("transition", previous=before)

    def clear_targets(self):
        self.home = None
        self.grip_trials.clear()
        self.grip_edges.clear()
        self.trigger_times.clear()
        self.grips = Grips()
        self.follow.reset()
        self.follow.command.clear()
        self.neutral_since = None
        self.limited.clear()
        self.lag_watch.clear()
        self.recovering.clear()

    def pause(self, reason):
        # Only the PC deliberately leaves follow. Never disable on a network event.
        self.transition("paused", reason)
        self.clear_targets()
        self.hold_reference = {}

    def interlock(self, reason):
        if self.state == "locked":
            return
        if self.state == "paused":
            return self.clear_targets()
        self.transition("locked", reason + "，检查后在电脑按 E")
        self.clear_targets()
        self.hold_reference = {}
        self.ready_since = None

    def hold(self, reason):
        self.neutral_since = None
        if self.state in ("arming", "switching"):
            return self.interlock(reason + "，接管未完成")
        if self.state == "active":
            self.transition("holding", reason + "，双手松开全部按键 0.3 秒后重新握持")
            self.hold_reference = self.follow.command.copy()
            self.clear_targets()
        elif self.mode == "preview":
            self.clear_targets()

    def display(self):
        if self.mode == "preview" and self.actual:
            claws = {FINGERS[s]: width for s, width in self.grips.held.items()}
            return {**self.actual, **self.follow.preview, **claws}
        return self.actual

    def disconnect(self, session):
        if session == self.session:
            self.interlock("PICO 已断开")
            self.hands, self.session = {}, None
            self.record("disconnect")

    def neutral(self):
        return len(self.hands) == 2 and all(
            not h.grip and h.trigger <= .05 and not h.index_pressed
            and not h.a and not h.b for h in self.hands.values())

    def a_only(self):
        return (len(self.hands) == 2 and self.hands["right"].a is True
                and self.hands["left"].a is False and all(
                    not h.grip and h.trigger <= .05 and not h.index_pressed
                    and h.b is False for h in self.hands.values()))

    def receive(self, data, session, stamp):
        try:
            if self.session != session:
                self.interlock("PICO 连接发生变化")
                self.dropped = 0
            elif not 0 < stamp - self.stamp < FRESH:
                self.hold("手柄数据超时")
            self.stamp, self.session = stamp, session
            self.frames += 1
            previous = self.hands
            was_neutral = self.neutral() and previous["right"].a is False
            self.hands = controllers(data, self.yaw)
            if set(self.hands) != set(SIDES):
                return self.hold("手柄定位不完整")
            if self.home is not None:
                if not self.a_only():
                    return self.hold("已中断回零")
                return
            if self.hands["right"].a:
                if self.state != "active" or not was_neutral or not self.a_only():
                    return self.hold("右 A 临时停止")
                self.home = ZeroPath(stamp)
                self.grips = Grips()
                self.grip_trials.clear()
                self.grip_edges.clear()
                self.trigger_times.clear()
                self.follow.reset()
                self.transition("active", "持续单按右 A 0.5 秒开始双臂回零，松键中断")
                return
            if self.state in ("arming", "switching") and not self.neutral():
                return self.interlock("接管过程中检测到按键")
            if self.state == "holding":
                if not self.neutral():
                    self.neutral_since = None
                elif self.neutral_since is None:
                    self.neutral_since = stamp
                return
            if self.state != "active" and self.mode != "preview":
                return
            for s, h in self.hands.items():
                if s not in previous or previous[s].index_pressed != h.index_pressed:
                    self.trigger_times[s] = stamp
            old_scale = self.follow.scale
            self.follow.observe(self.hands)
            if old_scale != self.follow.scale:
                self.record("scale", scale=self.follow.scale)
        except (ValueError, KeyError, TypeError, AttributeError, OverflowError) as exc:
            self.hands = {}
            self.hold(f"手柄输入异常 {exc}")

    def refresh(self):
        if self.mode == "simulate":
            return
        readings, errors = {}, []
        for s in SIDES:
            try:
                readings[s] = self.ports[s].poll()
            except ExternalControl as exc:
                # An external writer on either channel revokes the whole pair.
                # In particular do not retry a pending D/Y against its motors.
                for p in self.ports.values():
                    p.touched = p.gripped = False
                self.disable_until = 0.
                errors.append(str(exc))
            except (ValueError, OSError) as exc:
                errors.append(str(exc))
        self.feedback = readings
        if self.mode == "real":
            for s, f in readings.items():
                if (f.mode not in (0, 1) or f.teach_status not in (0, 2)
                        or self.require_can and (f.mode != 1 or f.move_mode != 1)):
                    # A return to teach or loss of CAN ownership invalidates a
                    # previous handoff, including permission to disable that side.
                    self.ports[s].touched = self.ports[s].gripped = False
        if errors:
            self.actual = {}
            raise ValueError(" / ".join(errors))
        self.actual = {k: v for f in readings.values() for k, v in f.q.items()}

    def needs_takeover(self):
        return (enabled_can_pair(self.feedback)
                and not all(p.touched for p in self.ports.values()))

    def check_robot(self):
        check_scene(self.model, self.actual, *self.layout)
        if self.mode != "real":
            return
        idle = self.state in ("paused", "locked")
        teaching = idle and teach_pair(self.feedback)
        enabled = [v for f in self.feedback.values() for v in f.enabled]
        if idle and any(enabled) and not all(enabled):
            raise ValueError("两侧使能不完整，拒绝接管，请核对两臂")
        if idle and not any(enabled):
            self.require_can = False
            for port in self.ports.values():
                if not port.gripped:
                    port.touched = False
        for s, f in self.feedback.items():
            issues = preflight(self.model, s, f,
                               allow_ended_teach=teaching or self.state == "switching")
            if issues:
                raise ValueError(f"{s} " + " / ".join(issues))
            if self.state in ("active", "holding", "switching") and not all(f.enabled):
                raise ValueError(f"{s} 有电机失能，请检查")
            if self.require_can and not teaching and self.state != "switching" and (
                    f.mode != 1 or f.move_mode != 1):
                raise ValueError(f"{s} 已离开 CAN 关节控制模式")
            if (idle and not teaching and any(f.enabled) and not self.ports[s].touched
                    and not enabled_can_pair(self.feedback)):
                raise ValueError("已有电机使能，直接接管要求双臂均为 CAN MOVE J 且已到位")
            targets = self.hold_reference if self.state == "holding" else self.follow.command
            for n in JOINTS[s]:
                lead = targets.get(n, f.q[n]) - f.q[n]
                if not math.isfinite(lead) or abs(lead) > MAX_LEAD:
                    raise ValueError(f"{n} 已发目标与实测偏差 {math.degrees(lead):.2f}°")
                if self.state == "active" and abs(lead) >= SOFT_LEAD - 1e-6:
                    since, old = self.lag_watch.setdefault(n, (self.last_tick, f.q[n]))
                    if abs(old-f.q[n]) >= math.radians(.1):
                        self.lag_watch[n] = self.last_tick, f.q[n]
                    elif self.last_tick-since >= .6:
                        raise ValueError(f"{n} 跟随滞后且反馈持续未跟进")
                else:
                    self.lag_watch.pop(n, None)

    def check_fresh_output(self):
        if (not 0 <= time.monotonic() - self.stamp < FRESH or
                any(not -.003 <= time.time() - f.stamp < .15 for f in self.feedback.values())):
            raise ValueError("输出前检查失败，输入或反馈已过期")

    def activate(self, now):
        if self.mode == "preview":
            self.reason = "只读模式，显示实测姿态，无法开启跟随"
            return
        if self.state not in ("paused", "locked"):
            return
        if not self.neutral() or not 0 <= now - self.stamp < FRESH:
            return self.transition(self.state, "请先确认双手柄定位、松开握键、扳机和 A/B 再按 E")
        if self.mode == "real":
            if self.ready_since is None or now - self.ready_since < .5:
                return self.transition(self.state, "等待两侧反馈稳定 0.5 秒再按 E")
            if self.needs_takeover():
                return self.take_over_can()
            self.clear_targets()
            self.started, self.last_enable = now, -math.inf
            self.enable_reference = self.actual.copy()
            if teach_pair(self.feedback):
                return self.switch_from_teach()
            self.transition("arming", "使能中，请保持所有按键松开")
        else:
            self.transition("active", "模拟跟随中")

    def take_over_can(self):
        """A fresh PC E claims both arms without sending a single CAN frame."""
        if not self.takeover.ready:
            return self.transition(self.state, "等待 CAN 无其他控制且双臂停稳 2 秒后再按 E")
        # Re-drain both queues at the decision point. A changed pair must
        # never fall through to arming or a mode switch on this keypress.
        self.refresh()
        self.check_robot()
        self.check_fresh_output()
        self.takeover.observe(self.feedback, time.monotonic())
        if not self.takeover.ready:
            return self.transition(self.state, "接管前状态变化，确认停稳后重新按 E")
        self.clear_targets()
        self.hold_reference = {}
        self.last_step_frame = self.frames
        self.require_can = True
        for p in self.ports.values():
            p.touched = True
        self.transition("active", "已接管使能中的双臂，重新握持后移动，或按扳机")
        self.record("can_takeover", observed_s=round(self.takeover.last-self.takeover.since, 3))
        self.takeover.reset()

    def switch_from_teach(self):
        """Only an explicit PC E can enter here. Never retry a partial switch."""
        self.switch_sent, self.switch_ack, self.can_since = {}, set(), None
        self.require_can = True
        self.transition("switching", "示教记录已结束，正在切换双臂至 CAN，请保持松键")
        requests = {s: self.ports[s].encoder.can_mode(1) for s in SIDES}
        for s, frame in requests.items():
            if frame.arbitration_id != 0x151 or bytes(frame.data) != bytes([1,1,1,0,0,0,0,0]):
                raise ValueError(f"{s} CAN 模式请求编码异常")
        for s in SIDES:
            self.check_fresh_output()
            self.ports[s].send([requests[s]])
            self.switch_sent[s] = time.time()
            self.record("switch_request", side=s)

    def confirm_switch(self, now):
        if now - self.started >= 2.:
            return self.interlock("CAN 切换超时，请检查两臂实际模式")
        if not self.neutral():
            return self.interlock("切换期间手柄未松开")
        if any(abs(self.actual[n] - self.enable_reference[n]) > math.radians(.4)
               for n in ARM_JOINTS):
            return self.interlock("切换期间关节位置变化超过 0.4°")
        for s, f in self.feedback.items():
            if f.mode == 2 and f.teach_ended and s not in self.switch_ack:
                continue
            if f.mode != 1 or f.move_mode != 1 or f.teach_status not in (0, 2):
                return self.interlock(f"{s} 切换期间控制模式异常")
            # 'stamp' is the oldest CAN timestamp in this complete set.
            if f.stamp <= self.switch_sent[s]:
                if s in self.switch_ack:
                    return self.interlock(f"{s} 切换反馈时间倒退")
                continue
            if s not in self.switch_ack:
                self.switch_ack.add(s)
                self.ports[s].touched = True
                self.record("switch_ack", side=s)
        if len(self.switch_ack) != len(SIDES):
            return
        if self.can_since is None:
            self.can_since = now
        if self.stamp - self.can_since < NEUTRAL_TIME:
            return
        self.check_fresh_output()
        self.clear_targets()
        self.last_step_frame = self.frames
        self.transition("active", "双臂已切至 CAN，请重新握持后移动，或按扳机")

    def arm(self, now):
        if now - self.started > 2.:
            return self.interlock("使能超时，检查两侧电机，支撑后 D Y 可请求失能")
        if any(abs(q - self.actual[n]) > .025 for n, q in self.enable_reference.items()
               if n in ARM_JOINTS):
            return self.interlock("使能过程中关节发生偏移")
        if all(all(f.enabled) for f in self.feedback.values()):
            self.transition("active", "已使能，独立按住中指握键跟随")
            return
        if now - self.last_enable >= .10:
            self.check_fresh_output()
            for s, port in self.ports.items():
                if not all(self.feedback[s].enabled):
                    port.send([port.encoder.enable(True)])
            self.last_enable = now

    def pace(self, side, base, q, velocity, moving):
        """Scale the whole step before the lag limit. Never conceal an existing error."""
        fraction = 1.
        for n in JOINTS[side]:
            lead, step = base[n] - self.actual[n], q[n] - base[n]
            if step and abs(lead+step) > SOFT_LEAD and abs(lead+step) > abs(lead):
                budget = math.copysign(SOFT_LEAD, step) - lead
                fraction = min(fraction, max(0., budget / step))
        if fraction < 1. and moving:
            if side not in self.limited:
                self.limited[side] = self.last_tick
                self.record("slowdown", side=side)
            for n in JOINTS[side]:
                q[n] = base[n] + (q[n]-base[n])*fraction
                velocity[n] *= fraction
            return True
        self.limited.pop(side, None)
        return False

    def step_home(self, dt):
        path = self.home
        if not self.a_only():
            return self.hold("回零中止")
        if not path.ready(self.stamp, self.actual, self.ports, self.model, self.layout):
            return
        if path.started == self.stamp:
            self.transition("active", "双臂正在回零，保持右 A，松开即停发")
            self.record("home_start", boundary=path.boundary)
        q, done = path.advance(self.actual, self.stamp, dt)
        if done:
            self.record("home_done", max_deg=round(max(math.degrees(abs(self.actual[n]))
                                                        for n in ARM_JOINTS), 3))
            return self.hold("双臂已到零位，请松开右 A")
        if q is None:
            return
        check_scene(self.model, q, *self.layout)
        if self.mode == "real":
            speed = 1 if path.boundary and path.started == self.stamp else min(20, self.speed)
            batches = {}
            for s, p in self.ports.items():
                for n in JOINTS[s]:
                    lo, hi = p.travel[n]
                    if not lo <= q[n] <= hi:
                        raise ValueError(f"{n} 回零目标不在控制器行程内")
                batches[s] = p.encoder.move(s, q, speed)
            self.check_fresh_output()
            for s, frames in batches.items():
                self.ports[s].send(frames)
        else:
            self.actual.update(q)
        self.follow.command.update(q)

    def measure_grips(self):
        # Use the timestamp of the actual 0x2A8 feedback, not the oldest
        # motor timestamp or the 1 Hz diagnostic sample time.
        for s, trial in list(self.grip_trials.items()):
            f = self.feedback[s]
            if f.grip_stamp is None or f.raw_width_mm is None:
                continue
            elapsed = f.grip_stamp - trial["start"]
            if elapsed <= 0:
                continue
            width = f.raw_width_mm
            reached = width >= 98. if trial["opening"] else width <= 2.
            if not reached and elapsed < .5:
                continue
            if reached or not trial["late"]:
                ms = round(1000*elapsed, 1)
                self.record("grip_end" if reached else "grip_overdue",
                            side=s, opening=trial["opening"], from_mm=trial["width"],
                            to_mm=width, elapsed_ms=ms, under_500ms=reached and elapsed < .5)
                self.grip_result[s] = ("开" if trial["opening"] else "合") + (
                    f" {ms:.0f} ms" if reached else " 超过 500 ms 未到位")
            if reached:
                del self.grip_trials[s]
            else:
                trial["late"] = True

    def track_grips(self):
        for s in self.grips.engaged:
            pressed = self.hands[s].index_pressed
            if self.grip_edges.get(s) == pressed:
                continue
            self.grip_edges[s] = pressed
            width = self.feedback[s].raw_width_mm
            self.grip_trials.pop(s, None)
            if width is None or (width >= 98. if pressed else width <= 2.):
                continue
            edge = self.trigger_times.get(s, self.stamp)
            self.grip_trials[s] = dict(start=time.time() - (time.monotonic()-edge),
                                       width=width, opening=pressed, late=False)
            self.record("grip_start", side=s, opening=pressed, from_mm=width)

    def step(self, dt):
        if self.home is not None:
            return self.step_home(dt)
        base, q, velocity, active = self.follow.propose(self.actual, self.hands, True, dt)
        claws = {} if self.arms_only else self.grips.propose(self.hands, self.actual, q, dt)
        batches = {}
        for side in SIDES:
            for n in JOINTS[side]:
                if (not math.isfinite(q[n]) or
                        abs(q[n] - base[n]) > MAX_JOINT_SPEED * dt + 1e-8):
                    raise ValueError(f"{n} 目标偏差过大，已暂停")
            limited = self.pace(side, base, q, velocity, side in active)
            if any(abs(q[n]-self.actual[n]) > MAX_LEAD for n in JOINTS[side]):
                raise ValueError(f"{side} 目标和实测差值过大")
            if self.mode != "real":
                continue
            enc = self.ports[side].encoder
            commands = []
            if side in active:
                speed = self.speed
                outside = {}
                # Raw feedback and local IK are never clipped. Reconcile only
                # the outgoing reference with this controller's live configuration.
                for n in JOINTS[side]:
                    lo, hi = self.ports[side].travel[n]
                    if not lo <= self.actual[n] <= hi:
                        speed = 1
                        outside[n] = round(math.degrees(min(hi,max(lo,self.actual[n]))-self.actual[n]), 3)
                    projected = min(hi, max(lo, q[n]))
                    if abs(projected - self.actual[n]) > MAX_LEAD:
                        raise ValueError(f"{n} 目标和实测差值过大，已暂停")
                    if projected != q[n]:
                        q[n], velocity[n] = projected, 0.
                initial = outside and side not in self.recovering
                if initial:
                    self.recovering.add(side)
                    self.record("boundary", side=side, speed=speed, correction_deg=outside)
                elif not outside:
                    self.recovering.discard(side)
                if limited or initial:
                    # Discard unreachable hand displacement instead of chasing it later.
                    self.follow.refs[side] = self.hands[side].pose, self.model.fk(side, q)
                commands = enc.move(side, q, speed)
            if side in claws:
                commands.append(enc.grip(claws[side]))
            if commands:
                batches[side] = commands
        # Check the exact outgoing pair after any projection and before either write.
        check_scene(self.model, q, *self.layout)
        if batches:
            self.check_fresh_output()
            for side, frames in batches.items():
                self.ports[side].send(frames)
        if self.mode == "simulate":
            self.actual = q
        elif self.mode == "real" and not self.arms_only:
            self.track_grips()
        self.follow.commit(q, velocity, active, True)
        self.grips.held.update(claws)

    def preview(self, now, dt):
        if (len(self.hands) != 2 or not 0 <= now - self.stamp < FRESH
                or self.hands["right"].a):
            self.follow.reset()
            self.grips = Grips()
            return
        _, q, v, active = self.follow.propose(self.actual, self.hands, False, dt)
        check_scene(self.model, q, *self.layout)
        self.follow.commit(q, v, active, False)
        if not self.arms_only:
            self.grips.held.update(self.grips.propose(self.hands, self.display(), q, dt))

    def disable(self, now):
        self.pause("正在请求失能")
        self.disable_until = now + 1.
        self.disable_sent = None
        self.last_enable = -math.inf

    def disarming(self, now):
        # Never acknowledge D/Y from feedback received before the disable request.
        if self.disable_sent is not None and len(self.feedback) == 2 and all(
            f.stamp > self.disable_sent and not any(f.enabled)
            and not (self.ports[s].gripped and f.grip_enabled)
            for s, f in self.feedback.items()):
            self.disable_until = 0.
            self.transition("paused", "已确认双臂失能")
        elif now >= self.disable_until:
            self.disable_until = 0.
            self.transition("paused", "失能未确认，请保持支撑并按设备规程处理")
        elif now - self.last_enable >= .1:
            errors = []
            for p in self.ports.values():
                try:
                    p.disable()
                except Exception as exc:
                    errors.append(str(exc))
            self.last_enable = now
            if errors:
                self.transition("paused", "失能发送失败 " + str(errors))
            elif self.disable_sent is None:
                self.disable_sent = time.time()

    def tick(self, key="", now=None):
        now = time.monotonic() if now is None else now
        dt = now - self.last_tick if self.last_tick else .02
        self.last_tick = now
        self.period = dt
        if key == "p":
            self.pause("电脑已暂停，按 E 重新开启")
        if key == "disable" and self.mode == "real":
            self.disable(now)
        try:
            self.refresh()
            if self.disable_until:
                self.takeover.reset()
                self.ready_since = None
                self.disarming(now)
                return
            self.check_robot()
            if self.grip_trials:
                self.measure_grips()
            if self.fault:
                self.record("robot_checks_ok")
            self.fault = ""
            if not 0 < dt < .10:
                self.ready_since = None
                self.takeover.reset()
                return self.interlock("控制周期中断")
            if (self.mode == "real" and self.state in ("paused", "locked")
                    and self.needs_takeover()):
                self.takeover.observe(self.feedback, now)
            else:
                self.takeover.reset()
            if self.mode == "real" and self.state in ("paused", "locked", "holding"):
                modes = tuple((f.mode, f.teach_status, f.enabled) for f in self.feedback.values())
                if self.ready_since is None or self.ready_modes != modes or any(
                        abs(self.actual[n] - self.still_reference[n]) > math.radians(.4)
                        for n in ARM_JOINTS):
                    self.ready_modes = modes
                    self.ready_since, self.still_reference = now, self.actual.copy()
            else:
                self.ready_since = None
            if self.mode == "preview":
                return self.preview(now, dt)
            if self.state in ("active", "arming", "holding", "switching") and not 0 <= now - self.stamp < FRESH:
                return self.hold("手柄数据超时")
            if self.state == "holding":
                # Count fresh neutral packets, never wall time on the last good frame.
                if (self.neutral() and self.neutral_since is not None
                        and self.stamp - self.neutral_since >= NEUTRAL_TIME
                        and (self.mode == "simulate" or self.ready_since is not None
                             and now - self.ready_since >= NEUTRAL_TIME)):
                    self.hold_reference = {}
                    self.clear_targets()
                    self.transition("active", "跟随已就绪，请重新握持或按扳机")
                return
            if key == "e":
                self.activate(now)
            if self.state == "switching":
                self.confirm_switch(now)
            elif self.state == "arming":
                self.arm(now)
            elif self.state == "active" and self.last_step_frame != self.frames:
                # Never keep integrating a held trigger or arm target from a frozen XR frame.
                self.last_step_frame = self.frames
                self.step(min(.025, dt))
        except Exception as exc:
            self.ready_since = None
            self.takeover.reset()
            reason = f"{type(exc).__name__} {exc}"
            if self.fault != reason:
                self.record("fault", error=reason)
            self.fault = reason
            self.interlock(self.fault)
            if self.disable_until:
                self.disarming(now)
        finally:
            if self.journal and now - self.last_sample >= 1.:
                self.last_sample = now
                self.record("sample", error=self.fault)
