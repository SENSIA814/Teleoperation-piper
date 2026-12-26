"""Adapted from Teleoperation-openarm/phase5_pico/openarm_vr/follow.py."""
import math
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation
from kinematics import Pose, SIDES, JOINTS, FINGERS

NAMES = JOINTS['left'] + JOINTS['right'] + tuple(FINGERS.values())
MAX_JOINT_SPEED = .70  # rad/s
MAX_JOINT_ACCEL = 2.0  # rad/s²
MAX_IK_DELTA = .24


@dataclass
class Hand:
    pose: Pose
    grip: bool
    trigger: float
    a: bool | None = None
    b: bool | None = None
    index_pressed: bool = False


def controllers(data, yaw):
    """TeleopXR has already converted the poses to ROS forward, left, up."""
    hands = {}
    for device in data['devices']:
        side = device.get('handedness')
        if device.get('role') != 'controller' or side not in SIDES:
            continue
        buttons = (device.get('gamepad') or {}).get('buttons', [])
        p = device.get('gripPose')
        if not p or len(buttons) < 2:
            continue
        xyz = np.array([p['position'][k] for k in 'xyz'], dtype=float)
        xyzw = np.array([p['orientation'][k] for k in 'xyzw'], dtype=float)
        norm = np.linalg.norm(xyzw)
        grip, trigger = buttons[1]['pressed'], float(buttons[0]['value'])
        pressed = buttons[0].get('pressed')
        if (side in hands or xyz.shape != (3,) or xyzw.shape != (4,) or
                not np.linalg.norm(xyz) < 10. or not .5 < norm < 1.5 or
                type(grip) is not bool or type(pressed) is not bool or not 0. <= trigger <= 1.):
            raise ValueError('无效的手柄、按键或位姿')
        face = []
        for i in (4, 5):
            value = buttons[i].get('pressed') if len(buttons) > i else None
            face.append(value if type(value) is bool else None)
        # Convert the ROS axes into each PiPER base frame exactly once.
        local = Rotation.from_euler('z', -yaw[side]).as_matrix()
        pose = Pose(local @ Rotation.from_quat(xyzw / norm).as_matrix(), local @ xyz)
        hands[side] = Hand(pose, grip, trigger, *face, index_pressed=pressed)
    return hands


def relative_pose(current, reference, robot_reference, scale):
    rotation = current.rotation @ reference.rotation.T
    if scale != 1.:
        rotation = Rotation.from_rotvec(scale * Rotation.from_matrix(rotation).as_rotvec()).as_matrix()
    return Pose(rotation @ robot_reference.rotation,
                   robot_reference.translation + scale * (current.translation - reference.translation))


def filter_step(q, old_v, target, dt, max_speed=MAX_JOINT_SPEED):
    """Slew rate and braking profile for the reference trajectory."""
    error = target - q
    braking = math.sqrt(2 * MAX_JOINT_ACCEL * abs(error))
    desired = math.copysign(min(max_speed, abs(error) / .08, braking), error)
    dv = MAX_JOINT_ACCEL * dt
    v = max(old_v - dv, min(old_v + dv, desired))
    step = v * dt
    if error * step >= 0 and abs(step) > abs(error):
        step, v = error, 0.
    return q + step, v


class Follower:
    """Commit only after the candidate has passed both arms' checks."""
    def __init__(self, model, scale):
        if not 0. < scale <= 1.:
            raise ValueError('映射倍率范围为 (0, 1]')
        self.model, self.scale = model, scale
        self.command = {}  # Only arms that have actually received a command.
        self.reset()

    def reset(self):
        self.refs = {}
        self.moving = set()
        self.velocity = {}
        self.preview = {}
        self.previous_hands = {}

    def observe(self, hands):
        changed = False
        for side in SIDES:
            old, new = self.previous_hands.get(side), hands.get(side)
            if not new or not new.grip:
                self.release(side)
            elif old and old.grip:
                distance = np.linalg.norm(new.pose.translation - old.pose.translation)
                angle = Rotation.from_matrix(new.pose.rotation @ old.pose.rotation.T).magnitude()
                if distance > .12 or angle > math.pi / 3:
                    raise ValueError('手柄位姿跳变，请松开握持键再接管')
            if bool(old and old.grip) != bool(new and new.grip):
                changed = True
        old, new = self.previous_hands.get('right'), hands.get('right')
        if old and new and old.b is False and new.b is True and new.a is not True:
            self.scale = .5 if self.scale == 1. else 1.
            # Re-anchor both hands to the last accepted targets, even mid-grip.
            self.refs.clear()
            self.moving.clear()
            self.velocity.clear()
            changed = True
        self.previous_hands = hands
        return changed

    def release(self, side):
        self.refs.pop(side, None)
        self.moving.discard(side)
        for name in JOINTS[side]:
            self.velocity.pop(name, None)
            self.preview.pop(name, None)

    def propose(self, actual, hands, live, dt):
        base = {**actual, **(self.command if live else self.preview)}
        candidate, velocity = dict(base), {}
        active = []
        for side, hand in hands.items():
            if not hand.grip:
                continue
            if side not in self.refs:
                self.refs[side] = (hand.pose, self.model.fk(side, base))
            if side not in self.moving:
                # Don't command a resting arm just because the user clutched.
                anchor = self.refs[side][0]
                if (np.linalg.norm(hand.pose.translation - anchor.translation) < .003 and
                        Rotation.from_matrix(hand.pose.rotation @ anchor.rotation.T).magnitude()
                        < math.radians(1.)):
                    continue
                self.moving.add(side)
            goal = relative_pose(hand.pose, *self.refs[side], self.scale)
            if self.scale != 1.:
                # Scale each small rotation. A log from the original clutch would
                # choose the opposite direction as the wrist crosses 180 degrees.
                self.refs[side] = (hand.pose, goal)
            solved = self.model.solve(side, goal, base)
            delta = max(abs(solved[n] - base[n]) for n in JOINTS[side])
            fraction = min(1., MAX_IK_DELTA / max(delta, 1e-9))
            for n in JOINTS[side]:
                if not math.isfinite(solved[n]):
                    raise ValueError('逆解输出无效')
                target = base[n] + fraction * (solved[n] - base[n])
                if live:
                    candidate[n], velocity[n] = filter_step(
                        base[n], self.velocity.get(n, 0.), target, dt)
                else:
                    candidate[n] = target
            active.append(side)
        return base, candidate, velocity, active

    def commit(self, candidate, velocity, active, live):
        for side in active:
            for name in JOINTS[side]:
                if live:
                    self.command[name] = candidate[name]
                    self.velocity[name] = velocity[name]
                else:
                    self.preview[name] = candidate[name]
