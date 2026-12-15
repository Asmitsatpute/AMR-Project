"""Fail-closed controller policy. No ROS, serial or hardware access."""
import math
from dataclasses import dataclass

AXIS_CODES = (0, 1, 2, 3, 4, 5, 16, 17)
BUTTON_CODES = (304, 305, 307, 308, 310, 311, 314, 315, 316, 317, 318)
DEADZONE = 0.15
INPUT_TIMEOUT = 0.25
A, B, LB = 0, 1, 4


@dataclass(frozen=True)
class Output:
    linear: float = 0.0
    angular: float = 0.0
    arm: object = None
    stop: bool = False


class ControllerPolicy:
    def __init__(self, kinematics):
        self.kinematics = kinematics
        self.axes = (0.0,) * 8
        self.buttons = (0,) * 11
        self.stage = 'LOCKED'
        self.reason = 'Move and center the stick; release A, B and LB first'
        self.physical_at = None
        self.arm_false_at = None
        self.wait_at = None
        self.armed_at = None
        self.previous_motion = None
        self.stop_pending = False
        self.bridge_ready = False

    def neutral(self):
        return abs(self.axes[0]) <= DEADZONE and abs(self.axes[1]) <= DEADZONE

    def lock(self, reason):
        self.stage = 'LOCKED'
        self.reason = reason
        self.previous_motion = None
        self.arm_false_at = self.wait_at = self.armed_at = None
        self.stop_pending = True

    def expire(self, now):
        # Evaluate before accepting new events after a process scheduling gap.
        if self.previous_motion is not None and (
                self.physical_at is None or now - self.physical_at >= INPUT_TIMEOUT):
            self.lock('Physical input stale; release all controls and rearm')
        if self.stage == 'WAIT_ARM' and now - self.wait_at >= 1.5:
            self.lock('Bridge arming acknowledgement timeout')
        if self.stage == 'ARMED' and self.previous_motion is None and now - self.armed_at >= 4.0:
            self.lock('Local armed-idle deadline; explicit new arm required')

    def update(self, axes, buttons, now, live=True):
        if (len(axes) != 8 or len(buttons) != 11
                or not all(math.isfinite(x) and -1 <= x <= 1 for x in axes)
                or not all(x in (0, 1) for x in buttons)):
            self.lock('Invalid controller sample')
            return
        old_buttons = self.buttons
        self.axes, self.buttons = tuple(axes), tuple(buttons)
        # JS_EVENT_INIT is cached kernel state, not proof of a live handset.
        if not live:
            return
        self.physical_at = now
        if self.stage == 'LOCKED':
            if self.neutral() and not any(self.buttons[i] for i in (A, B, LB)):
                self.stage = 'READY'
                self.reason = 'Hold LB, then tap A at neutral to request arm'
            return
        if self.buttons[B]:
            self.lock('B STOP')
            return
        if self.stage == 'READY':
            if self.buttons[A] and not old_buttons[A]:
                if self.buttons[LB] and self.neutral() and self.bridge_ready:
                    self.stage = 'ARM_LOW'
                    self.reason = 'Explicit arm=false, then arm=true; stay neutral'
                    self.arm_false_at = None
                else:
                    self.lock('Arm rejected: need LB, neutral stick and idle bridge')
            return
        if self.stage in ('ARM_LOW', 'WAIT_ARM', 'ARMED'):
            if not self.buttons[LB]:
                self.lock('LB released')
            elif self.stage in ('ARM_LOW', 'WAIT_ARM') and not self.neutral():
                self.lock('Stick moved before ARMED_IDLE')
            elif self.stage == 'ARMED' and self.previous_motion is not None and self.neutral():
                self.lock('Stick centered; explicit new arm required')

    def bridge_status(self, text, now):
        self.bridge_ready = text.startswith(('IDLE:', 'DISARMED:'))
        if self.stage == 'ARM_LOW' and text.startswith('DISARMED: Explicit arm=false'):
            return
        if self.stage == 'WAIT_ARM' and text.startswith('ARMED_IDLE:'):
            self.stage = 'ARMED'
            self.armed_at = now
            self.reason = 'Release A; new stick input required, LB held'
            return
        if self.stage in ('ARM_LOW', 'WAIT_ARM', 'ARMED') and text.startswith(
                ('DISARMED:', 'ARM REJECTED:', 'BLOCKED:', 'WAITING:', 'IDLE:')):
            self.lock('Bridge stopped/rejected or restarted: ' + text)

    @staticmethod
    def _axis(value):
        if abs(value) <= DEADZONE:
            return 0.0
        return math.copysign((abs(value) - DEADZONE) / (1 - DEADZONE), value)

    def step(self, now):
        self.expire(now)
        if self.stop_pending:
            self.stop_pending = False
            return Output(stop=True)
        if self.stage == 'ARM_LOW':
            if self.arm_false_at is None:
                self.arm_false_at = now
                return Output(arm=False)
            if now - self.arm_false_at >= 0.1:
                self.stage = 'WAIT_ARM'
                self.wait_at = now
                return Output(arm=True)
        if self.stage != 'ARMED':
            return Output()
        if (self.buttons[A] or self.physical_at is None
                or self.physical_at <= self.armed_at):
            return Output()
        if self.neutral():
            return Output()
        if now - self.physical_at >= INPUT_TIMEOUT:
            self.lock('Physical input stale before motion')
            return self.step(now)
        linear = -self._axis(self.axes[1]) * 0.1
        angular = -self._axis(self.axes[0]) * 0.3
        try:
            requested = self.kinematics.convert_twist((linear, 0., 0., 0., 0., angular))
            if not self.kinematics.compatible(self.previous_motion, requested):
                raise ValueError('Mode/direction change requires stop, settle and rearm')
        except ValueError as exc:
            self.lock(str(exc))
            return self.step(now)
        self.previous_motion = requested
        self.reason = 'Active only while physical events remain fresh and LB is held'
        return Output(linear=linear, angular=angular)
