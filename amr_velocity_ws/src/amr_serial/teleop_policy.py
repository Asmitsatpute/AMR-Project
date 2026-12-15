"""Pure teleop validation/kinematics. No ROS, serial or hardware access."""
import math
from dataclasses import dataclass

TRACK = .325
RADIUS = .05
MAX_WHEEL = 3.0


@dataclass(frozen=True)
class WheelCommand:
    mode: int  # Firmware WHEELS:0 signed DRIVE,1 equal/opposite TURN.
    left: float
    right: float

    @property
    def zero(self):
        return self.left == 0 and self.right == 0


def convert_twist(values):
    """Twist fields: linear xyz, angular xyz. Clamp body bounds, commonly scale wheels."""
    if len(values) != 6 or not all(math.isfinite(v) for v in values):
        raise ValueError('Twist must contain six finite values')
    v, lateral, vertical, roll, pitch, omega = values
    if any(abs(x) > 1e-9 for x in (lateral, vertical, roll, pitch)):
        raise ValueError('Only linear.x and angular.z are supported')
    if v < 0 and omega != 0:
        raise ValueError('Reverse supports straight motion only')
    v = max(-.15, min(v, .15))
    omega = max(-.45, min(.45, omega))
    if abs(v) < 1e-9:
        v = 0.0
    if abs(omega) < 1e-9:
        omega = 0.0
    # A turn tighter than half the track would reverse the inner wheel.
    # Use the UNO's dedicated spin mode rather than rejecting the command.
    if 0 < v < abs(omega)*TRACK/2:
        v = 0.0
    left = (v-omega*TRACK/2)/RADIUS
    right = (v+omega*TRACK/2)/RADIUS
    scale = max(1.0, abs(left)/MAX_WHEEL, abs(right)/MAX_WHEEL)
    return WheelCommand(1 if v == 0 and omega != 0 else 0, left/scale, right/scale)


def compatible(previous, requested):
    if previous is None or requested.zero:
        return True
    return (previous.mode == requested.mode and previous.left*requested.left >= 0
            and previous.right*requested.right >= 0)
