"""Offline safety regression tests using the existing canonical kinematics."""
import math

import pytest

from amr_gamepad_teleop.canonical import load_kinematics
from amr_gamepad_teleop.policy import A, B, LB, ControllerPolicy


def sample(policy, now, x=0., y=0., lb=0, a=0, b=0, live=True):
    axes = [0.] * 8
    axes[0], axes[1] = x, y
    buttons = [0] * 11
    buttons[A], buttons[B], buttons[LB] = a, b, lb
    policy.update(axes, buttons, now, live=live)


def ready():
    policy = ControllerPolicy(load_kinematics())
    sample(policy, 1., live=False)
    assert policy.stage == 'LOCKED'
    sample(policy, 1.001)
    assert policy.stage == 'READY'
    policy.bridge_status('IDLE: session owned', 1.002)
    return policy


def armed():
    policy = ready()
    sample(policy, 1.01, lb=1)
    sample(policy, 1.02, lb=1, a=1)
    assert policy.step(1.02).arm is False
    policy.bridge_status('DISARMED: Explicit arm=false', 1.03)
    assert policy.step(1.08).arm is None
    assert policy.step(1.13).arm is True
    policy.bridge_status('ARMING: remain at zero', 1.14)
    sample(policy, 1.15, lb=1)
    assert policy.step(1.16).linear == 0
    policy.bridge_status('ARMED_IDLE: send a NEW nonzero Twist', 1.20)
    assert policy.stage == 'ARMED'
    assert policy.step(1.20).linear == 0
    return policy


def moving(x=0., y=-1.):
    policy = armed()
    sample(policy, 1.21, x=x, y=y, lb=1)
    output = policy.step(1.21)
    assert not output.stop
    assert output.linear != 0 or output.angular != 0
    return policy


def test_startup_held_controls_cannot_arm():
    policy = ControllerPolicy(load_kinematics())
    sample(policy, 1., y=-1., lb=1, a=1, live=False)
    policy.bridge_status('IDLE: session owned', 1.01)
    sample(policy, 1.02, y=-1., lb=1, a=1)
    assert policy.stage == 'LOCKED'
    assert policy.step(1.03).arm is None
    assert policy.step(1.03).linear == 0


def test_arm_requires_idle_bridge_neutral_lb_and_new_a_edge():
    policy = ready()
    policy.bridge_ready = False
    sample(policy, 1.01, lb=1, a=1)
    assert policy.stage == 'LOCKED'
    for kwargs in ({'a': 1}, {'lb': 1, 'a': 1, 'y': -1.}):
        policy = ready()
        sample(policy, 1.02, **kwargs)
        assert policy.stage == 'LOCKED'


def test_explicit_false_true_and_new_motion_after_ack():
    policy = armed()
    sample(policy, 1.21, y=-1., lb=1)
    output = policy.step(1.21)
    assert output.linear == pytest.approx(.1)
    assert output.angular == 0
    assert output.arm is None


def test_motion_before_ack_stops():
    policy = ready()
    sample(policy, 1.01, lb=1, a=1)
    policy.step(1.01)
    policy.step(1.12)
    sample(policy, 1.13, y=-1., lb=1)
    assert policy.step(1.13).stop
    assert policy.stage == 'LOCKED'


def test_held_a_blocks_motion():
    policy = armed()
    sample(policy, 1.21, y=-1., lb=1, a=1)
    assert policy.step(1.21).linear == 0


@pytest.mark.parametrize('x,expected', [(-1., .3), (1., -.3)])
def test_turn_signs_and_limits(x, expected):
    policy = moving(x=x, y=0.)
    assert policy.step(1.22).angular == pytest.approx(expected)


def test_forward_arc_uses_canonical_wheel_bounds():
    policy = moving(x=-1., y=-1.)
    output = policy.step(1.22)
    wheel = policy.kinematics.convert_twist((output.linear, 0, 0, 0, 0, output.angular))
    assert 0 <= wheel.left <= 3 and 0 <= wheel.right <= 3


@pytest.mark.parametrize('x,y', [(0., 1.), (1., -.16)])
def test_reverse_and_infeasible_arc_rejected(x, y):
    policy = armed()
    sample(policy, 1.21, x=x, y=y, lb=1)
    assert policy.step(1.21).stop
    assert policy.stage == 'LOCKED'


@pytest.mark.parametrize('action', ['lb', 'b', 'center'])
def test_stop_controls_disarm_and_require_new_handshake(action):
    policy = moving()
    sample(policy, 1.23, y=0. if action == 'center' else -1.,
           lb=0 if action == 'lb' else 1, b=1 if action == 'b' else 0)
    assert policy.step(1.23).stop
    sample(policy, 1.24, y=-.9, lb=1, a=1)
    assert policy.stage == 'LOCKED'
    assert policy.step(1.24).linear == 0


def test_physical_event_staleness_no_cached_hold_replay():
    policy = moving()
    assert policy.step(1.45).linear > 0
    assert policy.step(1.47).stop
    sample(policy, 1.48, y=-.8, lb=1)
    assert policy.stage == 'LOCKED'
    assert policy.step(1.48).linear == 0


def test_expire_before_fresh_input_prevents_resume_after_process_pause():
    policy = moving()
    policy.expire(2.)
    sample(policy, 2., y=-.9, lb=1)
    assert policy.step(2.).stop
    assert policy.stage == 'LOCKED'


def test_release_and_repress_in_one_poll_cannot_resume():
    policy = moving()
    sample(policy, 1.22, y=-1., lb=0)
    sample(policy, 1.23, y=-1., lb=1)
    assert policy.step(1.23).stop
    assert policy.stage == 'LOCKED'


@pytest.mark.parametrize('first,second', [((0., -1.), (1., 0.)), ((1., 0.), (-1., 0.))])
def test_mode_or_turn_direction_change_stops(first, second):
    policy = moving(*first)
    sample(policy, 1.23, x=second[0], y=second[1], lb=1)
    assert policy.step(1.23).stop


@pytest.mark.parametrize('status', ['DISARMED: stale', 'ARM REJECTED: fault',
                                   'BLOCKED: session', 'WAITING: startup', 'IDLE: restarted'])
def test_bridge_loss_rejection_reset_never_rearms(status):
    policy = moving()
    policy.bridge_status(status, 1.23)
    assert policy.step(1.23).stop
    assert policy.stage == 'LOCKED'


def test_deadlines():
    policy = ready()
    sample(policy, 1.01, lb=1, a=1)
    policy.step(1.01)
    policy.step(1.12)
    assert policy.step(2.7).stop
    policy = armed()
    assert policy.step(5.21).stop


@pytest.mark.parametrize('bad', [math.nan, math.inf, -math.inf, 1.1])
def test_nonfinite_or_out_of_range_input_stops(bad):
    policy = moving()
    sample(policy, 1.23, x=bad, y=-1., lb=1)
    assert policy.step(1.23).stop


def test_bad_lengths_and_button_values_stop():
    policy = moving()
    policy.update((0.,), (0,), 1.23)
    assert policy.step(1.23).stop
    policy = moving()
    policy.update((0.,) * 8, (2,) * 11, 1.23)
    assert policy.step(1.23).stop


def test_deadzone_and_no_automatic_arm():
    policy = ready()
    for t in (1.1, 1.2, 1.3):
        sample(policy, t, x=.1, y=-.1, lb=1)
        output = policy.step(t)
        assert output.linear == output.angular == 0
        assert output.arm is None
