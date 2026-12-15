"""Call timer logic with fake input and publishers, never constructing a ROS node."""
from types import SimpleNamespace
from unittest.mock import Mock, patch

from amr_gamepad_teleop.canonical import load_kinematics
from amr_gamepad_teleop.joystick import InputError
from amr_gamepad_teleop.node import GamepadNode
from amr_gamepad_teleop.policy import ControllerPolicy


def active_policy():
    policy = ControllerPolicy(load_kinematics())
    policy.stage = 'ARMED'
    policy.armed_at = 1.
    policy.physical_at = 1.20
    policy.axes = (0., -1., 0., 0., 0., 0., 0., 0.)
    policy.buttons = (0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0)
    policy.previous_motion = policy.kinematics.convert_twist((.1, 0, 0, 0, 0, 0))
    return policy


def fake_node():
    return SimpleNamespace(
        policy=active_policy(), failed=False, reader=Mock(poll=Mock(return_value=[])),
        send=Mock(), last_report=2., enabled=True, get_logger=Mock(return_value=Mock()),
    )


def test_input_io_delay_rechecks_real_time_before_command_output():
    node = fake_node()
    with patch('amr_gamepad_teleop.node.time.monotonic', side_effect=[1.21, 2.]):
        GamepadNode.tick(node)
    output = node.send.call_args.args[0]
    assert output.stop and output.linear == output.angular == 0
    assert node.policy.stage == 'LOCKED'


def test_device_error_closes_reader_and_stops_without_reconnect():
    node = fake_node()
    node.reader.poll.side_effect = InputError('Disconnected')
    with patch('amr_gamepad_teleop.node.time.monotonic', side_effect=[1.21, 1.22]):
        GamepadNode.tick(node)
    assert node.failed
    node.reader.close.assert_called_once()
    assert node.send.call_args.args[0].stop
    with patch('amr_gamepad_teleop.node.time.monotonic', side_effect=[1.23, 1.24]):
        GamepadNode.tick(node)
    node.reader.poll.assert_called_once()
    assert node.send.call_args.args[0].linear == 0
