"""Synthetic Linux joystick bytes only; never opens hardware."""
import struct
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from amr_gamepad_teleop.joystick import InputError, Joystick, decode


def event(stamp=1000, value=0, kind=2, index=0):
    return struct.pack('<IhBB', stamp, value, kind, index)


def test_decode_live_and_initial():
    decoded = decode(event(value=-32767) + event(kind=0x81), 1.05)
    assert decoded[0] == (2, 0, -32767, True, 1.)
    assert decoded[1][3] is False


def test_jetson_jiffies_epoch_offset_keeps_live_event_fresh():
    reader = fake_reader()
    initialize(reader, stamp=3214740, now=3514.74)
    update = poll(reader, event(stamp=3214760, value=-123), now=3514.79)[0]
    assert update[2]
    assert update[3] == pytest.approx(3514.760)
    with pytest.raises(InputError):
        poll(reader, event(stamp=3214000), now=3514.79)


def test_jiffies_quantization_tolerates_only_small_future_offset():
    assert decode(event(stamp=1004), 1.0)[0][4] == 1.0
    with pytest.raises(InputError):
        decode(event(stamp=1020), 1.0)


def test_timestamp_wrap():
    decoded = decode(event(stamp=0xfffffff0), (2**32 + 34)/1000)
    assert decoded[0][4] == pytest.approx((2**32 - 16)/1000)


@pytest.mark.parametrize('data', [
    b'partial', event() * 257, event(kind=3), event(index=8),
    event(kind=1, index=11), event(kind=1, value=2),
    event(stamp=100), event(stamp=2000),
])
def test_bad_stale_future_or_backlogged_events_fail_closed(data):
    with pytest.raises(InputError):
        decode(data, 1.05)


def fake_reader():
    reader = Joystick.__new__(Joystick)
    reader.fd = 9
    reader.axes, reader.buttons = [0.] * 8, [0] * 11
    reader.initialized = set()
    reader.clock_offset_ms = None
    reader.path = SimpleNamespace(stat=lambda: SimpleNamespace(st_rdev=13))
    return reader


def poll(reader, data, now=1.05):
    with patch('amr_gamepad_teleop.joystick.os.read', return_value=data), \
         patch('amr_gamepad_teleop.joystick.os.fstat', return_value=SimpleNamespace(st_rdev=13)):
        return reader.poll(now)


def initialize(reader, stamp=1000, now=1.):
    data = b''.join(event(stamp=stamp, kind=0x81, index=i) for i in range(11))
    data += b''.join(event(stamp=stamp, kind=0x82, index=i) for i in range(8))
    return poll(reader, data, now=now)


def test_initialization_never_proves_live_handset():
    reader = fake_reader()
    assert all(not update[2] for update in initialize(reader))
    assert len(reader.initialized) == 19
    assert poll(reader, event(value=-32768))[0][0][0] == -1.
    assert poll(reader, event(value=1, kind=1, index=4))[0][2]


def test_offset_anchored_only_from_fresh_initialization_not_live_events():
    reader = fake_reader()
    with pytest.raises(InputError, match='clock anchor'):
        poll(reader, event(), now=301.)
    initialize(reader)
    offset = reader.clock_offset_ms
    poll(reader, event(stamp=1010, value=-123), now=1.05)
    assert reader.clock_offset_ms == offset


def test_unused_axes_cannot_refresh_motion_deadman():
    reader = fake_reader()
    initialize(reader)
    assert not poll(reader, event(index=3, value=123))[0][2]


def test_kernel_reinitialization_or_overflow_is_terminal():
    reader = fake_reader()
    initialize(reader)
    with pytest.raises(InputError, match='reinitialized'):
        poll(reader, event(kind=0x82))


def test_disconnect_and_device_change_fail_closed():
    reader = fake_reader()
    with pytest.raises(InputError, match='disconnected'):
        poll(reader, b'')
    reader.path = SimpleNamespace(stat=lambda: SimpleNamespace(st_rdev=14))
    with pytest.raises(InputError, match='changed'):
        poll(reader, event())
