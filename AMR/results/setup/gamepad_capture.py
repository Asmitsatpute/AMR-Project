#!/usr/bin/env python3
"""Read-only, finite raw joystick mapping capture. No ROS or robot access."""
import json
import os
from pathlib import Path
import select
import struct
import time

root = Path.home() / 'AMR/results/setup'
stamp = time.strftime('%Y%m%d-%H%M%S')
events_path = root / ('gamepad-full-events-' + stamp + '.jsonl')
summary_path = root / 'gamepad-full-current-summary.json'
fd = os.open('/dev/input/by-id/usb-D_Redgear_3E529650-joystick', os.O_RDONLY | os.O_NONBLOCK)
axis_values = [set() for _ in range(8)]
button_values = [set() for _ in range(11)]
axis_names = ['left_x', 'left_y', 'left_trigger', 'right_x', 'right_y', 'right_trigger', 'dpad_x', 'dpad_y']
button_names = ['A', 'B', 'X', 'Y', 'LB', 'RB', 'Back', 'Start', 'Home', 'left_stick_click', 'right_stick_click']
# Preserve already observed ranges/button edges across operator retry windows.
prior = json.loads(summary_path.read_text()) if summary_path.exists() else {}
if prior.get('read_only'):
    axis_values = [set(v or []) for v in prior.get('axis_ranges_raw', [None] * 8)]
    button_values = [set(v) for v in prior.get('button_values', [[] for _ in range(11)])]
started = time.monotonic()
count = prior.get('live_events', 0)
last_report = 0.
error = None
complete = False


def report(running):
    global complete
    missing_axes = [axis_names[i] for i, v in enumerate(axis_values)
                    if not v or min(v) > -30000 or max(v) < 30000]
    missing_buttons = [button_names[i] for i, v in enumerate(button_values) if not {0, 1} <= v]
    complete = not missing_axes and not missing_buttons
    data = {
        'read_only': True, 'running': running, 'complete': complete,
        'elapsed_s': round(time.monotonic() - started, 1), 'live_events': count,
        'axis_ranges_raw': [[min(v), max(v)] if v else None for v in axis_values],
        'button_values': [sorted(v) for v in button_values],
        'missing_full_range_axes': missing_axes, 'missing_press_release_buttons': missing_buttons,
        'events_file': str(events_path),
        'previous_events_files': list(dict.fromkeys(prior.get('previous_events_files', [])
                                    + ([prior['events_file']] if prior.get('events_file') else []))),
        'error': error,
    }
    temporary = summary_path.with_suffix('.tmp')
    temporary.write_text(json.dumps(data, indent=2) + '\n')
    temporary.replace(summary_path)
    print(json.dumps(data), flush=True)


try:
    with events_path.open('w') as log:
        report(True)
        while time.monotonic() - started < 600 and not complete:
            if select.select([fd], [], [], .25)[0]:
                data = os.read(fd, 8 * 256)
                if not data or len(data) % 8:
                    raise RuntimeError('Joystick disconnected or partial event')
                for offset in range(0, len(data), 8):
                    kernel_ms, value, kind, index = struct.unpack_from('<IhBB', data, offset)
                    initial = bool(kind & 0x80)
                    kind &= ~0x80
                    if kind == 2 and index < 8:
                        if not initial:
                            axis_values[index].add(value)
                    elif kind == 1 and index < 11:
                        if not initial:
                            button_values[index].add(value)
                    else:
                        raise RuntimeError('Controller layout changed')
                    if not initial:
                        count += 1
                    log.write(json.dumps({'received_monotonic': time.monotonic(),
                                          'kernel_ms': kernel_ms, 'kind': kind,
                                          'index': index, 'value': value,
                                          'initial': initial}) + '\n')
                log.flush()
            now = time.monotonic()
            if now - last_report >= 2:
                report(True)
                last_report = now
except Exception as exc:
    error = str(exc)
finally:
    os.close(fd)
    report(False)
