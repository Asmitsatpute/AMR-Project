#!/usr/bin/env python3
"""Read-only joydev handset-loss observation; no ROS or robot serial access."""
import json
import os
from pathlib import Path
import select
import struct
import time

root = Path.home() / 'AMR/results/setup'
stamp = time.strftime('%Y%m%d-%H%M%S')
events = root / ('gamepad-radio-loss-events-' + stamp + '.jsonl')
summary = root / 'gamepad-radio-loss-current.json'
path = Path('/dev/input/by-id/usb-D_Redgear_3E529650-joystick')
fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
axes = [None] * 8
buttons = [None] * 11
started = time.monotonic()
last_event = None
last_report = 0.
count = 0
failure = None
held_seen = False
held_at = None
longest_held_silence = 0.
transitions = []

def report(running):
    now = time.monotonic()
    data = {'read_only': True, 'running': running, 'elapsed_s': round(now-started, 2),
            'live_events': count, 'seconds_since_live_event': None if last_event is None else round(now-last_event, 3),
            'usb_joystick_present': path.exists(), 'axes_raw': axes, 'buttons': buttons,
            'LB_forward_seen': held_seen, 'held_forward_started_s': held_at,
            'longest_held_input_silence_s': round(longest_held_silence, 3),
            'transitions': transitions, 'failure': failure, 'events_file': str(events),
            'handset_off_on_operator_confirmation_required': True}
    tmp = summary.with_suffix('.tmp')
    tmp.write_text(json.dumps(data, indent=2)+'\n'); tmp.replace(summary)

try:
    with events.open('w') as log:
        while time.monotonic()-started < 600:
            if select.select([fd], [], [], .1)[0]:
                raw = os.read(fd, 8*256)
                if not raw or len(raw)%8: raise RuntimeError('Device EOF/partial event')
                for offset in range(0, len(raw), 8):
                    kernel_ms,value,kind,index = struct.unpack_from('<IhBB', raw, offset)
                    initial = bool(kind & 0x80); kind &= 0x7f
                    now = time.monotonic()
                    if kind == 2 and index < 8: axes[index] = value
                    elif kind == 1 and index < 11: buttons[index] = value
                    else: raise RuntimeError('Unexpected joystick layout')
                    if not initial:
                        last_event = now; count += 1
                        if (kind == 1 and index in (0,1,4,6,7,8)) or (kind == 2 and index == 1):
                            transitions.append({'elapsed_s':round(now-started,3),'kind':kind,'index':index,'value':value})
                            if len(transitions)>500:transitions.pop(0)
                    log.write(json.dumps({'elapsed_s':now-started,'kernel_ms':kernel_ms,
                                          'kind':kind,'index':index,'value':value,'initial':initial})+'\n')
                log.flush()
            now = time.monotonic()
            held = buttons[4] == 1 and axes[1] is not None and axes[1] < -16000
            if held and last_event is not None:
                held_seen = True
                if held_at is None: held_at = round(now-started,3)
                longest_held_silence = max(longest_held_silence, now-last_event)
            if now-last_report >= .5:
                report(True);last_report=now
except Exception as exc:
    failure = str(exc)
finally:
    os.close(fd); report(False)
