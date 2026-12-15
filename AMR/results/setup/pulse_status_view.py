#!/usr/bin/env python3
"""Display existing test status only. No ROS, serial or command publishers."""
import json
from pathlib import Path
import time

p = Path.home() / 'AMR/results/setup/forward-pulse-current-status.json'
print('READ-ONLY STATUS WINDOW — THIS PROGRAM CANNOT CONTROL THE ROBOT.', flush=True)
print('Keep all wheels raised, the chassis secured and the power disconnect ready.', flush=True)
print('Disconnect motor power immediately if a wheel keeps spinning unexpectedly.', flush=True)
previous = None
while True:
    try:
        d = json.loads(p.read_text())
    except (OSError, ValueError):
        time.sleep(.1)
        continue
    mapper = d.get('mapper', {})
    key = (d.get('phase'), mapper.get('state'), mapper.get('reason'),
           tuple(d.get('failures', [])), d.get('passed_command_and_stop_check'))
    if key != previous:
        print('\n' + time.strftime('%H:%M:%S') + ' — ' + str(d.get('phase'))
              + ' / ' + str(mapper.get('state')), flush=True)
        if d.get('failures'):
            print('TEST FAULT: ' + '; '.join(d['failures']), flush=True)
            print('Release every control. Disconnect motor power.', flush=True)
        elif d.get('phase') == 'STOPPING' or 'passed_command_and_stop_check' in d:
            print('The test is stopping or finished. Release every control.', flush=True)
            print('No second pulse is permitted. Follow the chat instructions.', flush=True)
        elif mapper.get('state') == 'ARMED':
            print('ARMED: Release A, keep LB held and push the LEFT stick STRAIGHT FORWARD NOW, once.', flush=True)
            print('The guard ends the command request after 0.2 seconds. Then release LB and center the stick.', flush=True)
        elif mapper.get('state') == 'READY':
            print('READY: Keep both sticks centered. Hold LB and tap/release A.', flush=True)
            print('Watch this window for ARMED; do not wait for another chat message.', flush=True)
        elif mapper.get('state') in ('ARM_LOW', 'WAIT_ARM'):
            print('ARMING: Keep LB held and both sticks centered. Wait for ARMED.', flush=True)
        else:
            print('DISARMED: Release LB, A and B. Tap/release B to establish READY.', flush=True)
            print('Reason: ' + mapper.get('reason', ''), flush=True)
        previous = key
    if 'passed_command_and_stop_check' in d:
        print('\nFinal command/stop check: ' + str(d['passed_command_and_stop_check']), flush=True)
        print('Please return to the chat. Press Enter to close this read-only window.', flush=True)
        try:
            input()
        except EOFError:
            pass
        break
    time.sleep(.05)
