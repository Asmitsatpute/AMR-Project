"""Versioned telemetry parsing. No ROS imports or hardware access."""
import math

FEEDBACK = ('time_ms token session sequence state mode fault left_ticks right_ticks '
            'left_rad_s right_rad_s left_target right_target left_pwm right_pwm '
            'yaw_deg rate_rad_s heading_fresh command_age_ms').split()
IMU = ('time_ms sample_ms sequence valid who_am_i ax ay az gx gy gz temperature errors').split()
STATUS = ('time_ms token state fault calibrated healthy session rejected '
          'max_service_ms max_sample_ms reset_bits first_fault detail previous_state '
          'fault_ms fault_session fault_sequence watchdog_ms fault_left_target fault_right_target '
          'fault_left_ticks fault_right_ticks fault_left_speed fault_right_speed '
          'fault_left_pwm fault_right_pwm command_age_ms sensor_age_ms sample_interval_ms '
          'ax ay az gx gy gz').split()
STATES = ['BOOT', 'SELF_TEST', 'UNCALIBRATED', 'CALIBRATING', 'DISARMED', 'ARMED_IDLE', 'ACTIVE', 'FAULT']
FAULTS = ['NONE', 'COMMAND_TIMEOUT', 'AGENT_LOST', 'INVALID_COMMAND', 'SESSION_MISMATCH',
          'OWNER_CONFLICT', 'INVALID_CONFIG', 'ENCODER_MISSING', 'ENCODER_DIRECTION',
          'ENCODER_JUMP', 'OVERSPEED', 'TRACKING_ERROR', 'IMU_NOT_FOUND', 'IMU_ID',
          'IMU_READ', 'IMU_STALE', 'IMU_TIMING', 'IMU_MOUNT', 'CALIBRATION',
          'CONTROL_DEADLINE', 'ACTION_DEADLINE', 'WATCHDOG_INIT', 'INTERNAL',
          'WATCHDOG_RESET', 'HEADING_DIRECTION', 'HEADING_OVERSHOOT', 'TRANSPORT_TX']


def parse(text):
    fields = text.split(',')
    names = {'B1': FEEDBACK, 'I1': IMU, 'S1': STATUS}.get(fields[0])
    if names is None or len(fields) != len(names)+1:
        raise ValueError('Unknown telemetry version or field count')
    data = dict(zip(names, map(float, fields[1:])))
    # IMU invalid samples deliberately contain nan. Other records must be finite.
    if fields[0] != 'I1' and not all(math.isfinite(v) for v in data.values()):
        raise ValueError('Nonfinite feedback/status')
    for key in ('token', 'session', 'sequence', 'left_ticks', 'right_ticks'):
        if key in data:
            if not math.isfinite(data[key]) or data[key] != int(data[key]):
                raise ValueError(f'Invalid integer: {key}')
            data[key] = int(data[key])
    if 'state' in data and data['state'] not in range(len(STATES)):
        raise ValueError('Invalid state')
    if 'fault' in data and data['fault'] not in range(len(FAULTS)):
        raise ValueError('Invalid fault')
    if fields[0] == 'B1' and any(not 0 <= data[k] <= 60 for k in ('left_pwm', 'right_pwm')):
        raise ValueError('Invalid PWM')
    return fields[0], data
