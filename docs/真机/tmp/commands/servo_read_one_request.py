#!/usr/bin/env python3
"""Pure single-servo request/response validation for staged diagnostic v4.

No ROS/SDK/serial imports. Requests must use exactly one position OR offset flag;
all remaining GetBusServoCmd flags must be zero. Never substitutes target cache.
"""
from bounded_servo_readonly import POSITION, OFFSET

FIELDS = ('get_id', 'get_position', 'get_offset', 'get_voltage',
          'get_temperature', 'get_position_limit', 'get_voltage_limit',
          'get_max_temperature_limit', 'get_torque_state')


def validate_one_request(commands):
    if len(commands) != 1:
        raise ValueError('exactly one servo command required; batch/broadcast prohibited')
    cmd = commands[0]
    sid = cmd.id
    if type(sid) is not int or not 1 <= sid <= 6:
        raise ValueError('unicast ID1..6 only')
    flags = {name: getattr(cmd, name) for name in FIELDS}
    if any(type(v) is not int or v not in (0, 1) for v in flags.values()):
        raise ValueError('flags must be integer 0 or 1')
    if any(flags[n] != 0 for n in FIELDS if n not in ('get_position', 'get_offset')):
        raise ValueError('only position/offset reads allowed')
    if flags['get_position'] + flags['get_offset'] != 1:
        raise ValueError('select position OR offset, not both/neither')
    return sid, POSITION if flags['get_position'] else OFFSET


def valid_read_result(result, servo_id, command):
    """Do not allow a mismatched, empty or cached response into typed ROS field."""
    value = result.value
    low, high = (0, 1000) if command == POSITION else (-125, 125)
    return (command in (POSITION, OFFSET) and result.servo_id == servo_id
            and result.command == command and result.status == 'matching_reply_received'
            and result.wire_id_command_matched is True and result.target_cache_used is False
            and type(value) is int and low <= value <= high)
