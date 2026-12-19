"""The ROS-free constants must match the .msg definitions the UI decodes."""

import os
import re

from auv_c2 import monitor

MSG_DIR = os.path.join(os.path.dirname(__file__), '..', '..', 'auv_interfaces', 'msg')


def constants(name):
    path = os.path.join(MSG_DIR, name)
    out = {}
    with open(path, encoding='utf-8') as f:
        for line in f:
            match = re.match(r'\s*uint8\s+([A-Z_]+)\s*=\s*(\d+)', line)
            if match:
                out[match.group(1)] = int(match.group(2))
    return out


def test_event_types_match():
    consts = constants('MissionEvent.msg')
    assert consts
    for key, value in consts.items():
        assert getattr(monitor, key) == value, key


def test_states_match():
    consts = constants('MissionStatus.msg')
    assert consts
    for key, value in consts.items():
        assert getattr(monitor, key) == value, key
