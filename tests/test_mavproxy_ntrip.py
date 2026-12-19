'''tests for the ntrip module's GPS_RTCM_DATA fragmenting'''

import time
from unittest import mock

import pytest

from MAVProxy.modules import mavproxy_ntrip


def reassemble(sent):
    '''rebuild messages from GPS_RTCM_DATA (flags, len, data) tuples the way
    ArduPilot's AP_GPS::handle_gps_rtcm_fragment does: a fragmented message is
    complete when a fragment shorter than 180 bytes arrives, or when all 4
    fragments have arrived'''
    messages = []
    fragments = {}
    sequence = None
    for flags, length, data in sent:
        if not flags & 1:
            messages.append(bytes(data[:length]))
            continue
        fragment = (flags >> 1) & 3
        if sequence != (flags >> 3) & 0x1f or fragment in fragments:
            fragments = {}
        sequence = (flags >> 3) & 0x1f
        fragments[fragment] = bytes(data[:length])
        if length < 180 or len(fragments) == 4:
            if len(fragments) == fragment + 1:
                messages.append(b''.join(fragments[i] for i in range(fragment + 1)))
            fragments = {}
    return messages


def make_module(packets):
    '''an ntrip module with a connected client that returns the given packets'''
    module = mavproxy_ntrip.NtripModule(mock.MagicMock())
    client = mock.MagicMock()
    client.read.side_effect = list(packets)
    client.get_ID.return_value = 1077
    client.dt_last_gga_sent = time.time()
    module.ntrip = client
    module.last_rate = time.time()
    return module


def sent_by(module):
    send = module.master.mav.gps_rtcm_data_send
    return [call.args for call in send.call_args_list]


@pytest.mark.parametrize('length', [25, 180, 181, 359, 360, 361, 540, 541, 719, 720])
def test_every_length_reassembles(length):
    '''each RTCM message ArduPilot can take arrives whole, including those of
    exactly 360 and 540 bytes'''
    packet = bytes(range(256)) * 3
    packet = packet[:length]
    module = make_module([packet])
    module.idle_task()
    assert reassemble(sent_by(module)) == [packet]


def test_exact_multiple_ends_with_empty_fragment():
    module = make_module([bytes(540)])
    module.idle_task()
    sent = sent_by(module)
    assert [length for _, length, _ in sent] == [180, 180, 180, 0]
    assert [(flags >> 1) & 3 for flags, _, _ in sent] == [0, 1, 2, 3]


def test_consecutive_messages_use_new_sequence_numbers():
    '''a 540-byte message followed by another arrives as two messages'''
    first, second = bytes([1]) * 540, bytes([2]) * 300
    module = make_module([first, second])
    module.idle_task()
    module.idle_task()
    assert reassemble(sent_by(module)) == [first, second]


def test_sendmul_repeats_the_empty_fragment():
    module = make_module([bytes(360)])
    module.ntrip_settings.sendmul = 2
    module.idle_task()
    assert [length for _, length, _ in sent_by(module)] == [180, 180, 180, 180, 0, 0]
