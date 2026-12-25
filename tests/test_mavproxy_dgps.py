'''tests for the DGPS module's GPS_RTCM_DATA fragmenting'''

import pytest

from MAVProxy.modules import mavproxy_DGPS


class FakeMav:
    def __init__(self):
        self.sent = []

    def gps_rtcm_data_send(self, flags, length, data):
        self.sent.append((flags, length, bytes(data)))


class FakeMaster:
    def __init__(self):
        self.mav = FakeMav()


class FakeMPState:
    def __init__(self):
        self._master = FakeMaster()

    def master(self):
        return self._master


def make_module():
    # skip __init__, which opens a UDP port
    module = object.__new__(mavproxy_DGPS.DGPSModule)
    module.mpstate = FakeMPState()
    module.inject_seq_nr = 0
    return module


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
            messages.append(data[:length])
            continue
        fragment = (flags >> 1) & 3
        if sequence != (flags >> 3) & 0x1f or fragment in fragments:
            fragments = {}
        sequence = (flags >> 3) & 0x1f
        fragments[fragment] = data[:length]
        if length < 180 or len(fragments) == 4:
            if len(fragments) == fragment + 1:
                messages.append(b''.join(fragments[i] for i in range(fragment + 1)))
            fragments = {}
    return messages


@pytest.mark.parametrize("length", [25, 179, 180, 181, 359, 360, 361, 539, 540, 541, 600, 720])
def test_message_reaches_the_autopilot(length):
    module = make_module()
    data = bytes((i * 7 + length) % 256 for i in range(length))
    module.send_rtcm_msg(data)
    assert reassemble(module.master.mav.sent) == [data]
    assert module.inject_seq_nr == 1


@pytest.mark.parametrize("length, packets", [(360, 3), (540, 4)])
def test_exact_multiple_ends_with_an_empty_fragment(length, packets):
    module = make_module()
    module.inject_seq_nr = 5
    module.send_rtcm_msg(bytes(length))
    sent = module.master.mav.sent
    assert len(sent) == packets
    flags, frag_len, data = sent[-1]
    assert frag_len == 0
    assert data == bytes(180)
    assert flags == 1 | ((packets - 1) << 1) | (5 << 3)
