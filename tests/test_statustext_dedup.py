'''Tests for de-duplication of statustexts printed to the console.'''

import os
from types import SimpleNamespace
from unittest import mock

import pytest

# the first import of mavutil chooses the dialect for the whole test run
os.environ.setdefault("MAVLINK20", "1")

from pymavlink import mavutil  # noqa: E402

from MAVProxy.modules import mavproxy_link  # noqa: E402


class FakeStatus:
    def __init__(self):
        self.last_apm_msg = None
        self.last_apm_msg_time = 0
        self.statustexts_by_sysidcompid = {'1.1': {}}


def printed(interval, events):
    '''return the texts printed for events, a list of (time, text)'''
    link = mavproxy_link.LinkModule.__new__(mavproxy_link.LinkModule)
    link.mpstate = SimpleNamespace(
        console=mock.Mock(),
        settings=SimpleNamespace(statustext_dedup_interval=interval),
        status=FakeStatus())
    for (now, text) in events:
        pending = SimpleNamespace(
            severity=mavutil.mavlink.MAV_SEVERITY_INFO,
            accumulated_statustext=lambda text=text: text)
        link.status.statustexts_by_sysidcompid['1.1'][0] = pending
        with mock.patch.object(mavproxy_link.time, 'time', return_value=now):
            link.emit_accumulated_statustext('1.1', 0, pending)
        # suppressed or not, the pending text must be consumed
        assert link.status.statustexts_by_sysidcompid['1.1'] == {}
    return [c.args[0] for c in link.mpstate.console.writeln.call_args_list]


@pytest.mark.parametrize('interval, times, count', [
    (2, [100, 101, 102], 1),
    (2, [100, 101, 102.1], 2),
    (10, [100, 105, 109], 1),
    (0.5, [100, 100.4, 100.6], 2),
    (0, [100, 100, 100], 3),
])
def test_repeats(interval, times, count):
    assert printed(interval, [(t, 'A') for t in times]) == ['AP: A'] * count


def test_different_text_is_not_suppressed():
    events = [(100, 'A'), (100, 'B'), (100, 'A')]
    assert printed(2, events) == ['AP: A', 'AP: B', 'AP: A']
