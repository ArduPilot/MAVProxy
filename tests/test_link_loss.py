"""Link loss follows the autopilot's sequence rather than routed components."""

import math
from types import SimpleNamespace

import pytest

from MAVProxy.mavproxy import MPStatus
from MAVProxy.modules.lib.link_loss import LinkLoss
from MAVProxy.modules.mavproxy_link import LinkModule


def packet(seq, component=1, system=1, kind='HEARTBEAT', target=0):
    return SimpleNamespace(get_srcSystem=lambda: system, get_srcComponent=lambda: component,
                           get_type=lambda: kind, get_seq=lambda: seq,
                           get_msgId=lambda: -1 if kind == 'BAD_DATA' else 0,
                           target_system=target, target_component=target)


def test_mixed_camera_link():
    loss = LinkLoss()
    for msg in [packet(200, 100), packet(18, 154), packet(217),
                packet(90, 230, 255), packet(202, 100), packet(2, 154),
                packet(218, 154, kind='GIMBAL_DEVICE_ATTITUDE_STATUS'),
                packet(219), packet(220, 154, kind='GIMBAL_DEVICE_ATTITUDE_STATUS', target=1),
                packet(220, kind='BAD_DATA'), packet(221)]:
        loss.update(msg)
    # The FC rebroadcast fills slot 218. The direct camera report does not fill 220.
    assert (loss.received, loss.lost, loss.percent()) == (4, 1, 20)


def test_independent_gimbal_cannot_advance_fc_sequence():
    loss = LinkLoss()
    loss.update(packet(82, 154, kind='GIMBAL_DEVICE_ATTITUDE_STATUS'))
    assert math.isnan(loss.percent())
    loss.update(packet(20))
    loss.update(packet(250, 154, kind='GIMBAL_DEVICE_ATTITUDE_STATUS'))
    loss.update(packet(21))
    assert (loss.received, loss.lost) == (2, 0)


@pytest.mark.parametrize('start', [52, 242, 255])
def test_reorder_duplicates_and_wrap(start):
    loss = LinkLoss()
    for n in [0, *range(2, 15)]:
        loss.update(packet((start + n) % 256))
    assert (loss.received, loss.lost) == (14, 1)
    for n in [1, 1, 14, 8, 9, 15]:
        loss.update(packet((start + n) % 256))
    assert (loss.received, loss.lost) == (16, 0)


def test_old_gap_survives_sequence_wrap():
    loss = LinkLoss()
    for n in [0, *range(2, 259)]:
        loss.update(packet(n % 256))
    assert (loss.received, loss.lost) == (258, 1)


def test_multiple_systems_and_reconnect():
    loss = LinkLoss()
    for system, seq in [(1, 233), (2, 77), (2, 80), (1, 234)]:
        loss.update(packet(seq, system=system))
    loss.restart()
    loss.update(packet(0))
    assert (loss.received, loss.lost) == (5, 2)


def test_link_display_and_reset(capsys):
    module = LinkModule.__new__(LinkModule)
    master = SimpleNamespace(linknum=0, highest_msec={}, linkerror=False, fc_loss=LinkLoss(),
                             mav_count=123, mav_loss=345)
    counter = MPStatus.ByteCounter()
    counter.update(9000)
    status = SimpleNamespace(highest_msec={}, counters={'MasterIn': [123]}, bytecounters={'MasterIn': [counter]})
    module.mpstate = SimpleNamespace(mav_master=[master], status=status,
                                     settings=SimpleNamespace(target_system=1, target_component=1))
    for seq in [1, 2, 4]:
        master.fc_loss.update(packet(seq))
    module.show_link()
    assert 'FC 3 packets, 1 lost, 25.000% loss' in capsys.readouterr().out
    module.reset_link_stats()
    module.show_link()
    assert 'FC n/a' in capsys.readouterr().out
    master.fc_loss.update(packet(50))
    assert (master.fc_loss.received, master.fc_loss.lost) == (1, 0)
