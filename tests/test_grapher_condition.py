'''graphing with a condition set'''

import struct

import pytest

pytest.importorskip("matplotlib")


def write_tlog(path):
    '''a log with altitude in one message and speed in another, where the
    speed goes over 5 half way through'''
    from pymavlink import mavutil
    mavlink = mavutil.mavlink
    mav = mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
    with open(path, 'wb') as f:
        for i in range(10):
            usec = (1700000000 + i) * 1000000
            for m in (
                    mavlink.MAVLink_gps_raw_int_message(
                        usec, 3, 0, 0, 0, 0, 0, 1000 if i >= 5 else 100, 0, 10),
                    mavlink.MAVLink_vfr_hud_message(0, 0, 0, 0, 100 + i, 0)):
                f.write(struct.pack('>Q', usec) + m.pack(mav))


def graph(tmp_path, fields, condition):
    '''returns the values graphed for each field'''
    from pymavlink import mavutil
    from MAVProxy.modules.lib import grapher
    path = str(tmp_path / 'test.tlog')
    write_tlog(path)
    mg = grapher.MavGraph()
    mg.add_mav(mavutil.mavlink_connection(path))
    for f in fields:
        mg.add_field(f)
    mg.set_condition(condition)
    mg.process([], [])
    return mg.y


def test_no_condition(tmp_path):
    assert graph(tmp_path, ['VFR_HUD.alt'], None) == [list(range(100, 110))]


def test_condition_on_graphed_message(tmp_path):
    assert graph(tmp_path, ['VFR_HUD.alt'], 'VFR_HUD.alt>=105') == [list(range(105, 110))]


def test_condition_on_message_not_graphed(tmp_path):
    '''the message in the condition was never read, so nothing matched'''
    assert graph(tmp_path, ['VFR_HUD.alt'], 'GPS_RAW_INT.vel>500') == [list(range(105, 110))]


def test_condition_message_is_not_graphed(tmp_path):
    '''reading the condition's message must not add points of its own'''
    y = graph(tmp_path, ['VFR_HUD.alt', 'VFR_HUD.airspeed'], 'GPS_RAW_INT.vel>500')
    assert [len(v) for v in y] == [5, 5]
