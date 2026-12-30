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


def write_two_system_tlog(path):
    '''a vehicle that is armed half way through and has two batteries, a ground
    station that is never armed, and a radio with a system ID of its own'''
    from pymavlink import mavutil
    mavlink = mavutil.mavlink
    vehicle = mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
    gcs = mavlink.MAVLink(None, srcSystem=255, srcComponent=190)
    radio = mavlink.MAVLink(None, srcSystem=ord('3'), srcComponent=ord('D'))

    def heartbeat(mav_type, base_mode):
        return mavlink.MAVLink_heartbeat_message(mav_type, 3, base_mode, 0, 4, 3)

    def battery(instance, remaining):
        return mavlink.MAVLink_battery_status_message(
            instance, 0, 0, 0, [0]*10, 0, 0, 0, remaining)

    with open(path, 'wb') as f:
        for i in range(10):
            usec = (1700000000 + i) * 1000000
            for (mav, m) in (
                    (vehicle, heartbeat(2, 128 if i >= 5 else 0)),
                    (gcs, heartbeat(6, 0)),
                    (vehicle, battery(0, 90 - i*10)),
                    (vehicle, battery(1, 10)),
                    (radio, mavlink.MAVLink_radio_status_message(200 + i, 0, 0, 0, 0, 0, 0)),
                    (vehicle, mavlink.MAVLink_vfr_hud_message(0, 0, 0, 0, 100 + i, 0))):
                f.write(struct.pack('>Q', usec) + m.pack(mav))


def write_dataflash(path):
    '''a DataFlash log where the second battery shows up half way through'''
    def msg(msg_type, fmt, *values):
        return struct.pack('<BBB' + fmt, 0xA3, 0x95, msg_type, *values)

    def fmt(msg_type, name, types, length, columns):
        return msg(128, 'BB4s16s64s', msg_type, length, name, types, columns)

    with open(path, 'wb') as f:
        f.write(fmt(128, b'FMT', b'BBnNZ', 89, b'Type,Length,Name,Format,Columns'))
        f.write(fmt(129, b'FMTU', b'QBNN', 44, b'TimeUS,FmtType,UnitIds,MultIds'))
        f.write(fmt(130, b'BAT', b'QBf', 16, b'TimeUS,Instance,Volt'))
        f.write(fmt(131, b'ALT', b'Qf', 15, b'TimeUS,Alt'))
        f.write(msg(129, 'QB16s16s', 1, 130, b's#v', b'F--'))
        for i in range(10):
            usec = (i + 1) * 1000000
            f.write(msg(130, 'QBf', usec, 0, 5))
            if i >= 5:
                f.write(msg(130, 'QBf', usec, 1, 12))
            f.write(msg(131, 'Qf', usec, 100 + i))


def graph(tmp_path, fields, condition, write_log=write_tlog, name='test.tlog'):
    '''returns the values graphed for each field'''
    from pymavlink import mavutil
    from MAVProxy.modules.lib import grapher
    path = str(tmp_path / name)
    write_log(path)
    mlog = mavutil.mavlink_connection(path)
    try:
        mg = grapher.MavGraph()
        mg.add_mav(mlog)
        for f in fields:
            mg.add_field(f)
        mg.set_condition(condition)
        mg.process([], [])
        return mg.y
    finally:
        mlog.close()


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


@pytest.mark.parametrize('field, condition, expected', [
    # the ground station's heartbeat must not hide the armed vehicle
    ('VFR_HUD.alt', 'HEARTBEAT.base_mode&128', list(range(105, 110))),
    ('VFR_HUD.alt', 'BATTERY_STATUS[0].battery_remaining>50', list(range(100, 104))),
    ('VFR_HUD.alt', 'BATTERY_STATUS[1].battery_remaining>50', []),
    # a message the graphed system does not send still comes from the others
    ('VFR_HUD.alt', 'RADIO_STATUS.rssi>=205', list(range(105, 110))),
    ('RADIO_STATUS.rssi', 'VFR_HUD.alt>=105', list(range(206, 210))),
])
def test_condition_with_more_than_one_system(tmp_path, field, condition, expected):
    assert graph(tmp_path, [field], condition, write_two_system_tlog) == [expected]


def test_condition_on_dataflash_instance(tmp_path):
    '''BAT[1] must not match before it is in the log'''
    assert graph(tmp_path, ['ALT.Alt'], 'BAT[1].Volt>10', write_dataflash, 'test.bin') == [list(range(105, 110))]
