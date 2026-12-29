'''conversions in mp_util'''

from MAVProxy.modules.lib import mp_util


def test_position_before_first_fix():
    assert str(mp_util.mp_position()) == (
        "N/A satellites age=N/A lat=N/A lon=N/A alt=N/A spd=N/A course=N/A")


def test_position_partial_and_complete(monkeypatch):
    monkeypatch.setattr(mp_util.time, 'time', lambda: 101.5)
    position = mp_util.mp_position()
    position.timestamp = 100
    position.num_sats = 8
    position.latitude = 0
    position.longitude = -35.25
    position.altitude = 10.5
    prefix = "8 satellites age=1.5s lat=0.000000000 lon=-35.250000000 alt=10.500 m"
    assert str(position) == prefix + " spd=N/A course=N/A"

    position.ground_speed = 0
    position.ground_course = 90
    assert str(position) == prefix + " spd=0.00 m/s course=90.00 deg"


def test_degrees_to_dms():
    assert mp_util.degrees_to_dms(-35.363262) == u'-35\u00b021\'47.74"'
    assert mp_util.degrees_to_dms(149.165238) == u'149\u00b009\'54.86"'
    assert mp_util.degrees_to_dms(10.25) == u'10\u00b015\'00.00"'
    assert mp_util.degrees_to_dms(0) == u'0\u00b000\'00.00"'


def test_degrees_to_dms_above_minus_one():
    # west of Greenwich and just south of the equator
    assert mp_util.degrees_to_dms(-0.1278) == u'-0\u00b007\'40.08"'
    assert mp_util.degrees_to_dms(-0.5) == u'-0\u00b030\'00.00"'


def test_degrees_to_dms_rounds_seconds_into_minutes():
    assert mp_util.degrees_to_dms(-33.9) == u'-33\u00b054\'00.00"'
    assert mp_util.degrees_to_dms(1.9999999) == u'2\u00b000\'00.00"'
    assert mp_util.degrees_to_dms(-0.999999) == u'-1\u00b000\'00.00"'


def test_wrap_360_stays_below_360():
    assert mp_util.wrap_360(-360) == 0
    assert mp_util.wrap_360(-720) == 0
    assert mp_util.wrap_360(-1e-14) == 0
    assert mp_util.wrap_360(-90) == 270
    assert mp_util.wrap_360(450) == 90
    assert mp_util.wrap_180(-360) == 0
