'''conversions in mp_util'''

import types

from MAVProxy.modules.lib import mp_util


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


def test_link_for_system_prefers_the_selected_link():
    selected = types.SimpleNamespace(sysid_state={1: None})
    newest = types.SimpleNamespace(sysid_state={1: None, 2: None})

    def master(target_sysid=-1):
        return selected if target_sysid == -1 else newest

    mpstate = types.SimpleNamespace(master=master)
    # heard on the selected link, even if a newer heartbeat (perhaps
    # from a companion computer) came on another
    assert mp_util.link_for_system(mpstate, 1) is selected
    # not heard on the selected link
    assert mp_util.link_for_system(mpstate, 2) is newest
