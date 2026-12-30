'''rally circles on the map follow the vehicle's loiter radius'''

from types import SimpleNamespace
from unittest import mock

import pytest

pytest.importorskip("cv2")
pytest.importorskip("wx")

from MAVProxy.modules.mavproxy_map import MapModule  # noqa: E402
from MAVProxy.modules.mavproxy_map import mp_slipmap  # noqa: E402


@pytest.fixture
def rally_map():
    point = SimpleNamespace(lat=-353632620, lng=1491652370)
    rally = SimpleNamespace(last_change=lambda: 1, rally_count=lambda: 1,
                            rally_point=lambda i: point)
    wp = SimpleNamespace(wploader=SimpleNamespace(count=lambda: 0))
    params = {'WP_LOITER_RAD': 60.0}
    m = MapModule.__new__(MapModule)
    m.mpstate = SimpleNamespace(
        module={'rally': rally, 'wp': wp}.get,
        functions=SimpleNamespace(get_mav_param=params.get))
    m.map = mock.Mock()
    m.map.icon.return_value = SimpleNamespace(shape=(32, 32, 3))
    m.map_settings = SimpleNamespace(rallycircle=True, showdirection=False)
    m.rally_change_time = 0
    m.rally_loiter_rad = None

    def circles():
        '''returns the signed radius of each circle drawn by one check'''
        m.map.add_object.reset_mock()
        m.check_redisplay_rallypoints()
        return [c.args[0].radius * (-1 if c.args[0].reverse else 1) for c in m.map.add_object.call_args_list
                if isinstance(c.args[0], mp_slipmap.SlipCircle)]

    return SimpleNamespace(circles=circles, params=params)


def test_circles_are_redrawn_when_the_radius_changes(rally_map):
    assert rally_map.circles() == [60.0]
    assert rally_map.circles() == []
    rally_map.params['WP_LOITER_RAD'] = -45.0
    assert rally_map.circles() == [-45.0]
    assert rally_map.circles() == []


def test_no_circles_without_a_radius(rally_map):
    '''a component which does not have the parameter can be selected'''
    assert rally_map.circles() == [60.0]
    del rally_map.params['WP_LOITER_RAD']
    assert rally_map.circles() == []
