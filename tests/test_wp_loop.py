"""Repeating wp loop must not append or upload a duplicate jump."""
from types import SimpleNamespace
from unittest import mock

import pytest
from pymavlink import mavutil

from MAVProxy.modules import mavproxy_oldwp, mavproxy_wp


@pytest.mark.parametrize("module", [mavproxy_wp, mavproxy_oldwp])
@pytest.mark.parametrize("takeoff", [False, True])
def test_repeat_loop(module, takeoff):
    master = mock.Mock()
    wp = module.WPModule.__new__(module.WPModule)
    wp.mpstate = SimpleNamespace(
        settings=SimpleNamespace(target_system=1, target_component=1),
        master=lambda: master)
    wp.wploader_by_sysid = {}
    mav = mavutil.mavlink
    for seq in range(4):
        command = mav.MAV_CMD_NAV_TAKEOFF if takeoff and seq == 1 else mav.MAV_CMD_NAV_WAYPOINT
        wp.wploader.add(mav.MAVLink_mission_item_int_message(
            1, 1, seq, mav.MAV_FRAME_GLOBAL_RELATIVE_ALT, command,
            0, 1, 0, 0, 0, 0, 0, 0, 20))

    def loop():
        if module is mavproxy_wp:
            wp.cmd_loop([])
        else:
            wp.wp_loop()

    loop()
    loop()
    assert wp.wploader.count() == 5
    jump = wp.wploader.wp(4)
    assert jump.command == mav.MAV_CMD_DO_JUMP
    assert jump.param1 == (2 if takeoff else 1)
    assert jump.param2 == -1
    master.waypoint_count_send.assert_called_once_with(5)

    # A finite jump still allows the user to close the mission.
    jump.param2 = 2
    master.reset_mock()
    loop()
    assert wp.wploader.count() == 6
    assert wp.wploader.wp(5).param2 == -1
    master.waypoint_count_send.assert_called_once_with(6)
