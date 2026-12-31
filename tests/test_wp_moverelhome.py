"""wp moverelhome on waypoints stored as MISSION_ITEM_INT."""
from types import SimpleNamespace
import unittest
from unittest import mock

from pymavlink import mavutil

from MAVProxy.modules import mavproxy_wp


class WPMoveRelHomeTests(unittest.TestCase):
    def setUp(self):
        self.master = mock.Mock()
        # HOME_POSITION is in degrees * 1e7 and millimetres
        self.master.messages = {'HOME_POSITION': SimpleNamespace(
            latitude=int(-35.36 * 1e7), longitude=int(149.16 * 1e7), altitude=0)}
        self.wp = mavproxy_wp.WPModule.__new__(mavproxy_wp.WPModule)
        self.wp.mpstate = SimpleNamespace(
            settings=SimpleNamespace(target_system=1, target_component=1),
            master=lambda: self.master)
        self.wp.wploader_by_sysid = {}
        # home (0) and waypoints 1 to 3, as downloaded from the vehicle
        for seq in range(4):
            self.wp.wploader.add(mavutil.mavlink.MAVLink_mission_item_int_message(
                1, 1, seq, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                0, 0, 0, 0, 0, 0,
                int(-35.36 * 1e7), int((149.16 + seq * 0.001) * 1e7), 20.0))

    def test_position_is_scaled_and_can_be_sent(self):
        self.wp.cmd_moverelhome(['2', '100', '0'])
        w = self.wp.wploader.wp(2)
        self.assertIsInstance(w.x, int)
        self.assertIsInstance(w.y, int)
        # 100 m north of home
        self.assertAlmostEqual(w.x * 1e-7, -35.36 + 100 / 111195.0, places=5)
        self.assertAlmostEqual(w.y * 1e-7, 149.16, places=6)
        w.pack(mavutil.mavlink.MAVLink(None))

    def test_only_the_moved_waypoint_is_sent(self):
        self.wp.cmd_moverelhome(['3', '100', '0'])
        self.master.mav.mission_write_partial_list_send.assert_called_once_with(
            1, 1, 3, 3, mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
        self.assertIsNotNone(self.wp.upload_start)


if __name__ == '__main__':
    unittest.main()
