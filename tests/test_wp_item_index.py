"""wp commands reject a waypoint number one past the last waypoint."""
from types import SimpleNamespace
import unittest
from unittest import mock

from pymavlink import mavutil

from MAVProxy.modules import mavproxy_rally, mavproxy_wp


class WPItemIndexTests(unittest.TestCase):
    def setUp(self):
        self.master = mock.Mock()
        self.wp = mavproxy_wp.WPModule.__new__(mavproxy_wp.WPModule)
        self.wp.mpstate = SimpleNamespace(
            settings=SimpleNamespace(target_system=1, target_component=1),
            master=lambda: self.master)
        self.wp.wploader_by_sysid = {}
        self.wp.send_all_waypoints = mock.Mock()
        # home (0) and waypoints 1 to 3
        for seq in range(4):
            self.wp.wploader.add(mavutil.mavlink.MAVLink_mission_item_int_message(
                1, 1, seq, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                0, 0, 0, 0, 0, 0,
                int(-35.36 * 1e7), int((149.16 + seq * 0.001) * 1e7), 20.0))
        self.wp.wploader.last_change = 1

    def test_valid_numbers(self):
        self.assertTrue(self.wp.good_item_num_to_manipulate(1))
        self.assertTrue(self.wp.good_item_num_to_manipulate(3))
        self.assertFalse(self.wp.good_item_num_to_manipulate(0))
        self.assertFalse(self.wp.good_item_num_to_manipulate(4))

    def test_remove_past_the_end(self):
        self.wp.cmd_remove(['4'])
        self.assertEqual(self.wp.wploader.count(), 4)
        self.wp.send_all_waypoints.assert_not_called()

    def test_param_past_the_end(self):
        self.wp.cmd_param(['4', '1'])

    def test_changealt_past_the_end(self):
        self.wp.cmd_changealt(['4', '50'])
        self.master.mav.mission_write_partial_list_send.assert_not_called()

    def test_moverelhome_past_the_end(self):
        self.wp.get_WP0 = mock.Mock(return_value=self.wp.wploader.wp(0))
        self.wp.cmd_moverelhome(['4', '100', '0'])
        self.master.mav.mission_write_partial_list_send.assert_not_called()
        # the last waypoint can still be moved
        self.wp.cmd_moverelhome(['3', '100', '0'])
        self.master.mav.mission_write_partial_list_send.assert_called_once()

    def test_rally_last_point_still_valid(self):
        rally = mavproxy_rally.RallyModule.__new__(mavproxy_rally.RallyModule)
        rally.mpstate = self.wp.mpstate
        rally.wploader_by_sysid = {}
        for seq in range(2):
            rally.wploader.add(mavutil.mavlink.MAVLink_mission_item_int_message(
                1, 1, seq, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                mavutil.mavlink.MAV_CMD_NAV_RALLY_POINT,
                0, 0, 0, 0, 0, 0, 0, 0, 20.0))
        # rally points are numbered from 1
        self.assertTrue(rally.good_item_num_to_manipulate(2))
        self.assertFalse(rally.good_item_num_to_manipulate(3))


if __name__ == '__main__':
    unittest.main()
