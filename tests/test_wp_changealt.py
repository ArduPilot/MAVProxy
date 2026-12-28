"""wp changealt and changeframe ask the vehicle for exactly the changed items."""
from types import SimpleNamespace
import unittest
from unittest import mock

from pymavlink import mavutil

from MAVProxy.modules import mavproxy_wp


class WPChangeRangeTests(unittest.TestCase):
    def setUp(self):
        self.master = mock.Mock()
        self.wp = mavproxy_wp.WPModule.__new__(mavproxy_wp.WPModule)
        self.wp.mpstate = SimpleNamespace(
            settings=SimpleNamespace(target_system=1, target_component=1),
            master=lambda: self.master)
        self.wp.wploader_by_sysid = {}
        for seq, alt in enumerate((0.0, 20.0, 30.0, 40.0)):
            self.wp.wploader.add(mavutil.mavlink.MAVLink_mission_item_int_message(
                1, 1, seq, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                0, 0, 0, 0, 0, 0,
                int(-35.36 * 1e7), int((149.16 + seq * 0.001) * 1e7), alt))
        self.wp.wploader.last_change = 1

    def sent_range(self):
        self.master.mav.mission_write_partial_list_send.assert_called_once()
        args = self.master.mav.mission_write_partial_list_send.call_args[0]
        return args[2], args[3]

    def test_changealt_last_waypoint_stays_in_the_mission(self):
        self.wp.cmd_changealt(['3', '55'])
        self.assertEqual(self.wp.wploader.wp(3).z, 55.0)
        # MISSION_WRITE_PARTIAL_LIST end_index is inclusive, so a 4 item
        # mission must not be asked for item 4
        self.assertEqual(self.sent_range(), (3, 3))

    def test_changealt_range(self):
        self.wp.cmd_changealt(['1', '55', '2'])
        self.assertEqual([self.wp.wploader.wp(i).z for i in range(4)],
                         [0.0, 55.0, 55.0, 40.0])
        self.assertEqual(self.sent_range(), (1, 2))

    def test_changeframe(self):
        self.wp.cmd_changeframe(['2', str(mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT)])
        self.assertEqual(self.sent_range(), (2, 2))


if __name__ == '__main__':
    unittest.main()
