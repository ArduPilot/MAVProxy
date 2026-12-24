"""cmd_split preserves altitude for both MISSION_ITEM and MISSION_ITEM_INT waypoints."""
from types import SimpleNamespace
import unittest
from unittest import mock

from pymavlink import mavutil

from MAVProxy.modules import mavproxy_wp


class WPSplitTests(unittest.TestCase):
    def setUp(self):
        self.wp = mavproxy_wp.WPModule.__new__(mavproxy_wp.WPModule)
        self.wp.mpstate = SimpleNamespace(
            settings=SimpleNamespace(wpalt=100, terrainalt='False',
                                     target_system=1, target_component=1))
        self.wp.wploader_by_sysid = {}
        self.wp.send_all_waypoints = mock.Mock()

    def _make_item_int(self, seq, lat_deg, lng_deg, alt_m):
        return mavutil.mavlink.MAVLink_mission_item_int_message(
            1, 1, seq, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            0, 0, 0, 0, 0, 0,
            int(lat_deg * 1e7), int(lng_deg * 1e7), alt_m)

    def _make_item(self, seq, lat_deg, lng_deg, alt_m):
        return mavutil.mavlink.MAVLink_mission_item_message(
            1, 1, seq, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            0, 0, 0, 0, 0, 0,
            lat_deg, lng_deg, alt_m)

    def test_split_mission_item_int_preserves_altitude(self):
        self.wp.wploader.add(self._make_item_int(0, -35.0, 149.0, 600.0))
        self.wp.wploader.add(self._make_item_int(1, -35.01, 149.01, 100.0))
        self.wp.wploader.add(self._make_item_int(2, -35.03, 149.03, 100.0))

        self.wp.cmd_split(['2'])

        self.assertEqual(self.wp.wploader.count(), 4)
        mid = self.wp.wploader.wp(2)
        self.assertAlmostEqual(mid.x, -35.02, places=6)
        self.assertAlmostEqual(mid.y, 149.02, places=6)
        self.assertAlmostEqual(mid.z, 100.0, places=5)
        self.wp.send_all_waypoints.assert_called_once()

    def test_split_mission_item_preserves_altitude(self):
        self.wp.wploader.add(self._make_item(0, -35.0, 149.0, 600.0))
        self.wp.wploader.add(self._make_item(1, -35.01, 149.01, 100.0))
        self.wp.wploader.add(self._make_item(2, -35.03, 149.03, 100.0))

        self.wp.cmd_split(['2'])

        self.assertEqual(self.wp.wploader.count(), 4)
        mid = self.wp.wploader.wp(2)
        self.assertAlmostEqual(mid.x, -35.02, places=6)
        self.assertAlmostEqual(mid.y, 149.02, places=6)
        self.assertAlmostEqual(mid.z, 100.0, places=5)
        self.wp.send_all_waypoints.assert_called_once()

    def test_split_mixed_item_types_averages_altitude(self):
        self.wp.wploader.add(self._make_item_int(0, -35.0, 149.0, 600.0))
        self.wp.wploader.add(self._make_item(1, -35.01, 149.01, 100.0))
        self.wp.wploader.add(self._make_item_int(2, -35.03, 149.03, 200.0))

        self.wp.cmd_split(['2'])

        self.assertEqual(self.wp.wploader.count(), 4)
        mid = self.wp.wploader.wp(2)
        self.assertAlmostEqual(mid.z, 150.0, places=5)
        self.wp.send_all_waypoints.assert_called_once()


if __name__ == '__main__':
    unittest.main()
