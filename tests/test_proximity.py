"""OBSTACLE_DISTANCE elements set to UINT16_MAX are not drawn on the map"""
import unittest

from MAVProxy.modules.mavproxy_proximity import proximity
from MAVProxy.modules.mavproxy_map.mp_slipmap_util import SlipClearLayer
from pymavlink.dialects.v20 import ardupilotmega as mavlink2


class FakeMap:
    '''keeps the objects the module draws, by key'''
    def __init__(self):
        self.objects = {}

    def add_object(self, obj):
        if isinstance(obj, SlipClearLayer):
            self.objects = {key: o for key, o in self.objects.items() if o.layer != obj.layer}
            return
        self.objects[obj.key] = obj

    def remove_object(self, key):
        self.objects.pop(key, None)


def obstacle_distance(distances, max_distance=1000, increment=5, angle_offset=-25.0):
    msg = mavlink2.MAVLink_obstacle_distance_message(
        0, 0, distances, increment, 20, max_distance, 0.0, angle_offset, 0)
    msg._header.srcSystem = 1
    msg._header.srcComponent = 197
    return msg


class ProximityObstacleDistanceTests(unittest.TestCase):
    def setUp(self):
        self.module = proximity.__new__(proximity)
        self.map = FakeMap()
        self.module.foreach_map = lambda closure: closure(self.map)
        self.module.heading_for_vehicle = {'Vehicle1': 0.0}
        self.module.lat_lon_for_vehicle = {1: (-35.36, 149.16)}

    def sector_arcs(self):
        return {key: obj for key, obj in self.map.objects.items() if '-POS' in key}

    def test_unused_elements_are_not_drawn(self):
        # 10 measured sectors at 3 m, the other 62 elements are unknown/not used
        msg = obstacle_distance([300] * 10 + [65535] * 62)
        self.module.mavlink_packet_obstacle_distance('Vehicle1', msg)
        arcs = self.sector_arcs()
        self.assertEqual(len(arcs), 10)
        for arc in arcs.values():
            self.assertEqual(arc.radius, 3.0)

    def test_no_obstacle_elements_are_not_drawn(self):
        # max_distance + 1 means no obstacle in that sector
        msg = obstacle_distance([300] * 10 + [1001] * 62)
        self.module.mavlink_packet_obstacle_distance('Vehicle1', msg)
        self.assertEqual(len(self.sector_arcs()), 10)

    def test_sector_becoming_unused_is_removed(self):
        self.module.mavlink_packet_obstacle_distance(
            'Vehicle1', obstacle_distance([300] * 72))
        self.assertEqual(len(self.sector_arcs()), 72)
        self.module.mavlink_packet_obstacle_distance(
            'Vehicle1', obstacle_distance([300] * 10 + [65535] * 62))
        self.assertEqual(len(self.sector_arcs()), 10)

    def test_max_range_arc_covers_the_measured_sectors(self):
        msg = obstacle_distance([300] * 10 + [65535] * 62)
        self.module.mavlink_packet_obstacle_distance('Vehicle1', msg)
        outline = self.map.objects['Obstacle Distance for 1.197 type=0-range']
        self.assertEqual(outline.radius, 10.0)
        self.assertEqual((outline.start_angle, outline.end_angle), (-25.0, 25.0))


if __name__ == '__main__':
    unittest.main()
