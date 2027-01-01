import os
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

os.environ.setdefault("MAVLINK20", "1")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from MAVProxy.modules import mavproxy_adsb
from MAVProxy.modules.lib import mp_settings
from MAVProxy.modules.mavproxy_adsb import ADSBModule

# our vehicle, 100 m AMSL
OWN_LAT = int(-35.363261e7)
OWN_LON = int(149.165230e7)


class FakeMap:
    def __init__(self):
        self.objects = {}
        self.positions = {}

    def icon(self, name):
        return name

    def add_object(self, obj):
        self.objects[obj.key] = obj

    def set_position(self, key, latlon, **kwargs):
        self.positions[key] = (latlon, kwargs)

    def remove_object(self, key):
        self.objects.pop(key, None)


@pytest.fixture
def module_and_map():
    module = ADSBModule.__new__(ADSBModule)
    module.threat_vehicles = {}
    module.active_threat_ids = []
    module.ADSB_settings = mp_settings.MPSettings([
        ("timeout", int, 5),
        ("threat_radius", int, 200),
        ("threat_radius_clear_multiplier", int, 2),
        ("show_callsign", bool, True),
        ("traffic_warning", bool, False),
        ("alt_color1", str, "blue"),
        ("alt_color2", str, "red"),
    ])
    fake_map = FakeMap()
    module.module_matching = lambda pattern: [SimpleNamespace(map=fake_map)]
    module.get_time = lambda: 0.0
    module.last_traffic = 0.0
    module.say = lambda text: None
    module.height_string = lambda height: "%dm" % height
    gpi = SimpleNamespace(lat=OWN_LAT, lon=OWN_LON, alt=100000)
    link = SimpleNamespace(messages={"GLOBAL_POSITION_INT": gpi})
    module.mpstate = SimpleNamespace(master=lambda: link)
    return module, fake_map


def vehicle_state(icao, emitter_type, squawk=1200, callsign="TEST"):
    # about 111 m north of our vehicle, 110 m AMSL
    return dict(ICAO_address=icao, lat=OWN_LAT + 10000, lon=OWN_LON,
                altitude=110000, callsign=callsign, heading=9000,
                emitter_type=emitter_type, squawk=squawk)


@pytest.mark.parametrize("emitter_type", range(0, 20))
def test_threat_height_is_a_number(emitter_type):
    assert mavproxy_adsb.get_threat_height(emitter_type) is not None


def test_surface_vehicle_near_us_is_updated(module_and_map):
    module, fake_map = module_and_map
    icao = 0x406A3C  # a real, non-US address keeps its own emitter type
    module.add_vehicle(vehicle_state(icao, 18))  # service surface vehicle
    assert "ADSB-%d" % icao in fake_map.positions


def test_oa_database_item_uses_its_radius(module_and_map):
    module, fake_map = module_and_map
    # AP_OADatabase sends the item index as ICAO and the radius in cm as squawk
    module.add_vehicle(vehicle_state(3, 255, squawk=150, callsign="OA_DB"))
    circle = fake_map.objects["OA-3:circle"]
    assert circle.radius == pytest.approx(1.5)


def test_oa_database_item_radius_change_redraws_circle(module_and_map):
    module, fake_map = module_and_map
    module.add_vehicle(vehicle_state(3, 255, squawk=150, callsign="OA_DB"))
    module.add_vehicle(vehicle_state(3, 255, squawk=600, callsign="OA_DB"))
    assert fake_map.objects["OA-3:circle"].radius == pytest.approx(6.0)
    module.add_vehicle(vehicle_state(3, 255, squawk=0, callsign="OA_DB"))
    assert "OA-3:circle" not in fake_map.objects


def test_oa_database_item_keeps_drone_circle(module_and_map):
    module, fake_map = module_and_map
    # a drone track (ICAO in the OBC drone band) and an object avoidance
    # item that happen to have the same number
    module.add_vehicle(vehicle_state(3, 0, callsign="DRONE3"))
    module.add_vehicle(vehicle_state(3, 255, squawk=150, callsign="OA_DB"))
    module.add_vehicle(vehicle_state(3, 255, squawk=0, callsign="OA_DB"))
    module.add_vehicle(vehicle_state(3, 0, callsign="DRONE3"))
    assert fake_map.objects["ADSB-3:circle"].radius == pytest.approx(300)
    assert "OA-3:circle" not in fake_map.objects
    assert module.threat_vehicles["ADSB-3"].state["callsign"] == "DRONE3"
    assert module.threat_vehicles["OA-3"].state["callsign"] == "OA_DB"


def test_aircraft_unchanged(module_and_map):
    module, fake_map = module_and_map
    icao = 0x406A3B
    module.add_vehicle(vehicle_state(icao, 1))
    assert "ADSB-%d" % icao in fake_map.positions
    assert module.threat_vehicles["ADSB-%d" % icao].state["emitter_type"] == 1


@pytest.mark.parametrize("first,other,prefix", [(1, 255, "ADSB"), (255, 1, "OA")])
def test_track_limit_keeps_updates_and_separates_sources(module_and_map, first, other, prefix, capsys):
    module, fake_map = module_and_map
    module.max_tracks_per_source = 2
    module.get_time = lambda: 10.0
    module.add_vehicle(vehicle_state(0, first))
    active = module.threat_vehicles[prefix + "-0"]
    active.is_evading_threat = True
    for address in range(1, 10):
        module.add_vehicle(vehicle_state(address, first))

    assert len(module.threat_vehicles) == 2
    assert capsys.readouterr().out.count("track limit") == 1
    assert prefix + "-2" not in fake_map.positions
    assert prefix + "-2:circle" not in fake_map.objects

    for address in range(3):
        module.add_vehicle(vehicle_state(address, other))
    assert len(module.threat_vehicles) == 4
    assert "OA-0" in module.threat_vehicles
    assert "ADSB-0" in module.threat_vehicles

    module.get_time = lambda: 14.0
    module.add_vehicle(vehicle_state(0, first, callsign="UPDATED"))
    assert active.is_evading_threat
    assert active.state["callsign"] == "UPDATED"
    module.get_time = lambda: 16.0
    module.check_threat_timeout()
    assert module.threat_vehicles == {prefix + "-0": active}
    assert prefix + "-1" not in fake_map.objects
    module.add_vehicle(vehicle_state(2, first))
    assert prefix + "-2" in module.threat_vehicles
