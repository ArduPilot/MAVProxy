'''tests for the "adsb status" command'''

from math import pi
from types import SimpleNamespace

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from MAVProxy.modules.mavproxy_adsb import ADSBModule

# our vehicle, 100 m AMSL
OWN_LAT = int(-35.363261e7)
OWN_LON = int(149.165230e7)


def make_module(messages):
    module = ADSBModule.__new__(ADSBModule)
    module.threat_vehicles = {}
    module.active_threat_ids = []
    module.module_matching = lambda pattern: []
    module.get_time = lambda: 0.0
    link = SimpleNamespace(messages=messages)
    module.mpstate = SimpleNamespace(master=lambda: link)
    return module


def adsb_vehicle_state(flags=0x1FF):
    # an aircraft about 111 m north of us at 110 m AMSL
    # packed and decoded, as it would arrive from the vehicle
    mav = mavlink.MAVLink(None)
    msg = mav.adsb_vehicle_encode(
        0x406A3B, OWN_LAT + 10000, OWN_LON,
        mavlink.ADSB_ALTITUDE_TYPE_GEOMETRIC, 110000, 9000, 0, 0,
        b"TEST1234", mavlink.ADSB_EMITTER_TYPE_LIGHT, 1, flags, 1200)
    return mav.decode(bytearray(msg.pack(mav))).to_dict()


def test_status_with_position(capsys):
    gpi = SimpleNamespace(lat=OWN_LAT, lon=OWN_LON, alt=100000)
    module = make_module({"GLOBAL_POSITION_INT": gpi})
    module.add_vehicle(adsb_vehicle_state())

    module.cmd_ADSB(["status"])

    out = capsys.readouterr().out.splitlines()
    assert out[0] == "total threat count: 1  active threat count: 0"
    line = out[1]
    assert line.startswith("id: ADSB-%d  distance: " % 0x406A3B)
    distance = float(line.split("distance: ")[1].split(" m")[0])
    # 111.19 m north and 10 m up
    assert distance == pytest.approx(111.64, abs=0.05)
    assert "callsign: TEST1234" in line
    assert line.endswith("alt: 110.00 m")


def test_status_without_position(capsys):
    module = make_module({})
    module.add_vehicle(adsb_vehicle_state())

    module.cmd_ADSB(["status"])

    line = capsys.readouterr().out.splitlines()[1]
    assert "distance: unknown" in line
    assert line.endswith("alt: 110.00 m")


def test_status_without_valid_altitude(capsys):
    gpi = SimpleNamespace(lat=OWN_LAT, lon=OWN_LON, alt=100000)
    module = make_module({"GLOBAL_POSITION_INT": gpi})
    flags = 0x1FF & ~mavlink.ADSB_FLAGS_VALID_ALTITUDE
    module.add_vehicle(adsb_vehicle_state(flags))

    module.cmd_ADSB(["status"])

    line = capsys.readouterr().out.splitlines()[1]
    assert "distance: unknown" in line
    assert line.endswith("alt: unknown")


def test_status_without_valid_coords(capsys):
    gpi = SimpleNamespace(lat=OWN_LAT, lon=OWN_LON, alt=100000)
    module = make_module({"GLOBAL_POSITION_INT": gpi})
    flags = 0x1FF & ~mavlink.ADSB_FLAGS_VALID_COORDS
    module.add_vehicle(adsb_vehicle_state(flags))

    module.cmd_ADSB(["status"])

    line = capsys.readouterr().out.splitlines()[1]
    assert "distance: unknown" in line
    assert line.endswith("alt: 110.00 m")


def test_status_without_link(capsys):
    module = make_module({})
    module.mpstate = SimpleNamespace(master=lambda: None)
    module.cmd_ADSB(["status"])
    assert capsys.readouterr().out.splitlines() == [
        "total threat count: 0  active threat count: 0"]

    module.add_vehicle(adsb_vehicle_state())
    module.cmd_ADSB(["status"])
    line = capsys.readouterr().out.splitlines()[1]
    assert "distance: unknown" in line


def test_h_distance_antipodal():
    module = make_module({})
    # two antipodal points where rounding puts the haversine term just above 1
    d = module.get_h_distance((-43.5577, 122.3446, 0.0), (43.5577, -57.6554, 0.0))
    assert d == pytest.approx(pi * 6371000)


def test_status_with_zero_position(capsys):
    # the vehicle sends 0,0 before it has a position
    gpi = SimpleNamespace(lat=0, lon=0, alt=0)
    module = make_module({"GLOBAL_POSITION_INT": gpi})
    module.add_vehicle(adsb_vehicle_state())

    module.cmd_ADSB(["status"])

    line = capsys.readouterr().out.splitlines()[1]
    assert "distance: unknown" in line
    assert line.endswith("alt: 110.00 m")
