'''tests for the "adsb status" command'''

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


def adsb_vehicle_state():
    # an aircraft about 111 m north of us at 110 m AMSL
    # packed and decoded, as it would arrive from the vehicle
    mav = mavlink.MAVLink(None)
    msg = mav.adsb_vehicle_encode(
        0x406A3B, OWN_LAT + 10000, OWN_LON,
        mavlink.ADSB_ALTITUDE_TYPE_GEOMETRIC, 110000, 9000, 0, 0,
        b"TEST1234", mavlink.ADSB_EMITTER_TYPE_LIGHT, 1, 0x1FF, 1200)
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
    assert distance == pytest.approx(111.6, abs=0.5)
    assert "callsign: TEST1234" in line
    assert line.endswith("alt: 110.00 m")


def test_status_without_position(capsys):
    module = make_module({})
    module.add_vehicle(adsb_vehicle_state())

    module.cmd_ADSB(["status"])

    line = capsys.readouterr().out.splitlines()[1]
    assert "distance: unknown" in line
    assert line.endswith("alt: 110.00 m")
