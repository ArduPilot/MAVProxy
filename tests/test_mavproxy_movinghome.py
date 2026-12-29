'''tests for the movinghome module'''

import types

import pytest
from pymavlink import mavutil

pytest.importorskip("pynmea2")

from MAVProxy.modules import mavproxy_movinghome  # noqa: E402

mavlink = mavutil.mavlink


class FakeFile:
    '''collects the packets which would go out on the link'''
    def __init__(self):
        self.packets = []

    def write(self, buf):
        self.packets.append(bytes(buf))


class FakeSerial:
    def __init__(self):
        self.lines = []

    def readline(self):
        return self.lines.pop(0)


class FakeMPState:
    def __init__(self, link):
        self.settings = types.SimpleNamespace(target_system=1, target_component=1)
        self.console = types.SimpleNamespace(writeln=lambda *args, **kwargs: None)
        self.functions = types.SimpleNamespace(say=lambda *args, **kwargs: None)
        self._master = types.SimpleNamespace(mav=mavlink.MAVLink(link))
        self.command_map = {}
        self.completions = {}

    def master(self, target_sysid=-1):
        return self._master


def gga(lat_minutes):
    '''GGA sentence for a position at 35 degrees south'''
    body = "GPGGA,120000,35%07.4f,S,14909.9138,E,1,10,0.9,10.0,M,0.0,M,," % lat_minutes
    checksum = 0
    for c in body:
        checksum ^= ord(c)
    return ("$%s*%02X\r\n" % (body, checksum)).encode("ascii")


def test_home_follows_every_move():
    '''home must be updated on every move, not only on the first one'''
    link = FakeFile()
    module = mavproxy_movinghome.movinghome(FakeMPState(link))
    module.ser = FakeSerial()
    module.updating = True

    lat_minutes = [21.0, 21.1, 21.2]
    for minutes in lat_minutes:
        module.last_check = 0
        module.ser.lines.append(gga(minutes))
        module.idle_task()

    parser = mavlink.MAVLink(None)
    messages = [m for packet in link.packets for m in parser.parse_buffer(packet) or []]
    homes = [m.x * 1.0e-7 for m in messages
             if m.get_type() == "COMMAND_INT" and m.command == mavlink.MAV_CMD_DO_SET_HOME]
    assert homes == pytest.approx([-(35 + minutes / 60) for minutes in lat_minutes], abs=1e-6)

    texts = [m.text for m in messages if m.get_type() == "STATUSTEXT"]
    assert texts == ["GCS moved 185meters", "GCS moved 185meters"]
