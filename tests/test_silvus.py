"""NMEA sentences sent to a Silvus radio."""
from types import SimpleNamespace

import pytest

from MAVProxy.modules import mavproxy_silvus


def send_nmea(monkeypatch, now, fix_type=3):
    """return the fields of the GGA and RMC sentences sent at time now"""
    sent = []
    sock = SimpleNamespace(sendto=lambda data, addr: sent.append(data))
    monkeypatch.setattr(mavproxy_silvus.socket, "socket", lambda *args: sock)
    monkeypatch.setattr(mavproxy_silvus.time, "time", lambda: now)

    gps = SimpleNamespace(fix_type=fix_type, lat=-353632610, lon=1491652300, alt=584000,
                          vel=1000, cog=9000, satellites_visible=10, eph=121)
    module = mavproxy_silvus.SilvusModule.__new__(mavproxy_silvus.SilvusModule)
    module.mpstate = SimpleNamespace(
        master=lambda: SimpleNamespace(messages={"GPS_RAW_INT": gps}))
    module.silvus_settings = SimpleNamespace(nmea_ip="127.0.0.1", nmea_port=11234, debug=0)
    module.last_nmea_send = 0
    module.send_nmea()

    gga, rmc = sent[0].decode("ascii").splitlines()
    return gga.split(","), rmc.split(",")


@pytest.mark.parametrize("now, hhmmss, ddmmyy", [
    (1577882045.5, "123405.500", "010120"),
    (1577882055.25, "123415.250", "010120"),
    # rounds up to the next minute, not to 60 seconds
    (1577882099.9996, "123500.000", "010120"),
    # the date rolls over together with the time
    (1577923199.9996, "000000.000", "020120"),
])
def test_time_and_date(monkeypatch, now, hhmmss, ddmmyy):
    gga, rmc = send_nmea(monkeypatch, now)
    assert gga[1] == hhmmss
    assert rmc[1] == hhmmss
    assert rmc[9] == ddmmyy


def test_rmc_status_is_valid(monkeypatch):
    _, rmc = send_nmea(monkeypatch, 1577882045.5)
    assert rmc[2] == "A"


@pytest.mark.parametrize("fix_type, quality", [
    (3, "1"),  # 3D fix
    (4, "2"),  # DGPS
    (5, "5"),  # RTK float
    (6, "4"),  # RTK fixed
])
def test_gga_fix_quality(monkeypatch, fix_type, quality):
    gga, _ = send_nmea(monkeypatch, 1577882045.5, fix_type)
    assert gga[6] == quality
