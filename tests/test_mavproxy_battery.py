import os
import sys
from pathlib import Path
from types import SimpleNamespace

os.environ.setdefault("MAVLINK20", "1")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from MAVProxy.modules.mavproxy_battery import BatteryModule  # noqa: E402


class _Settings:
    def __init__(self, numcells=0, battwarn=0):
        self._numcells = numcells
        self.battwarn = battwarn
        self.batwarncell = 3.7

    def get_setting(self, name):
        return SimpleNamespace(value=self._numcells)


def make_module(numcells=0):
    module = BatteryModule.__new__(BatteryModule)
    module.battery_level = {}
    module.voltage_level = {}
    module.current_battery = {}
    module.per_cell = {}
    module.statuses = []
    module.mpstate = SimpleNamespace(
        settings=_Settings(numcells=numcells),
        console=SimpleNamespace(set_status=lambda *a, **kw: module.statuses.append(a)),
        functions=SimpleNamespace(get_mav_param=lambda name, default: 4),
    )
    return module


def battery_status(current_battery, voltages=None):
    return SimpleNamespace(
        id=0,
        battery_remaining=90,
        current_battery=current_battery,
        voltages=voltages if voltages is not None else [4000] * 10,
        voltages_ext=[0] * 4,
    )


def test_unknown_current_stored_as_none():
    module = make_module()
    module.battery_update(battery_status(-1))
    assert module.current_battery[0] is None
    assert module.current_display(0) == "N/A"


def test_known_current_unchanged():
    module = make_module()
    module.battery_update(battery_status(1234))
    assert module.current_battery[0] == 12.34
    assert module.current_display(0) == "12.3A"


def test_report_shows_na_for_unknown_current():
    module = make_module()
    module.battery_update(battery_status(-1))
    module.battery_report()
    assert module.statuses
    assert "N/A" in module.statuses[0][1]
    assert "-0.0A" not in module.statuses[0][1]


def test_report_shows_amps_for_known_current():
    module = make_module()
    module.battery_update(battery_status(500))
    module.battery_report()
    assert "5.0A" in module.statuses[0][1]
