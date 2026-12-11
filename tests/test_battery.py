'''battery current displays distinguish unavailable measurements from zero'''

from types import SimpleNamespace

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mavlink

from MAVProxy.modules import mavproxy_battery
from MAVProxy.modules.lib.mp_settings import MPSettings


def make_module(numcells=4, monitor=4):
    statuses = {}
    params = {'BATT_MONITOR': monitor, 'BATT2_MONITOR': monitor}
    state = SimpleNamespace(
        command_map={}, settings=MPSettings([]),
        console=SimpleNamespace(set_status=lambda name, text, **kwargs: statuses.update({name: text})),
        functions=SimpleNamespace(get_mav_param=lambda name, default=None: params.get(name, default)))
    module = mavproxy_battery.init(state)
    module.settings.numcells = numcells
    module.settings.battwarn = 0
    return module, statuses


def send_battery_status(module, current, battery_id=0, voltage=16800):
    message = mavlink.MAVLink_battery_status_message(
        id=battery_id, battery_function=0, type=0, temperature=32767,
        voltages=[voltage] + [65535] * 9, current_battery=current,
        current_consumed=-1, energy_consumed=-1, battery_remaining=80)
    module.battery_period.force()
    module.mavlink_packet(message)


@pytest.mark.parametrize('numcells', [0, 4])
@pytest.mark.parametrize('raw_current, displayed_current', [
    (-1, 'N/A'),
    (0, '0.0A'),
    (1234, '12.3A'),
    (-250, '-2.5A'),
])
def test_battery_current_displays(numcells, raw_current, displayed_current, capsys):
    module, statuses = make_module(numcells)
    send_battery_status(module, raw_current)
    voltage = '4.20V*4S' if numcells else '16.80V'
    assert statuses['Battery'] == 'Batt1: 80%%/%s %s ' % (voltage, displayed_current)
    module.cmd_bat([])
    expected = 'Flight battery:   80%\n'
    if numcells:
        expected += 'Bat1 4.20 V/cell for 4 cells %s 80.00%%\n' % displayed_current
    assert capsys.readouterr().out == expected


def test_battery_current_availability_changes(capsys):
    module, statuses = make_module()
    for raw_current, displayed_current in [(-1, 'N/A'), (1234, '12.3A'), (-1, 'N/A'), (0, '0.0A')]:
        send_battery_status(module, raw_current)
        assert statuses['Battery'] == 'Batt1: 80%%/4.20V*4S %s ' % displayed_current
        module.cmd_bat([])
        assert capsys.readouterr().out == (
            'Flight battery:   80%%\nBat1 4.20 V/cell for 4 cells %s 80.00%%\n' % displayed_current)


def test_battery_current_is_independent_for_each_battery(capsys):
    module, statuses = make_module()
    module.settings.numcells2 = 6
    send_battery_status(module, -1)
    send_battery_status(module, 250, battery_id=1, voltage=25200)
    assert statuses['Battery'] == 'Batt1: 80%/4.20V*4S N/A Batt2: 80%/4.20V*6S 2.5A '
    module.cmd_bat([])
    assert capsys.readouterr().out == (
        'Flight battery:   80%\n'
        'Bat1 4.20 V/cell for 4 cells N/A 80.00%\n'
        'Bat2 4.20 V/cell for 6 cells 2.5A 80.00%\n')


@pytest.mark.parametrize('numcells', [0, 4])
def test_voltage_only_monitor_does_not_show_current(numcells):
    module, statuses = make_module(numcells, monitor=3)
    send_battery_status(module, -1)
    assert statuses['Battery'] == ('Batt1: 4.20V*4S ' if numcells else 'Batt1: 16.80V ')
