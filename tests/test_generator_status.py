from unittest.mock import MagicMock

from pymavlink.dialects.v20 import ardupilotmega as mavlink

from MAVProxy.modules import mavproxy_generator


def make_module():
    mpstate = MagicMock()
    mpstate.settings.target_system = 1
    mpstate.settings.target_component = 1
    return mavproxy_generator.generator(mpstate)


def test_status_without_messages(capsys):
    make_module().cmd_generator(["status"])
    assert "No generator messages" in capsys.readouterr().out


def test_status_shows_last_message(capsys):
    module = make_module()
    msg = mavlink.MAVLink_generator_status_message(
        status=0, generator_speed=5000, battery_current=1.0, load_current=12.0,
        power_generated=300.0, bus_voltage=24.0, rectifier_temperature=40,
        bat_current_setpoint=0.0, generator_temperature=50, runtime=100,
        time_until_maintenance=200)
    module.mavlink_packet(msg)
    module.cmd_generator(["status"])
    out = capsys.readouterr().out
    assert "RPM:5000" in out
    assert "runtime:100" in out


def test_status_with_unknown_load_current(capsys):
    # NaN is MAVLink's "not provided" for load_current
    module = make_module()
    msg = mavlink.MAVLink_generator_status_message(
        status=0, generator_speed=5000, battery_current=1.0, load_current=float('nan'),
        power_generated=300.0, bus_voltage=24.0, rectifier_temperature=40,
        bat_current_setpoint=0.0, generator_temperature=50, runtime=100,
        time_until_maintenance=200)
    module.mavlink_packet(msg)
    module.cmd_generator(["status"])
    out = capsys.readouterr().out
    assert "RPM:5000" in out
    assert "current:nan" in out
