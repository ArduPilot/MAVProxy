'''the firmware module's "fw manifest" command'''

from MAVProxy.modules.mavproxy_firmware import FirmwareModule


def test_unknown_manifest_option_prints_usage(capsys):
    module = FirmwareModule.__new__(FirmwareModule)
    module.cmd_fw_manifest(['bogus'])
    out = capsys.readouterr().out
    assert 'Unknown manifest option (bogus)' in out
    assert module.fw_manifest_usage() in out
