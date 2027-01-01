"""Exercise Link > Remove without opening sockets or a console window."""

from types import SimpleNamespace
from unittest import mock

import pytest

from MAVProxy.modules import mavproxy_link


def test_remove_menu_distinguishes_transports(monkeypatch):
    if not mavproxy_link.mp_util.has_wxpython:
        pytest.skip('Link menu requires wxPython')
    console = mock.Mock()
    state = SimpleNamespace(mav_master=[], vehicle_link_map={}, public_modules={}, command_map={},
                            completions={}, completion_functions={}, module={'console': console}.get)
    state.status = mock.Mock(statustexts_by_sysidcompid={}, counters={'MasterIn': []}, bytecounters={'MasterIn': []})
    state.settings = SimpleNamespace(source_system=255, source_component=1, target_system=1, baudrate=57600, rtscts=False)
    link = mavproxy_link.LinkModule(state)
    address = '127.0.0.1:14550'

    def connect(device, **kwargs):
        return SimpleNamespace(address=address, mav=mock.Mock(), close=mock.Mock())

    monkeypatch.setattr(mavproxy_link.mavutil, 'mavlink_connection', connect)
    assert link.link_add('udpin:' + address + ':{"label":"radio"}')
    link.idle_task()
    assert len(link.menu_rm.items) == 1
    assert link.link_add('udpout:' + address)
    incoming, outgoing = link.mpstate.mav_master
    link.idle_task()
    items = link.menu_rm.items
    assert len(items) == 2
    assert 'udpin:' + address in items[0].name
    assert 'radio' in items[0].name
    assert 'udpout:' + address in items[1].name
    assert link.find_link('radio') == link.find_link(address) == 0
    assert items[1].returnkey == '# link remove udpout:' + address
    link.cmd_link(items[1].returnkey.split()[2:])
    outgoing.close.assert_called_once_with()
    incoming.close.assert_not_called()
    assert link.mpstate.mav_master == [incoming]
    link.idle_task()
    assert len(link.menu_rm.items) == 1

    link.cmd_link(['label', '0', 'base'])
    link.idle_task()
    assert 'base' in link.menu_rm.items[0].name
    link.cmd_link(link.menu_rm.items[0].returnkey.split()[2:])
    incoming.close.assert_not_called()
