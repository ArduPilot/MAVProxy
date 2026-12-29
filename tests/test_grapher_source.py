"""Plotting telemetry from more than one MAVLink sender."""
import struct

import pytest
from pymavlink import mavutil

pytest.importorskip("matplotlib")


@pytest.mark.parametrize("system, component, expected", [
    (None, None, [11, 21, 12, 22, 13]),
    (1, None, [11, 12, 13]),
    (None, 1, [11, 21, 13]),
    (None, 0, [12, 22]),
    (2, 0, [22]),
    (3, None, []),
])
def test_graph_source(tmp_path, system, component, expected):
    from MAVProxy.modules.lib.grapher import MavGraph

    path = tmp_path / 'mixed.tlog'
    senders = [(1, 1, 11), (2, 1, 21), (1, 0, 12), (2, 0, 22), (1, 1, 13)]
    with path.open('wb') as log:
        for i, (sysid, compid, mode) in enumerate(senders):
            mav = mavutil.mavlink.MAVLink(None, srcSystem=sysid, srcComponent=compid)
            msg = mav.heartbeat_encode(2, 3, 1, mode, 4)
            log.write(struct.pack('>Q', 1700000000000000 + i * 100000))
            log.write(msg.pack(mav))

    mlog = mavutil.mavlink_connection(str(path))
    try:
        graph = MavGraph()
        graph.add_mav(mlog)
        graph.add_field('HEARTBEAT.custom_mode')
        graph.set_source_filter(system, component)
        modes = [('AUTO', 1700000000, 1700000001)]
        graph.process([], modes)
        assert graph.y[0] == expected
        assert graph.flightmode_list == (modes if system is None and component is None else [])
    finally:
        mlog.close()
