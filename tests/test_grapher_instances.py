"""Graphing a single instance alongside the full stream."""
import struct

import pytest
from pymavlink import mavutil

pytest.importorskip('matplotlib')


def battery_log(tmp_path, samples):
    path = tmp_path / 'batteries.tlog'
    mav = mavutil.mavlink.MAVLink(None, srcSystem=1, srcComponent=1)
    with path.open('wb') as log:
        for i, (battery, current) in enumerate(samples):
            msg = mav.battery_status_encode(battery, 0, 0, 2500, [4100] * 10, current, 0, 0, 80)
            log.write(struct.pack('>Q', 1700000000000000 + i * 100000))
            log.write(msg.pack(mav))
    return mavutil.mavlink_connection(str(path))


@pytest.mark.parametrize('indexed_first', [False, True])
def test_mixed_battery_instances(tmp_path, indexed_first):
    from MAVProxy.modules.lib.grapher import MavGraph

    traces = [('BATTERY_STATUS.current_battery', [0, 1, 0, 1], [10, 20, 11, 21]),
              ('BATTERY_STATUS[1].current_battery', [1, 1], [20, 21])]
    if indexed_first:
        traces.reverse()
    mlog = battery_log(tmp_path, [(0, 10), (1, 20), (0, 11), (1, 21)])
    try:
        graph = MavGraph()
        graph.add_mav(mlog)
        for field, _, _ in traces:
            graph.add_field(field)
        graph.set_xaxis('BATTERY_STATUS.id')
        graph.process([], [])
        assert graph.x == [ids for _, ids, _ in traces]
        assert graph.y == [values for _, _, values in traces]
    finally:
        mlog.close()


@pytest.mark.parametrize('filter_by_mode', [False, True])
def test_filtered_instances(tmp_path, filter_by_mode):
    from MAVProxy.modules.lib.grapher import MavGraph

    # A third battery reports at each mode boundary.
    mlog = battery_log(tmp_path, [(0, 10), (1, 9), (2, 99), (1, 100), (2, 99), (0, 13), (1, 6)])
    try:
        graph = MavGraph()
        graph.add_mav(mlog)
        graph.add_field('BATTERY_STATUS[0].current_battery-BATTERY_STATUS[1].current_battery')
        if filter_by_mode:
            t = 1700000000
            graph.process([True, False, True], [('A', t, t + .15), ('B', t + .15, t + .35), ('C', t + .35, t + 1)])
        else:
            graph.set_condition('BATTERY_STATUS[0].current_battery>0 and BATTERY_STATUS.current_battery<50')
            graph.process([], [])
        # When battery 0 reports 13, the last selected value of battery 1 is 9, not 100.
        assert graph.y[0] == [1, 4, 7]
    finally:
        mlog.close()


def test_dataflash_instances(tmp_path):
    from pymavlink import DFReader
    from MAVProxy.modules.lib.grapher import MavGraph

    path = tmp_path / 'sensors.log'
    path.write_text(
        'FMT, 128, 89, FMT, BBnNZ, Type,Length,Name,Format,Columns\n'
        'FMT, 129, 44, FMTU, QBNN, TimeUS,FmtType,UnitIds,MultIds\n'
        'FMT, 201, 25, LOC, QBBLLf, TimeUS,I,Status,Lat,Lng,Alt\n'
        'FMTU, 1000000, 201, s#----, F-----\n'
        'LOC, 2000000, 0, 3, 0.000, 0.000, 10\n'
        'LOC, 2100000, 1, 3, 0.001, 0.000, 9\n'
        'LOC, 2200000, 0, 3, 0.002, 0.000, 11\n'
    )
    log = DFReader.DFReader_text(str(path))
    try:
        for _ in range(2):
            graph = MavGraph()
            graph.add_mav(log)
            graph.add_field('LOC[0].Alt-LOC[1].Alt')
            graph.add_field('LOC.Alt')
            graph.add_field('distance_home(LOC)')
            graph.process([], [])
            # The difference starts only once both sensors have reported.
            assert graph.y[:2] == [[1, 2], [10, 9, 11]]
            # distance_home retains the first fix for later comparisons.
            assert graph.y[2][0] == 0 < graph.y[2][1] < graph.y[2][2]
            log.rewind()
    finally:
        if hasattr(log, 'close'):
            log.close()
