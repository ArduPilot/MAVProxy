import importlib.util
import contextlib
import io
from pathlib import Path
import struct
import socket
import tempfile
import time
import types
import unittest
from unittest import mock

from pymavlink import mavparm
from MAVProxy.modules.lib import mp_util


# Some developer environments have a released MAVProxy imported by a pytest
# plugin before collection begins.  Load the worktree file explicitly so the
# tests always exercise the code they accompany.
FTP_MODULE_PATH = (Path(__file__).resolve().parents[1] /
                   'MAVProxy/modules/mavproxy_ftp.py')
FTP_SPEC = importlib.util.spec_from_file_location(
    'mavproxy_ftp_under_test', FTP_MODULE_PATH)
mavproxy_ftp = importlib.util.module_from_spec(FTP_SPEC)
FTP_SPEC.loader.exec_module(mavproxy_ftp)

# MAVProxy assumes wx is present on Windows, although these offline tests do
# not use the optional GUI.
PARAM_MODULE_PATH = FTP_MODULE_PATH.with_name('mavproxy_param.py')
PARAM_SPEC = importlib.util.spec_from_file_location(
    'mavproxy_param_under_test', PARAM_MODULE_PATH)
mavproxy_param = importlib.util.module_from_spec(PARAM_SPEC)
with mock.patch.object(mp_util, 'has_wxpython', False):
    PARAM_SPEC.loader.exec_module(mavproxy_param)


class FakeMAV:
    def __init__(self):
        self.sent = []
        self.targets = []

    def file_transfer_protocol_send(self, network, target_system,
                                    target_component, payload):
        self.sent.append(bytes(payload))
        self.targets.append((target_system, target_component))


class FakeMaster:
    def __init__(self):
        self.mav = FakeMAV()


class FakeLink:
    def __init__(self, port_type=None):
        self.writes = []
        self.port = types.SimpleNamespace(type=port_type)

    def write(self, data):
        self.writes.append(bytes(data))
        return len(data)


class FakeStreamPort:
    type = socket.SOCK_STREAM

    def __init__(self):
        self.writes = []

    def sendall(self, data):
        self.writes.append(bytes(data))


class FakeBatchMAV:
    '''Minimal MAVLink encoder whose output can be collected by the module.'''
    def __init__(self, link):
        self.file = link

    def file_transfer_protocol_send(self, network, target_system,
                                    target_component, payload):
        self.file.write(b'F' + bytes(payload))


class FakeConsole:
    def __init__(self):
        self.status = {}

    def set_status(self, name, value, row=None):
        self.status[name] = (value, row)


class FakeMPState:
    def __init__(self):
        self.public_modules = {}
        self.command_map = {}
        self.completions = {}
        self.completion_functions = {}
        self.settings = types.SimpleNamespace(
            target_system=1,
            target_component=1,
            source_system=255,
            source_component=0,
        )
        self.console = FakeConsole()
        self._master = FakeMaster()

    def master(self):
        return self._master


class FTPMessage:
    def __init__(self, payload, source_system=1, source_component=1):
        self.payload = payload
        self.target_system = 255
        self.target_component = 0
        self.source_system = source_system
        self.source_component = source_component

    def get_type(self):
        return "FILE_TRANSFER_PROTOCOL"

    def get_srcSystem(self):
        return self.source_system

    def get_srcComponent(self):
        return self.source_component


def reply(session, req_opcode, opcode=mavproxy_ftp.OP_Ack, payload=b'',
          offset=0, burst_complete=0, seq=1, source_system=1,
          source_component=1):
    header = struct.pack(
        '<HBBBBBBI', seq, session, opcode, len(payload), req_opcode,
        burst_complete, 0, offset)
    return FTPMessage(bytearray(header + payload).ljust(251, b'\x00'),
                      source_system=source_system,
                      source_component=source_component)


def request_session(payload):
    return payload[2]


def request_opcode(payload):
    return payload[3]


class TestConcurrentFTP(unittest.TestCase):
    def setUp(self):
        self.mpstate = FakeMPState()
        self.ftp = mavproxy_ftp.FTPModule(self.mpstate)
        self.ftp.next_session = 0
        self.ftp.next_seq = 0

    def param_state(self):
        self.mpstate.module = self.mpstate.public_modules.get
        self.mpstate.logqueue = None
        return mavproxy_param.ParamState(
            mavparm.MAVParmDict(), None, None, None, self.mpstate, (1, 1))

    def test_param_ftp_rejects_large_offset_before_allocating_gaps(self):
        completed = []
        params = self.param_state()
        params.ftp_start(callback=completed.append)
        worker = next(iter(self.ftp.workers.values()))
        self.assertEqual(worker.max_download_size, mavproxy_param.PARAM_FTP_MAX_SIZE)
        self.assertTrue(params.ftp_started)
        self.ftp.mavlink_packet(reply(worker.session, mavproxy_ftp.OP_OpenFileRO,
                                     payload=struct.pack('<I', 1)))
        buffer = worker.fh

        class RejectGaps(list):
            def append(self, gap):
                raise AssertionError('oversized reply allocated a gap')

        worker.read_gaps = RejectGaps()
        self.ftp.mavlink_packet(reply(worker.session, mavproxy_ftp.OP_BurstReadFile,
                                     offset=20_000_000, payload=b'x'))
        self.assertEqual(buffer.getbuffer().nbytes, 0)
        self.assertEqual(completed, [None])
        self.assertTrue(params.ftp_failed)
        self.assertFalse(params.ftp_started)
        self.assertFalse(self.ftp.workers)

    def test_param_ftp_rejects_large_advertised_size(self):
        completed = []
        params = self.param_state()
        params.ftp_start(callback=completed.append)
        worker = next(iter(self.ftp.workers.values()))
        self.assertTrue(params.ftp_started)
        with mock.patch.object(mavproxy_ftp, 'SIO') as buffer:
            self.ftp.mavlink_packet(reply(
                worker.session, mavproxy_ftp.OP_OpenFileRO,
                payload=struct.pack('<I', mavproxy_param.PARAM_FTP_MAX_SIZE + 1)))
            buffer.assert_not_called()
        self.assertEqual(completed, [None])
        self.assertTrue(params.ftp_failed)
        self.assertFalse(params.ftp_started)
        self.assertFalse(self.ftp.workers)

    def test_param_ftp_accepts_packed_parameters(self):
        completed = []
        params = self.param_state()
        params.ftp_start(callback=completed.append)
        worker = next(iter(self.ftp.workers.values()))
        packed = (struct.pack('<HHHBB', 0x671c, 1, 1, 4, 0x30) +
                  b'TEST' + struct.pack('<f', 1.5))
        self.ftp.mavlink_packet(reply(worker.session, mavproxy_ftp.OP_OpenFileRO,
                                     payload=struct.pack('<I', len(packed))))
        worker.op_start -= 1  # Windows may measure this offline transfer as 0 seconds.
        self.ftp.mavlink_packet(reply(worker.session, mavproxy_ftp.OP_BurstReadFile,
                                     payload=packed, burst_complete=1))
        self.assertEqual(params.mav_param['TEST'], 1.5)
        self.assertEqual(params.default_params['TEST'], 1.5)
        self.assertEqual(completed, [params.mav_param])
        self.assertFalse(params.ftp_failed)
        self.assertFalse(self.ftp.workers)

    def test_bad_filenames_do_not_exhaust_session_slots(self):
        completed = []
        for name in ['/café.xml'] * 5 + ['/bad\0.xml', '/' + 'x' * 239]:
            self.ftp.cmd_get([name], callback=completed.append)
            self.assertFalse(self.ftp.workers)
        self.assertEqual(completed, [None] * 7)
        self.ftp.cmd_get(['/good.xml'], callback=completed.append)
        self.assertEqual(len(self.ftp.workers), 1)
        self.assertFalse(self.ftp.pending)
        self.assertEqual(self.mpstate._master.mav.sent[-1][3], mavproxy_ftp.OP_OpenFileRO)

    def test_queued_bad_filename_does_not_block_next_download(self):
        self.ftp.ftp_settings.max_sessions = 1
        self.ftp.cmd_list(['/'])
        completed = []
        self.ftp.cmd_get(['/café.xml'], callback=completed.append)
        self.ftp.cmd_get(['/valid.xml'], callback=completed.append)
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_ListDirectoryWithTime,
                                     opcode=mavproxy_ftp.OP_Nack,
                                     payload=bytes([mavproxy_ftp.ERR_EndOfFile])))
        self.assertEqual(completed, [None])
        self.assertFalse(self.ftp.pending)
        self.assertEqual(len(self.ftp.workers), 1)
        self.assertEqual(self.mpstate._master.mav.sent[-1][3], mavproxy_ftp.OP_OpenFileRO)

    def test_launch_cleanup_reclaims_slot_even_if_failure_callback_raises(self):
        def failed_callback(_fh):
            raise RuntimeError('callback failed')
        self.ftp.cmd_get(['/café.xml'], callback=failed_callback)
        self.assertFalse(self.ftp.workers)

    def test_download_limit_rejects_large_advertised_size_before_buffer_creation(self):
        completed = []
        self.ftp.cmd_get(['/camera.xml'], callback=completed.append, max_size=1024)
        with mock.patch.object(mavproxy_ftp, 'SIO') as buffer:
            self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_OpenFileRO,
                                         payload=struct.pack('<I', 1025)))
            buffer.assert_not_called()
        self.assertEqual(completed, [None])
        self.assertFalse(self.ftp.workers)

    def test_download_limit_handles_unreported_and_underreported_sizes(self):
        for advertised in [b'', struct.pack('<I', 1)]:
            completed = []
            worker = self.ftp.cmd_get(['/camera.xml'], callback=completed.append, max_size=8)
            self.ftp.mavlink_packet(reply(worker.session, mavproxy_ftp.OP_OpenFileRO,
                                         payload=advertised))
            buffer = worker.fh
            self.ftp.mavlink_packet(reply(worker.session, mavproxy_ftp.OP_BurstReadFile,
                                         payload=b'x' * 9))
            self.assertEqual(len(buffer.getvalue()), 0)
            self.assertEqual(completed, [None])
            self.assertFalse(self.ftp.workers)

    def test_download_limit_rejects_sparse_offsets_before_allocating_gaps(self):
        completed = []
        worker = self.ftp.cmd_get(['/camera.xml'], callback=completed.append, max_size=1024)
        self.ftp.mavlink_packet(reply(worker.session, mavproxy_ftp.OP_OpenFileRO,
                                     payload=struct.pack('<I', 1)))
        buffer = worker.fh
        self.ftp.mavlink_packet(reply(worker.session, mavproxy_ftp.OP_BurstReadFile,
                                     offset=0xffffffff, payload=b'x'))
        self.assertEqual(buffer.getvalue(), b'')
        self.assertFalse(worker.read_gaps)
        self.assertEqual(completed, [None])
        self.assertFalse(self.ftp.workers)

    def test_download_at_size_limit_completes(self):
        completed = []
        self.ftp.cmd_get(['/camera.xml'], callback=lambda fh: completed.append(fh.read()), max_size=8)
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_OpenFileRO,
                                     payload=struct.pack('<I', 8)))
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_BurstReadFile,
                                     payload=b'12345678', burst_complete=1))
        self.assertEqual(completed, [b'12345678'])
        self.assertFalse(self.ftp.workers)

    def test_idle_status_keeps_script_compatible_wording(self):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            self.ftp.cmd_status()
        self.assertEqual(output.getvalue(), "No transfer in progress\n")

    def test_gets_and_list_have_independent_sessions_and_state(self):
        results = {}

        def completed(name):
            def callback(fh):
                results[name] = None if fh is None else fh.read()
            return callback

        self.ftp.cmd_get(['/first'], callback=completed('first'))
        self.ftp.cmd_list(['/'])
        self.ftp.cmd_get(['/second'], callback=completed('second'))

        sent = self.mpstate._master.mav.sent
        sessions = [request_session(packet) for packet in sent]
        self.assertEqual(sessions, [0, 1, 2])
        self.assertEqual(len(self.ftp.workers), 3)

        # Both opens may complete around a directory reply.  Each worker must
        # create and advance only its own in-memory file.
        self.ftp.mavlink_packet(reply(2, mavproxy_ftp.OP_OpenFileRO,
                                      payload=struct.pack('<I', 6)))
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_OpenFileRO,
                                      payload=struct.pack('<I', 5)))
        self.ftp.mavlink_packet(reply(1, mavproxy_ftp.OP_ListDirectoryWithTime,
                                      opcode=mavproxy_ftp.OP_Nack,
                                      payload=bytes([mavproxy_ftp.ERR_EndOfFile])))

        self.assertNotIn(1, self.ftp.workers)
        self.assertIn(0, self.ftp.workers)
        self.assertIn(2, self.ftp.workers)

        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_BurstReadFile, payload=b'first',
            burst_complete=1))
        self.ftp.mavlink_packet(reply(
            2, mavproxy_ftp.OP_BurstReadFile, payload=b'second',
            burst_complete=1))

        self.assertEqual(results, {'first': b'first', 'second': b'second'})
        self.assertEqual(self.ftp.workers, {})

    def test_active_and_queued_operations_keep_submission_target(self):
        self.ftp.ftp_settings.max_sessions = 1
        self.ftp.cmd_list(['/'])
        self.ftp.cmd_get(['/remote'], callback=lambda fh: None)
        self.assertEqual(len(self.ftp.pending), 1)

        # Changing MAVProxy's selected vehicle must not retarget either the
        # active listing or the operation queued while system 1 was selected.
        self.mpstate.settings.target_system = 2
        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_ListDirectoryWithTime,
            opcode=mavproxy_ftp.OP_Nack,
            payload=bytes([mavproxy_ftp.ERR_EndOfFile])))

        worker = self.ftp.workers[1]
        self.assertEqual(worker.ftp_target_system, 1)
        self.assertTrue(all(target == (1, 1)
                            for target in self.mpstate._master.mav.targets))

        self.ftp.mavlink_packet(reply(
            1, mavproxy_ftp.OP_OpenFileRO, payload=struct.pack('<I', 10)))
        self.assertEqual(self.mpstate._master.mav.targets[-1], (1, 1))

    def test_camera_download_target_survives_queue_without_changing_selection(self):
        self.ftp.ftp_settings.max_sessions = 1
        self.ftp.cmd_list(['/'])
        self.ftp.cmd_get(['/camera.xml'], callback=lambda fh: None,
                         target_system=17, target_component=100)
        self.assertEqual(self.mpstate.settings.target_system, 1)
        self.assertEqual(self.mpstate.settings.target_component, 1)
        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_ListDirectoryWithTime,
            opcode=mavproxy_ftp.OP_Nack,
            payload=bytes([mavproxy_ftp.ERR_EndOfFile])))
        self.assertEqual(self.mpstate._master.mav.targets[-1], (17, 100))
        self.assertEqual(self.ftp.workers[1].ftp_target_component, 100)

    def test_reply_from_another_vehicle_is_not_routed_by_session_alone(self):
        self.ftp.cmd_list(['/'])
        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_ListDirectoryWithTime,
            opcode=mavproxy_ftp.OP_Nack,
            payload=bytes([mavproxy_ftp.ERR_EndOfFile]), source_system=2))
        self.assertIn(0, self.ftp.workers)

        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_ListDirectoryWithTime,
            opcode=mavproxy_ftp.OP_Nack,
            payload=bytes([mavproxy_ftp.ERR_EndOfFile])))
        self.assertNotIn(0, self.ftp.workers)

    def test_sixth_operation_is_queued_until_a_session_finishes(self):
        for _ in range(6):
            self.ftp.cmd_list(['/'])

        self.assertEqual(len(self.ftp.workers), 5)
        self.assertEqual(len(self.ftp.pending), 1)
        self.assertEqual(len(self.mpstate._master.mav.sent), 5)

        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_ListDirectoryWithTime,
            opcode=mavproxy_ftp.OP_Nack,
            payload=bytes([mavproxy_ftp.ERR_EndOfFile])))

        self.assertEqual(len(self.ftp.workers), 5)
        self.assertEqual(self.ftp.pending, [])
        self.assertEqual(len(self.mpstate._master.mav.sent), 7)
        # One packet terminated session 0; the other launched queued session 5.
        self.assertEqual(request_session(self.mpstate._master.mav.sent[-1]), 5)

    def test_open_adopts_session_assigned_by_server(self):
        results = []
        self.ftp.next_session = 77
        self.ftp.cmd_get(['/params'], callback=lambda fh: results.append(fh.read()))
        sent = self.mpstate._master.mav.sent
        self.assertEqual(request_session(sent[-1]), 77)

        # PX4 has a single session and always answers with session 0
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_OpenFileRO,
                                      payload=struct.pack('<I', 4)))
        self.assertEqual(request_opcode(sent[-1]), mavproxy_ftp.OP_BurstReadFile)
        self.assertEqual(request_session(sent[-1]), 0)
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_BurstReadFile,
                                      payload=b'data', burst_complete=1, seq=2))
        self.assertEqual(results, [b'data'])
        self.assertEqual(request_opcode(sent[-1]), mavproxy_ftp.OP_TerminateSession)
        self.assertEqual(request_session(sent[-1]), 0)
        self.assertEqual(self.ftp.workers, {})

    def test_upload_adopts_session_assigned_by_server(self):
        completed = []
        self.ftp.next_session = 77
        self.ftp.cmd_put(['unused', '/remote'], fh=io.BytesIO(b'data'),
                         callback=completed.append)
        sent = self.mpstate._master.mav.sent
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_CreateFile))
        self.assertEqual(request_opcode(sent[-1]), mavproxy_ftp.OP_WriteFile)
        self.assertEqual(request_session(sent[-1]), 0)
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_WriteFile, seq=2))
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_TerminateSession, seq=3))
        self.assertEqual(completed, [4])

    def test_unrelated_replies_do_not_change_session(self):
        self.ftp.next_session = 77
        self.ftp.cmd_get(['/params'], callback=lambda fh: None)
        for message in (
                reply(0, mavproxy_ftp.OP_OpenFileRO, seq=9),
                reply(0, mavproxy_ftp.OP_OpenFileRO, source_system=2),
                reply(0, mavproxy_ftp.OP_CreateFile),
                reply(0, mavproxy_ftp.OP_BurstReadFile, payload=b'old')):
            self.ftp.mavlink_packet(message)
        self.assertEqual(list(self.ftp.workers), [77])
        self.assertEqual(self.ftp.server_assigned_targets, set())

    def start_get(self, name, results, **kwargs):
        '''start a download, returns the sequence number of its open request'''
        self.ftp.cmd_get([name], callback=lambda fh: results.append(fh and fh.read()), **kwargs)
        return struct.unpack('<H', self.mpstate._master.mav.sent[-1][:2])[0]

    def last_request(self):
        payload = self.mpstate._master.mav.sent[-1]
        return struct.unpack('<HBB', payload[:4])

    def test_late_open_reply_after_cancel_keeps_multiple_sessions(self):
        results = []
        self.ftp.next_session = 77
        first = self.start_get('/first', results)
        self.ftp.cmd_cancel()
        second = self.start_get('/second', results)
        # ArduPilot keeps the requested session number
        self.ftp.mavlink_packet(reply(77, mavproxy_ftp.OP_OpenFileRO, seq=first + 1))
        self.assertEqual(self.ftp.workers[78].session, 78)
        self.assertEqual(self.ftp.server_assigned_targets, set())
        self.ftp.mavlink_packet(reply(78, mavproxy_ftp.OP_OpenFileRO, seq=second + 1))
        self.assertEqual(self.last_request()[1:], (78, mavproxy_ftp.OP_BurstReadFile))
        self.start_get('/third', results)
        self.assertEqual(len(self.ftp.workers), 2)

    def test_late_open_reply_after_cancel_closes_the_server_session(self):
        results = []
        self.ftp.next_session = 77
        first = self.start_get('/first', results)
        self.ftp.cmd_cancel()
        self.start_get('/second', results)
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_OpenFileRO, seq=first + 1))
        self.assertEqual(self.last_request()[1:], (0, mavproxy_ftp.OP_TerminateSession))
        self.assertTrue(self.ftp.workers[78].session_waiting)

    def test_old_replies_on_a_reused_session_are_ignored(self):
        results = []
        self.ftp.next_session = 77
        old = None
        for data in (b'old', b'new'):
            seq = self.start_get('/file', results)
            self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_OpenFileRO, seq=seq + 1))
            if old is not None:
                self.ftp.mavlink_packet(old)
            block = reply(0, mavproxy_ftp.OP_BurstReadFile, payload=data, burst_complete=1, seq=seq + 2)
            self.ftp.mavlink_packet(block)
            old = block
        self.assertEqual(results, [b'old', b'new'])

    def test_close_follows_the_sequence_of_streamed_replies(self):
        results = []
        self.ftp.next_session = 77
        seq = self.start_get('/small', results)
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_OpenFileRO, seq=seq + 1))
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_BurstReadFile, payload=b'x', seq=seq + 2))
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_BurstReadFile, opcode=mavproxy_ftp.OP_Nack,
                                      payload=bytes([mavproxy_ftp.ERR_EndOfFile]), offset=1, seq=seq + 3))
        self.assertEqual(results, [b'x'])
        # PX4 would take seq + 2 as a repeated request and not close the file
        self.assertEqual(self.last_request(), (seq + 3, 0, mavproxy_ftp.OP_TerminateSession))

    def test_two_components_can_both_assign_session_zero(self):
        results = []
        self.ftp.next_session = 77
        seqs = {component: self.start_get('/file', results, target_component=component)
                for component in (1, 100)}
        for opcode, payload in ((mavproxy_ftp.OP_OpenFileRO, b''), (mavproxy_ftp.OP_BurstReadFile, None)):
            for component in seqs:
                data = b'from %u' % component if payload is None else payload
                self.ftp.mavlink_packet(reply(
                    0, opcode, payload=data, burst_complete=1, source_component=component,
                    seq=seqs[component] + (1 if opcode == mavproxy_ftp.OP_OpenFileRO else 3)))
        self.assertEqual(results, [b'from 1', b'from 100'])

    def test_session_zero_is_not_allocated_after_wrapping(self):
        self.ftp.next_session = 255
        self.assertEqual([self.ftp._allocate_session() for _ in range(2)], [255, 1])

    def test_refused_open_waits_until_the_server_closes_an_abandoned_file(self):
        self.ftp.server_assigned_targets.add((1, 1))
        self.ftp.next_session = 77
        seq = self.start_get('/file', [])
        self.ftp.mavlink_packet(reply(77, mavproxy_ftp.OP_OpenFileRO, opcode=mavproxy_ftp.OP_Nack,
                                      payload=bytes([mavproxy_ftp.ERR_NoSessionsAvailable]), seq=seq + 1))
        sent = self.mpstate._master.mav.sent
        refused = time.time()
        for delay, count in ((5, 1), (12, 2)):
            with mock.patch.object(mavproxy_ftp.time, 'time', return_value=refused + delay):
                self.ftp.idle_task()
            self.assertEqual(len(sent), count)

    def refuse(self, seq, session, **kwargs):
        self.ftp.mavlink_packet(reply(session, mavproxy_ftp.OP_OpenFileRO, opcode=mavproxy_ftp.OP_Nack,
                                      payload=bytes([mavproxy_ftp.ERR_NoSessionsAvailable]), seq=seq + 1, **kwargs))

    def test_new_operation_waits_while_the_server_needs_a_pause(self):
        self.ftp.server_assigned_targets.add((1, 1))
        self.ftp.next_session = 77
        self.refuse(self.start_get('/file', []), 77)
        sent = self.mpstate._master.mav.sent
        refused = time.time()
        with mock.patch.object(mavproxy_ftp.time, 'time', return_value=refused + 5):
            self.ftp.cmd_get(['/new'], callback=lambda fh: None)
            self.ftp.idle_task()
            self.assertEqual((len(sent), len(self.ftp.pending)), (1, 1))
            self.ftp.cmd_get(['/camera'], callback=lambda fh: None, target_component=100)
            self.assertEqual((len(sent), len(self.ftp.pending)), (2, 1))
        with mock.patch.object(mavproxy_ftp.time, 'time', return_value=refused + 12):
            self.ftp.idle_task()
            seq = struct.unpack('<H', sent[2][:2])[0]
            self.assertIn(b'/file', sent[2])
            self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_OpenFileRO, seq=seq + 1))
            self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_BurstReadFile, payload=b'data',
                                          burst_complete=1, seq=seq + 2))
        self.assertEqual(self.ftp.pending, [])
        self.assertIn(b'/new', sent[-1])

    def test_every_process_starts_at_another_sequence_number(self):
        numbers = {mavproxy_ftp.FTPModule(FakeMPState()).next_seq for _ in range(5)}
        self.assertGreater(len(numbers), 1)

    def test_all_targets_share_one_sequence_counter(self):
        seqs = [self.start_get('/file', [], target_component=component) for component in (1, 100, 0)]
        self.assertEqual(seqs, [0, 1, 2])

    def test_requested_session_number_corrects_a_wrong_single_session_verdict(self):
        self.ftp.server_assigned_targets.add((1, 1))
        self.ftp.next_session = 77
        seq = self.start_get('/first', [])
        self.ftp.mavlink_packet(reply(77, mavproxy_ftp.OP_OpenFileRO, seq=seq + 1))
        self.start_get('/second', [])
        self.assertEqual(len(self.ftp.workers), 2)

    def test_blocks_streamed_ahead_of_a_cancelled_get_are_ignored(self):
        results = []
        self.ftp.next_session = 77
        first = self.start_get('/first', results)
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_OpenFileRO, seq=first + 1))
        self.ftp.cmd_cancel()
        second = self.start_get('/second', results)
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_OpenFileRO, seq=second + 1))
        for ahead in range(2, 200):
            self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_BurstReadFile, payload=b'old',
                                          burst_complete=1, seq=first + ahead))
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_BurstReadFile, payload=b'new',
                                      burst_complete=1, seq=second + 2))
        self.assertEqual(results, [None, b'new'])

    def test_refusal_time_is_shared_by_all_names_of_a_server(self):
        self.ftp.server_assigned_targets.add((1, 1))
        for component, session in ((1, 77), (0, 78)):
            self.ftp.next_session = session
            self.ftp.workers.clear()
            self.refuse(self.start_get('/file', [], target_component=component), session)
        self.assertEqual(list(self.ftp.refusals), [(1, 1)])
        for component in (0, 1):
            self.assertTrue(self.ftp.server_needs_pause((1, component), time.time() + 5))

    def test_server_which_keeps_the_session_number_gets_no_pause(self):
        self.ftp.next_session = 77
        seq = self.start_get('/first', [])
        self.ftp.mavlink_packet(reply(77, mavproxy_ftp.OP_OpenFileRO, seq=seq + 1))
        self.ftp.note_refusal((1, 1), 100)
        self.ftp.note_refusal((1, 1), 120)
        self.assertFalse(self.ftp.server_needs_pause((1, 1), 121))

    def test_cancel_forgets_the_refusal(self):
        self.ftp.next_session = 77
        self.refuse(self.start_get('/file', []), 77)
        self.assertEqual(len(self.ftp.refusals), 1)
        self.ftp.cmd_cancel()
        self.assertEqual(self.ftp.refusals, {})

    def test_only_the_component_which_assigned_the_session_is_heard(self):
        results = []
        self.ftp.next_session = 77
        seq = self.start_get('/file', results, target_component=0)
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_OpenFileRO, seq=seq + 1))
        for component, data in ((100, b'other'), (1, b'right')):
            self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_BurstReadFile, payload=data, burst_complete=1,
                                          source_component=component, seq=seq + 2))
        self.assertEqual(results, [b'right'])

    def test_assigned_session_equal_to_the_number_of_another_component(self):
        results = []
        self.ftp.next_session = 77
        self.start_get('/other', [], target_component=100)
        seq = self.start_get('/file', results)
        self.ftp.mavlink_packet(reply(77, mavproxy_ftp.OP_OpenFileRO, seq=seq + 1))
        self.ftp.mavlink_packet(reply(77, mavproxy_ftp.OP_BurstReadFile, payload=b'data', burst_complete=1, seq=seq + 2))
        self.assertEqual(results, [b'data'])

    def check_single_session_server(self, replaces_open_file):
        files = {'/first': b'1', '/second': b'22', '/third': b'333'}
        results = {}
        opened = None
        last_reply = None
        self.ftp.next_session = 77
        self.ftp.ftp_settings.retry_time = 0
        # the vehicle is addressed as system 0 until it has been detected
        for system, name in enumerate(files):
            self.ftp.cmd_get([name], target_system=min(system, 1),
                             callback=lambda fh, name=name:
                             results.update({name: fh.read()}))
        sent = self.mpstate._master.mav.sent
        self.assertEqual(len(sent), 3)
        for _ in range(20):
            requests, sent[:] = list(sent), []
            for request in requests:
                seq, session, opcode, size = struct.unpack('<HBBB', request[:5])
                if last_reply is not None and last_reply[1]['seq'] == seq + 1:
                    # PX4 repeats its last reply without looking at the request
                    self.ftp.mavlink_packet(reply(last_reply[0], **last_reply[1]))
                    continue
                answer = {'req_opcode': opcode, 'seq': seq + 1}
                if opcode == mavproxy_ftp.OP_OpenFileRO:
                    if opened is not None and not replaces_open_file:
                        answer.update(opcode=mavproxy_ftp.OP_Nack,
                                      payload=bytes([mavproxy_ftp.ERR_NoSessionsAvailable]))
                    else:
                        opened = bytes(request[12:12 + size]).decode()
                        session = 0
                        answer['payload'] = struct.pack('<I', len(files[opened]))
                elif opcode == mavproxy_ftp.OP_BurstReadFile:
                    answer.update(payload=files[opened], burst_complete=1)
                elif opcode == mavproxy_ftp.OP_TerminateSession:
                    opened = None
                last_reply = (session, answer)
                self.ftp.mavlink_packet(reply(session, **answer))
            for worker in self.ftp.workers.values():
                worker.last_op_time = 0
            self.ftp.idle_task()
        self.assertEqual(results, files)
        self.assertEqual(self.ftp.workers, {})

    def test_single_session_server_which_replaces_the_open_file(self):
        self.check_single_session_server(replaces_open_file=True)

    def test_single_session_server_which_refuses_a_second_open(self):
        self.check_single_session_server(replaces_open_file=False)

    def test_server_session_exhaustion_waits_and_retries(self):
        callbacks = []
        self.ftp.cmd_get(['/params'], callback=callbacks.append)
        worker = self.ftp.workers[0]

        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_OpenFileRO,
            opcode=mavproxy_ftp.OP_Nack,
            payload=bytes([mavproxy_ftp.ERR_NoSessionsAvailable])))

        self.assertTrue(worker.session_waiting)
        self.assertEqual(callbacks, [])
        self.assertIs(self.ftp.workers[0], worker)

        self.ftp.ftp_settings.retry_time = 0
        worker.last_op_time = 0
        sent_before = len(self.mpstate._master.mav.sent)
        self.ftp.idle_task()
        self.assertEqual(len(self.mpstate._master.mav.sent), sent_before + 1)
        self.assertEqual(request_session(self.mpstate._master.mav.sent[-1]), 0)
        self.assertEqual(callbacks, [])

    def test_silently_dropped_initial_request_is_retried_idempotently(self):
        self.ftp.cmd_list(['/'])
        worker = self.ftp.workers[0]
        first_packet = self.mpstate._master.mav.sent[-1]
        first_seq = struct.unpack('<H', first_packet[:2])[0]

        # No reply arrives, as happens when ArduPilot's request queue is full.
        worker.last_op_time -= max(
            worker.retry_timeout(), self.ftp.ftp_settings.list_time_timeout) + 0.01
        self.ftp.idle_task()

        retried_packet = self.mpstate._master.mav.sent[-1]
        retried_seq = struct.unpack('<H', retried_packet[:2])[0]
        self.assertEqual(retried_seq, first_seq)
        self.assertEqual(request_session(retried_packet), 0)
        self.assertEqual(worker.request_retries, 1)
        self.assertEqual(len(self.ftp.workers), 1)

    def test_retried_open_recovers_when_cached_ack_was_evicted(self):
        self.ftp.cmd_get(['/remote'], callback=lambda fh: None)
        worker = self.ftp.workers[0]
        worker.last_op_time -= worker.retry_timeout() + 0.01
        self.ftp.idle_task()
        self.assertEqual(worker.request_retries, 1)

        # A shared server reply cache can lose the original ACK to another
        # session. Re-executing OpenFileRO then reports ERR_Fail because this
        # session's descriptor is already open.
        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_OpenFileRO, opcode=mavproxy_ftp.OP_Nack,
            payload=bytes([mavproxy_ftp.ERR_Fail])))

        self.assertIn(0, self.ftp.workers)
        self.assertIsNotNone(worker.fh)
        self.assertEqual(request_opcode(self.mpstate._master.mav.sent[-1]),
                         mavproxy_ftp.OP_BurstReadFile)
        fh = worker.fh
        sent = len(self.mpstate._master.mav.sent)
        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_OpenFileRO, opcode=mavproxy_ftp.OP_Nack,
            payload=bytes([mavproxy_ftp.ERR_Fail]), seq=1))
        self.assertIs(worker.fh, fh)
        self.assertEqual(len(self.mpstate._master.mav.sent), sent)

    def test_retried_create_recovers_when_cached_ack_was_evicted(self):
        self.ftp.cmd_put(['unused', '/remote'], fh=io.BytesIO(b'abc'))
        worker = self.ftp.workers[0]
        worker.last_op_time -= worker.retry_timeout() + 0.01
        self.ftp.idle_task()
        self.assertEqual(worker.request_retries, 1)

        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_CreateFile, opcode=mavproxy_ftp.OP_Nack,
            payload=bytes([mavproxy_ftp.ERR_Fail])))

        self.assertTrue(worker.write_open)
        self.assertEqual(request_opcode(self.mpstate._master.mav.sent[-1]),
                         mavproxy_ftp.OP_WriteFile)
        sent = len(self.mpstate._master.mav.sent)
        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_CreateFile, opcode=mavproxy_ftp.OP_Nack,
            payload=bytes([mavproxy_ftp.ERR_Fail]), seq=1))
        self.assertIn(0, self.ftp.workers)
        self.assertEqual(len(self.mpstate._master.mav.sent), sent)

    def test_initial_open_failure_is_not_treated_as_recovery(self):
        self.ftp.cmd_get(['/remote'], callback=lambda fh: None)
        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_OpenFileRO, opcode=mavproxy_ftp.OP_Nack,
            payload=bytes([mavproxy_ftp.ERR_Fail])))

        self.assertNotIn(0, self.ftp.workers)

    def test_list_with_time_parses_names_from_the_end(self):
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            self.ftp.cmd_list(['/'])
            self.assertEqual(
                request_opcode(self.mpstate._master.mav.sent[-1]),
                mavproxy_ftp.OP_ListDirectoryWithTime)

            self.ftp.mavlink_packet(reply(
                0, mavproxy_ftp.OP_ListDirectoryWithTime,
                payload=b'Ftab\tname\t42\t0\x00Fmalformed\x00'))

        continuation = self.mpstate._master.mav.sent[-1]
        self.assertEqual(request_opcode(continuation),
                         mavproxy_ftp.OP_ListDirectoryWithTime)
        self.assertEqual(struct.unpack('<I', continuation[8:12])[0], 2)
        self.assertIn('tab\tname\t42\t-', output.getvalue())
        self.assertIn('Fmalformed', output.getvalue())
        self.assertTrue(self.ftp.list_time_supported[(1, 1)])

    def test_list_time_nack_falls_back_and_is_cached(self):
        self.ftp.cmd_list(['/'])
        self.assertEqual(request_opcode(self.mpstate._master.mav.sent[-1]),
                         mavproxy_ftp.OP_ListDirectoryWithTime)

        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_ListDirectoryWithTime,
            opcode=mavproxy_ftp.OP_Nack,
            payload=bytes([mavproxy_ftp.ERR_UnknownCommand])))

        fallback = self.mpstate._master.mav.sent[-1]
        self.assertEqual(request_opcode(fallback),
                         mavproxy_ftp.OP_ListDirectory)
        self.assertFalse(self.ftp.list_time_supported[(1, 1)])

        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_ListDirectory,
            opcode=mavproxy_ftp.OP_Nack,
            payload=bytes([mavproxy_ftp.ERR_EndOfFile]), seq=2))
        self.ftp.cmd_list(['/other'])
        self.assertEqual(request_opcode(self.mpstate._master.mav.sent[-1]),
                         mavproxy_ftp.OP_ListDirectory)

    def test_ignored_list_time_opcode_retries_then_falls_back(self):
        self.ftp.ftp_settings.list_retries = 1
        self.ftp.ftp_settings.list_time_timeout = 0
        self.ftp.cmd_list(['/'])
        worker = self.ftp.workers[0]
        first_seq = struct.unpack('<H', self.mpstate._master.mav.sent[-1][:2])[0]

        worker.last_op_time -= max(
            worker.retry_timeout(), self.ftp.ftp_settings.list_time_timeout) + 0.01
        self.ftp.idle_task()
        retry = self.mpstate._master.mav.sent[-1]
        self.assertEqual(request_opcode(retry),
                         mavproxy_ftp.OP_ListDirectoryWithTime)
        self.assertEqual(struct.unpack('<H', retry[:2])[0], first_seq)

        worker.last_op_time -= worker.retry_timeout() + 0.01
        self.ftp.idle_task()
        self.assertEqual(request_opcode(self.mpstate._master.mav.sent[-1]),
                         mavproxy_ftp.OP_ListDirectory)

        # A late reply to the abandoned capability probe must not advance the
        # fallback listing or be interpreted using the wrong entry format.
        sent = len(self.mpstate._master.mav.sent)
        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_ListDirectoryWithTime,
            payload=b'Fold\t1\t0\x00', seq=1))
        self.assertEqual(len(self.mpstate._master.mav.sent), sent)
        self.assertEqual(worker.dir_offset, 0)

    def test_wildcard_uploads_files_to_directory_through_queue(self):
        self.ftp.ftp_settings.max_sessions = 1
        with tempfile.TemporaryDirectory() as directory:
            local = Path(directory)
            (local / 'b.apmod').write_bytes(b'second')
            (local / 'a.apmod').write_bytes(b'first')
            (local / 'ignored.txt').write_bytes(b'ignored')
            (local / 'directory.apmod').mkdir()
            self.ftp.cmd_ftp(['put', str(local / '*.apmod'), 'APM/MODULES'])
            self.assertEqual(len(self.ftp.workers), 1)
            self.assertEqual(len(self.ftp.pending), 1)

            for name, content in [('a.apmod', b'first'), ('b.apmod', b'second')]:
                worker = next(iter(self.ftp.workers.values()))
                create = self.mpstate._master.mav.sent[-1]
                self.assertEqual(request_opcode(create), mavproxy_ftp.OP_CreateFile)
                self.assertEqual(create[12:12 + create[4]],
                                 ('APM/MODULES/' + name).encode('ascii'))
                self.ftp.mavlink_packet(reply(worker.session, mavproxy_ftp.OP_CreateFile))
                write = self.mpstate._master.mav.sent[-1]
                self.assertEqual(request_opcode(write), mavproxy_ftp.OP_WriteFile)
                self.assertEqual(write[12:12 + write[4]], content)
                self.ftp.mavlink_packet(reply(worker.session, mavproxy_ftp.OP_WriteFile, seq=2))
                self.assertTrue(worker.write_closing)
                self.ftp.mavlink_packet(reply(
                    worker.session, mavproxy_ftp.OP_TerminateSession,
                    seq=(worker.last_op.seq + 1) % 256))
                self.assertTrue(worker.done)
                self.assertNotIn(worker.session, self.ftp.workers)

            self.assertFalse(self.ftp.workers)
            self.assertFalse(self.ftp.pending)

    def test_single_wildcard_match_still_uses_directory(self):
        with tempfile.TemporaryDirectory() as directory:
            local = Path(directory)
            (local / 'module.apmod').write_bytes(b'module')
            for destination, remote in [(['APM/MODULES'], 'APM/MODULES/module.apmod'),
                                        (['APM/MODULES/'], 'APM/MODULES/module.apmod'),
                                        (['/'], '/module.apmod'),
                                        ([], 'module.apmod')]:
                with self.subTest(destination=destination):
                    self.ftp.cmd_put([str(local / '*.apmod')] + destination)
                    worker = next(iter(self.ftp.workers.values()))
                    self.assertEqual(worker.filename, remote)
                    self.ftp.cmd_cancel()

    def test_wildcard_without_matching_files_starts_no_upload(self):
        with tempfile.TemporaryDirectory() as directory:
            local = Path(directory)
            (local / 'directory.apmod').mkdir()
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                self.ftp.cmd_put([str(local / '*.apmod'), 'APM/MODULES'])
            self.assertIn('no files matching', output.getvalue())
            self.assertFalse(self.mpstate._master.mav.sent)
            self.assertFalse(self.ftp.workers)
            self.assertFalse(self.ftp.pending)

    def test_wildcard_duplicate_basenames_rejected_before_upload(self):
        with tempfile.TemporaryDirectory() as directory:
            local = Path(directory)
            for subdir in ['first', 'second']:
                (local / subdir).mkdir()
                (local / subdir / 'module.apmod').write_bytes(b'module')
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                self.ftp.cmd_put([str(local / '*' / '*.apmod'), 'APM/MODULES'])
            self.assertIn('duplicate names', output.getvalue())
            self.assertFalse(self.mpstate._master.mav.sent)
            self.assertFalse(self.ftp.workers)
            self.assertFalse(self.ftp.pending)

    def test_upload_with_file_handle_does_not_expand_wildcard(self):
        completed = []
        self.ftp.cmd_put(['*.apmod', '/remote'], fh=io.BytesIO(b'module'),
                         callback=completed.append)
        worker = next(iter(self.ftp.workers.values()))
        self.assertEqual(worker.filename, '/remote')
        self.ftp.cmd_cancel()
        self.assertEqual(completed, [None])

    def test_upload_uses_baseline_create_and_per_block_acks(self):
        self.ftp.ftp_settings.write_size = 2
        self.ftp.ftp_settings.write_qsize = 4
        completed = []
        self.ftp.cmd_put(['unused', '/remote'], fh=io.BytesIO(b'abcdefgh'),
                         callback=completed.append)

        create = self.mpstate._master.mav.sent[0]
        self.assertEqual(create[6], 0)
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_CreateFile))
        worker = self.ftp.workers[0]
        self.assertEqual(worker.write_pending, 4)

        for seq, offset in enumerate(range(0, 8, 2), start=2):
            self.ftp.mavlink_packet(reply(
                0, mavproxy_ftp.OP_WriteFile, offset=offset, seq=seq))

        self.assertEqual(completed, [])
        self.assertIn(0, self.ftp.workers)
        self.assertEqual(worker.last_op.opcode, mavproxy_ftp.OP_TerminateSession)
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_TerminateSession,
                                      seq=(worker.last_op.seq + 1) % 256))
        self.assertEqual(completed, [8])
        self.assertNotIn(0, self.ftp.workers)

    def test_create_reply_payload_does_not_negotiate_extensions(self):
        self.ftp.ftp_settings.write_size = 2
        self.ftp.ftp_settings.write_qsize = 3
        self.ftp.cmd_put(['unused', '/remote'],
                         fh=io.BytesIO(b'abcdefghijkl'))
        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_CreateFile, payload=b'MFQ1\x40\x08'))
        worker = self.ftp.workers[0]
        self.assertEqual(worker.write_qsize, 3)
        self.assertEqual(worker.write_pending, 3)

    def begin_upload_close(self, completed, data=b'abc'):
        self.ftp.cmd_put(['unused', '/remote'], fh=io.BytesIO(data), callback=completed.append)
        worker = next(iter(self.ftp.workers.values()))
        self.ftp.mavlink_packet(reply(worker.session, mavproxy_ftp.OP_CreateFile))
        if data:
            self.ftp.mavlink_packet(reply(worker.session, mavproxy_ftp.OP_WriteFile, seq=2))
        self.assertTrue(worker.write_closing)
        self.assertFalse(completed)
        return worker

    def test_upload_close_rejection_is_a_failure(self):
        completed = []
        worker = self.begin_upload_close(completed)
        self.ftp.mavlink_packet(reply(worker.session, mavproxy_ftp.OP_TerminateSession,
                                      opcode=mavproxy_ftp.OP_Nack,
                                      payload=bytes([mavproxy_ftp.ERR_Fail]),
                                      seq=(worker.last_op.seq + 1) % 256))
        self.assertEqual(completed, [None])
        self.assertFalse(self.ftp.workers)

    def test_close_retry_preserves_sequence_and_ignores_late_write_ack(self):
        completed = []
        worker = self.begin_upload_close(completed)
        seq = worker.last_op.seq
        sent = len(self.mpstate._master.mav.sent)
        self.ftp.mavlink_packet(reply(worker.session, mavproxy_ftp.OP_WriteFile, seq=2))
        self.assertEqual(len(self.mpstate._master.mav.sent), sent)
        worker.last_op_time -= worker.retry_timeout() + 0.01
        self.ftp.idle_task()
        self.assertEqual(worker.last_op.seq, seq)
        self.assertEqual(worker.request_retries, 1)
        self.ftp.mavlink_packet(reply(worker.session, mavproxy_ftp.OP_TerminateSession,
                                      seq=(seq + 1) % 256))
        self.assertEqual(completed, [3])
        self.assertFalse(self.ftp.workers)

    def test_close_timeout_and_cancel_report_failure_once(self):
        for cancel in (False, True):
            completed = []
            worker = self.begin_upload_close(completed)
            if cancel:
                self.ftp.cmd_cancel()
            else:
                for _ in range(11):
                    worker.last_op_time -= worker.retry_timeout() + 0.01
                    self.ftp.idle_task()
            self.assertEqual(completed, [None])
            self.assertFalse(self.ftp.workers)

    def test_empty_upload_waits_for_close_ack(self):
        completed = []
        worker = self.begin_upload_close(completed, b'')
        self.ftp.mavlink_packet(reply(worker.session, mavproxy_ftp.OP_TerminateSession,
                                      seq=(worker.last_op.seq + 1) % 256))
        self.assertEqual(completed, [0])

    def test_upload_waits_for_create_reply(self):
        self.ftp.cmd_put(['unused', '/remote'], fh=io.BytesIO(b'abc'))
        worker = self.ftp.workers[0]
        self.assertEqual(worker.write_qsize, 5)

        # A delayed or lost CreateFile must not let idle processing send file
        # data before the remote file exists.
        sent = len(self.mpstate._master.mav.sent)
        for _ in range(10):
            worker.idle_task()
        self.assertEqual(len(self.mpstate._master.mav.sent), sent)

        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_CreateFile))
        self.assertTrue(worker.write_open)
        self.assertGreater(len(self.mpstate._master.mav.sent), sent)

    def test_write_ack_does_not_cover_earlier_gap(self):
        self.ftp.ftp_settings.write_size = 2
        self.ftp.ftp_settings.write_qsize = 6
        self.ftp.cmd_put(['unused', '/remote'],
                         fh=io.BytesIO(b'abcdefghijkl'))
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_CreateFile))
        worker = self.ftp.workers[0]

        # The server received only block 3.  An ACK jump must make blocks 0-2
        # sendable again without treating them as successfully written.
        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_WriteFile, offset=6, seq=5))

        self.assertEqual(worker.write_list, {0, 1, 2, 4, 5})
        self.assertEqual(worker.write_acked_bytes, 2)

    def test_packet_loss_uses_actual_link_directions(self):
        self.ftp.ftp_settings.pkt_loss_tx = 100
        self.ftp.cmd_list(['/'])
        worker = self.ftp.workers[0]

        # TX loss makes the request invisible to the transport while keeping
        # enough protocol state to retry it.
        self.assertEqual(self.mpstate._master.mav.sent, [])
        self.assertEqual(worker.seq, 1)
        self.ftp.ftp_settings.pkt_loss_tx = 0
        worker.last_op_time -= max(
            worker.retry_timeout(), self.ftp.ftp_settings.list_time_timeout) + 0.01
        self.ftp.idle_task()
        self.assertEqual(len(self.mpstate._master.mav.sent), 1)

        # RX loss must likewise be invisible to the worker.
        eof = reply(0, mavproxy_ftp.OP_ListDirectoryWithTime,
                    opcode=mavproxy_ftp.OP_Nack,
                    payload=bytes([mavproxy_ftp.ERR_EndOfFile]))
        self.ftp.ftp_settings.pkt_loss_rx = 100
        self.ftp.mavlink_packet(eof)
        self.assertIn(0, self.ftp.workers)
        self.ftp.ftp_settings.pkt_loss_rx = 0
        self.ftp.mavlink_packet(eof)
        self.assertNotIn(0, self.ftp.workers)

    def test_packet_lag_is_nonblocking_and_bidirectional(self):
        self.ftp.ftp_settings.pkt_lag_tx = 100
        self.ftp.cmd_list(['/'])
        self.assertEqual(self.mpstate._master.mav.sent, [])
        self.assertEqual(len(self.ftp.tx_delay_queue), 1)

        deadline, sequence, worker, args = self.ftp.tx_delay_queue[0]
        self.ftp.tx_delay_queue[0] = (time.monotonic() - 1,
                                      sequence, worker, args)
        self.ftp.idle_task()
        self.assertEqual(len(self.mpstate._master.mav.sent), 1)

        self.ftp.ftp_settings.pkt_lag_rx = 100
        eof = reply(0, mavproxy_ftp.OP_ListDirectoryWithTime,
                    opcode=mavproxy_ftp.OP_Nack,
                    payload=bytes([mavproxy_ftp.ERR_EndOfFile]))
        self.ftp.mavlink_packet(eof)
        self.assertIn(0, self.ftp.workers)
        self.assertEqual(len(self.ftp.rx_delay_queue), 1)

        deadline, sequence, worker, message = self.ftp.rx_delay_queue[0]
        self.ftp.rx_delay_queue[0] = (time.monotonic() - 1,
                                      sequence, worker, message)
        self.ftp.idle_task()
        self.assertNotIn(0, self.ftp.workers)

    def test_cancel_discards_delayed_writes_but_sends_termination(self):
        self.ftp.ftp_settings.pkt_lag_tx = 100
        self.ftp.cmd_put(['unused', '/remote'], fh=io.BytesIO(b'abcdefgh'))

        # Deliver CreateFile and let its ACK queue the upload writes.
        deadline, sequence, worker, args = self.ftp.tx_delay_queue[0]
        self.ftp.tx_delay_queue[0] = (
            time.monotonic() - 1, sequence, worker, args)
        self.ftp.idle_task()
        self.ftp.mavlink_packet(reply(0, mavproxy_ftp.OP_CreateFile))
        self.assertTrue(any(
            payload[3] == mavproxy_ftp.OP_WriteFile
            for _, _, _, queued_args in self.ftp.tx_delay_queue
            for payload in queued_args[-1]))

        self.ftp.cmd_cancel()
        self.assertEqual(len(self.ftp.tx_delay_queue), 1)
        deadline, sequence, worker, args = self.ftp.tx_delay_queue[0]
        self.assertTrue(all(payload[3] == mavproxy_ftp.OP_TerminateSession
                            for payload in args[-1]))
        self.ftp.tx_delay_queue[0] = (
            time.monotonic() - 1, sequence, worker, args)
        self.ftp.idle_task()

        opcodes = [request_opcode(packet)
                   for packet in self.mpstate._master.mav.sent]
        self.assertEqual(opcodes, [mavproxy_ftp.OP_CreateFile,
                                   mavproxy_ftp.OP_TerminateSession])

    def test_retired_session_ids_are_quarantined(self):
        self.ftp.retired_sessions[0] = (
            time.monotonic() + mavproxy_ftp.SESSION_REUSE_DELAY)
        self.ftp.next_session = 0
        self.assertEqual(self.ftp._allocate_session(), 1)

        self.ftp.retired_sessions[0] = time.monotonic() - 1
        self.ftp.next_session = 0
        self.assertEqual(self.ftp._allocate_session(), 0)

    def test_network_batches_stay_below_mtu(self):
        link = FakeLink(socket.SOCK_DGRAM)
        master = types.SimpleNamespace(mav=FakeBatchMAV(link))
        payloads = [bytes([i]) * 251 for i in range(16)]

        self.ftp._transmit_payloads(master, 0, 1, 1, payloads)

        expected = b''.join(b'F' + payload for payload in payloads)
        self.assertEqual(b''.join(link.writes), expected)
        self.assertGreater(len(link.writes), 1)
        self.assertTrue(all(len(write) <= mavproxy_ftp.MAX_NETWORK_BATCH
                            for write in link.writes))

    def test_serial_batch_remains_one_write(self):
        link = FakeLink()
        master = types.SimpleNamespace(mav=FakeBatchMAV(link))
        payloads = [b'x' * 251 for _ in range(16)]

        self.ftp._transmit_payloads(master, 0, 1, 1, payloads)

        self.assertEqual(len(link.writes), 1)

    def test_tcp_batches_use_complete_writes(self):
        link = FakeLink()
        link.port = FakeStreamPort()
        master = types.SimpleNamespace(mav=FakeBatchMAV(link))
        payloads = [b'x' * 251 for _ in range(16)]

        self.ftp._transmit_payloads(master, 0, 1, 1, payloads)

        self.assertEqual(link.writes, [])
        self.assertGreater(len(link.port.writes), 1)
        self.assertTrue(all(len(write) <= mavproxy_ftp.MAX_NETWORK_BATCH
                            for write in link.port.writes))

    def test_loss_seed_replays_variable_lag(self):
        other = mavproxy_ftp.FTPModule(FakeMPState())
        for ftp in (self.ftp, other):
            ftp.ftp_settings.loss_seed = 1234
            ftp.ftp_settings.pkt_lag_tx = 100
            ftp.ftp_settings.pkt_lag_jitter_tx = 500
            # packet_lost initialises the private deterministic generator even
            # when the configured loss percentage is zero.
            ftp.packet_lost('TX')

        first = [self.ftp.packet_delay('TX') for _ in range(10)]
        second = [other.packet_delay('TX') for _ in range(10)]
        self.assertEqual(first, second)
        self.assertTrue(all(0.1 <= delay <= 0.6 for delay in first))

    def test_delayed_reply_raises_retransmission_timeout(self):
        self.ftp.cmd_get(['/remote'], callback=lambda fh: None)
        worker = self.ftp.workers[0]
        request_seq = worker.last_op.seq
        worker.send_times[request_seq] -= 2.0

        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_OpenFileRO, payload=struct.pack('<I', 10)))

        self.assertTrue(worker.rtt_valid)
        self.assertGreater(worker.retry_timeout(), 5.0)
        sent = len(self.mpstate._master.mav.sent)
        worker.last_burst_read -= 1.0
        self.ftp.idle_task()
        self.assertEqual(len(self.mpstate._master.mav.sent), sent)

    def test_gap_reads_use_bounded_parallel_window(self):
        self.ftp.ftp_settings.max_backlog = 2
        self.ftp.cmd_get(['/remote'], callback=lambda fh: None)
        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_OpenFileRO, payload=struct.pack('<I', 1000)))
        worker = self.ftp.workers[0]
        worker.read_gaps = [(0, 100), (100, 100), (200, 100)]
        worker.read_gap_times = {gap: 0 for gap in worker.read_gaps}

        sent = len(self.mpstate._master.mav.sent)
        worker.check_read_send()
        self.assertEqual(worker.backlog, 2)
        self.assertEqual(len(self.mpstate._master.mav.sent), sent + 2)

        for gap in worker.read_gaps[:2]:
            worker.read_gap_times[gap] -= worker.retry_timeout() + 0.01
        worker.check_read_send()
        self.assertEqual(worker.backlog, 2)
        self.assertEqual(len(self.mpstate._master.mav.sent), sent + 4)

    def test_burst_filling_inflight_gaps_releases_read_window(self):
        self.ftp.ftp_settings.max_backlog = 2
        self.ftp.cmd_get(['/remote'], callback=lambda fh: None)
        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_OpenFileRO, payload=struct.pack('<I', 1000)))
        worker = self.ftp.workers[0]
        worker.fh.seek(300)
        worker.read_gaps = [(0, 100), (100, 100), (200, 100)]
        now = time.time()
        worker.read_gap_times = {
            (0, 100): now,
            (100, 100): now,
            (200, 100): 0,
        }
        worker.backlog = 2

        # Late burst packets can fill gaps for which OP_ReadFile requests are
        # already outstanding. Each must release its slot immediately.
        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_BurstReadFile, payload=b'a' * 100,
            offset=0, seq=3))
        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_BurstReadFile, payload=b'b' * 100,
            offset=100, seq=4))
        self.assertEqual(worker.backlog, 0)
        self.assertEqual(worker.read_gaps, [(200, 100)])

        sent = len(self.mpstate._master.mav.sent)
        worker.check_read_send()
        self.assertEqual(worker.backlog, 1)
        self.assertEqual(len(self.mpstate._master.mav.sent), sent + 1)

        # A delayed short reply for a gap already filled by burst data is a
        # duplicate, not evidence that the remote file changed.
        self.ftp.mavlink_packet(reply(
            0, mavproxy_ftp.OP_ReadFile, payload=b'a' * 100,
            offset=0, seq=5))
        self.assertIn(0, self.ftp.workers)


if __name__ == '__main__':
    unittest.main()
