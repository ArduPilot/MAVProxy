'''tests for the MAVLink events module'''

import importlib.util
import io
import json
import lzma
from pathlib import Path
import tempfile
import time
import types
import unittest


# load the worktree file explicitly, as test_mavproxy_ftp.py does
EVENT_MODULE_PATH = (Path(__file__).resolve().parents[1] /
                     'MAVProxy/modules/mavproxy_event.py')
EVENT_SPEC = importlib.util.spec_from_file_location(
    'mavproxy_event_under_test', EVENT_MODULE_PATH)
mavproxy_event = importlib.util.module_from_spec(EVENT_SPEC)
EVENT_SPEC.loader.exec_module(mavproxy_event)

RESET = mavproxy_event.MAV_EVENT_CURRENT_SEQUENCE_FLAGS_RESET


def event_msg(sequence, event_id=0x01000001, time_boot_ms=1000, log_levels=0x55,
              arguments=None, sysid=1, compid=1, destination_system=0, destination_component=0):
    arguments = list(arguments or [])
    return types.SimpleNamespace(
        sequence=sequence, id=event_id, event_time_boot_ms=time_boot_ms,
        log_levels=log_levels, arguments=arguments + [0] * (40 - len(arguments)),
        destination_system=destination_system, destination_component=destination_component,
        get_type=lambda: 'EVENT',
        get_srcSystem=lambda: sysid, get_srcComponent=lambda: compid)


class Recorder:
    def __init__(self):
        self.requests = []
        self.lost = []

    def sequence(self):
        return mavproxy_event.ReceiveSequence(
            lambda first, last: self.requests.append((first, last)),
            self.lost.append)


def seqs(events):
    return [m.sequence for m in events]


class ReceiveSequenceTest(unittest.TestCase):
    def setUp(self):
        self.rec = Recorder()
        self.seq = self.rec.sequence()

    def test_in_order(self):
        for s in range(5, 9):
            self.assertEqual(seqs(self.seq.handle_event(event_msg(s), 0)), [s])
        self.assertEqual(self.rec.requests, [])

    def test_duplicate_dropped(self):
        self.seq.handle_event(event_msg(5), 0)
        self.seq.handle_event(event_msg(6), 0)
        self.assertEqual(self.seq.handle_event(event_msg(5), 0), [])
        self.assertEqual(self.seq.handle_event(event_msg(6), 0), [])

    def test_gap_requested_and_filled_in_order(self):
        self.seq.handle_event(event_msg(5), 0)
        self.assertEqual(self.seq.handle_event(event_msg(9), 0), [])
        self.assertEqual(self.rec.requests, [(6, 8)])
        self.assertEqual(seqs(self.seq.handle_event(event_msg(6), 0)), [6])
        # 7 and 8 are still on their way; not asked for again yet
        self.assertEqual(self.rec.requests, [(6, 8)])
        self.assertEqual(self.seq.update(mavproxy_event.REQUEST_TIMEOUT), [])
        self.assertEqual(self.rec.requests, [(6, 8), (7, 8)])
        self.assertEqual(seqs(self.seq.handle_event(event_msg(7), 0)), [7])
        self.assertEqual(seqs(self.seq.handle_event(event_msg(8), 0)), [8, 9])
        self.assertEqual(self.seq.requested, None)

    def test_wraparound(self):
        self.seq.handle_event(event_msg(65534), 0)
        self.assertEqual(seqs(self.seq.handle_event(event_msg(65535), 0)), [65535])
        self.assertEqual(seqs(self.seq.handle_event(event_msg(0), 0)), [0])
        self.assertEqual(self.seq.handle_event(event_msg(2), 0), [])
        self.assertEqual(self.rec.requests, [(1, 1)])

    def test_unavailable_events_skipped(self):
        self.seq.handle_event(event_msg(5), 0)
        self.seq.handle_event(event_msg(10), 0)
        self.assertEqual(self.rec.requests, [(6, 9)])
        # the sender only has events from 8
        self.assertEqual(self.seq.handle_error(6, 8, 0), [])
        self.assertEqual(self.rec.lost, [2])
        self.assertEqual(self.rec.requests, [(6, 9), (8, 9)])
        self.assertEqual(seqs(self.seq.handle_event(event_msg(8), 0)), [8])
        self.assertEqual(seqs(self.seq.handle_event(event_msg(9), 0)), [9, 10])

    def test_error_for_other_sequence_ignored(self):
        self.seq.handle_event(event_msg(5), 0)
        self.seq.handle_event(event_msg(10), 0)
        self.assertEqual(self.seq.handle_error(3, 8, 0), [])
        self.assertEqual(self.rec.lost, [])

    def test_request_repeated_then_abandoned(self):
        self.seq.handle_event(event_msg(5), 0)
        self.seq.handle_event(event_msg(8), 0)
        now = 0
        for i in range(mavproxy_event.REQUEST_TRIES - 1):
            now += mavproxy_event.REQUEST_TIMEOUT
            self.assertEqual(self.seq.update(now), [])
        self.assertEqual(self.rec.requests, [(6, 7)] * mavproxy_event.REQUEST_TRIES)
        now += mavproxy_event.REQUEST_TIMEOUT
        self.assertEqual(seqs(self.seq.update(now)), [8])
        self.assertEqual(self.rec.lost, [2])
        self.assertEqual(self.seq.update(now + 10), [])

    def test_current_sequence_shows_missed_latest_event(self):
        self.seq.handle_event(event_msg(5), 0)
        self.seq.handle_current_sequence(5, 0, 0)
        self.assertEqual(self.rec.requests, [])
        self.seq.handle_current_sequence(7, 0, 0)
        self.assertEqual(self.rec.requests, [(6, 7)])
        self.assertEqual(seqs(self.seq.handle_event(event_msg(6), 0)), [6])
        self.assertEqual(seqs(self.seq.handle_event(event_msg(7), 0)), [7])
        self.assertEqual(self.seq.requested, None)

    def test_current_sequence_first(self):
        self.seq.handle_current_sequence(41, 0, 0)
        self.assertEqual(seqs(self.seq.handle_event(event_msg(42), 0)), [42])
        self.assertEqual(self.rec.requests, [])

    def test_reset_flag(self):
        self.seq.handle_event(event_msg(40), 0)
        # the sender rebooted and has sent no events yet
        self.seq.handle_current_sequence(65535, RESET, 0)
        self.assertEqual(seqs(self.seq.handle_event(event_msg(0, time_boot_ms=500), 0)), [0])

    def test_reset_flag_when_in_step_changes_nothing(self):
        self.seq.handle_event(event_msg(5), 0)
        self.seq.handle_event(event_msg(7), 0)
        self.seq.handle_current_sequence(7, RESET, 0)
        self.assertEqual(seqs(self.seq.handle_event(event_msg(6), 0)), [6, 7])

    def test_reboot_detected_from_timestamps(self):
        self.seq.handle_event(event_msg(40, time_boot_ms=60000), 0)
        self.assertEqual(seqs(self.seq.handle_event(event_msg(0, time_boot_ms=2000), 0)), [0])

    def test_resent_event_does_not_reset(self):
        # a component which sends nothing else with a time since boot
        self.seq.handle_event(event_msg(40, time_boot_ms=60000), 0)
        self.seq.handle_event(event_msg(41, time_boot_ms=75000), 0)
        # 40 re-sent for another GCS
        self.assertEqual(self.seq.handle_event(event_msg(40, time_boot_ms=60000), 0), [])
        self.assertEqual(self.seq.expected, 42)
        self.assertEqual(self.rec.requests, [])

    def test_unavailable_events_skipped_past_held_event(self):
        self.seq.handle_event(event_msg(5), 0)
        self.seq.handle_event(event_msg(10), 0)
        # the sender's oldest event is after the one we hold
        self.assertEqual(seqs(self.seq.handle_error(6, 12, 0)), [10])
        self.assertEqual(self.rec.lost, [5])
        self.assertEqual(self.seq.expected, 12)
        self.assertEqual(self.seq.requested, None)
        self.assertEqual(seqs(self.seq.handle_event(event_msg(12), 0)), [12])

    def give_up_on(self, first, last):
        '''receive the events either side of first..last, and give up on
        them'''
        self.seq.handle_event(event_msg((first - 1) & 0xFFFF, time_boot_ms=60000), 0)
        self.seq.handle_event(event_msg((last + 1) & 0xFFFF, time_boot_ms=60100), 0)
        now = 0
        for i in range(mavproxy_event.REQUEST_TRIES):
            now += mavproxy_event.REQUEST_TIMEOUT
            self.seq.update(now)
        self.assertEqual(self.rec.lost, [last - first + 1])
        return now

    def test_given_up_number_not_hidden_after_reboot(self):
        now = self.give_up_on(6, 7)
        self.seq.reboot(now)
        self.assertEqual(seqs(self.seq.handle_event(event_msg(6, time_boot_ms=500), now)), [6])

    def test_given_up_number_not_hidden_before_reboot_noticed(self):
        self.seq.reboots_from_boot_time = True
        now = self.give_up_on(6, 7)
        # from after a reboot not yet noticed
        self.assertEqual(self.seq.handle_event(event_msg(6, time_boot_ms=500), now), [])
        self.assertEqual(seqs(self.seq.reboot(now)), [6])

    def test_held_events_replayed_in_time_order(self):
        self.seq.reboots_from_boot_time = True
        self.seq.handle_event(event_msg(40, time_boot_ms=60000), 0)
        # from after a reboot not yet noticed, arriving out of order
        self.seq.handle_event(event_msg(1, time_boot_ms=2450), 0)
        self.seq.handle_event(event_msg(0, time_boot_ms=2400), 0)
        self.assertEqual(seqs(self.seq.reboot(0)), [0, 1])

    def test_old_copy_held_before_reboot_not_replayed(self):
        self.seq.reboots_from_boot_time = True
        self.seq.handle_event(event_msg(40, time_boot_ms=60000), 0)
        # 39 re-sent for another GCS just before the reboot
        self.seq.handle_event(event_msg(39, time_boot_ms=59000), 0)
        self.seq.handle_event(event_msg(0, time_boot_ms=2400), 0)
        self.assertEqual(seqs(self.seq.reboot(0, 3000)), [0])

    def test_reset_to_first_sequence_from_upper_half(self):
        self.seq.handle_event(event_msg(40000), 0)
        self.seq.handle_current_sequence(65535, RESET, 0)
        self.assertEqual(seqs(self.seq.handle_event(event_msg(0, time_boot_ms=500), 0)), [0])
        self.assertEqual(self.rec.requests, [])

    def test_reset_flag_from_late_link_ignored_when_boot_time_known(self):
        self.seq.reboots_from_boot_time = True
        for s in range(4):
            self.seq.handle_event(event_msg(s), 0)
        # a second link's first message, behind the first link
        self.seq.handle_current_sequence(1, RESET, 0)
        self.seq.handle_current_sequence(3, 0, 0)
        self.assertEqual(self.seq.expected, 4)
        self.assertEqual(self.rec.requests, [])

    def test_reset_flag_confirmed_by_following_event_when_boot_time_known(self):
        # a reboot whose clock is not seen going back far enough
        self.seq.reboots_from_boot_time = True
        for s in range(4):
            self.seq.handle_event(event_msg(s, time_boot_ms=1000 + s), 0)
        self.assertEqual(self.seq.handle_current_sequence(65535, RESET, 0), [])
        self.assertEqual(seqs(self.seq.handle_event(event_msg(0, time_boot_ms=200), 0)), [0])
        self.assertEqual(seqs(self.seq.handle_event(event_msg(1, time_boot_ms=300), 0)), [1])
        self.assertEqual(self.rec.requests, [])
        self.assertEqual(self.rec.lost, [])

    def test_reset_flag_confirmed_by_held_event_when_boot_time_known(self):
        self.seq.reboots_from_boot_time = True
        for s in range(4):
            self.seq.handle_event(event_msg(s, time_boot_ms=1000 + s), 0)
        self.seq.handle_event(event_msg(0, time_boot_ms=200), 0)
        self.assertEqual(seqs(self.seq.handle_current_sequence(0, RESET, 0)), [0])

    def test_reset_to_first_sequence_from_upper_half_when_boot_time_known(self):
        self.seq.reboots_from_boot_time = True
        self.seq.handle_event(event_msg(40000), 0)
        self.seq.handle_current_sequence(65535, RESET, 0)
        self.assertEqual(self.rec.requests, [])
        self.assertEqual(seqs(self.seq.handle_event(event_msg(0, time_boot_ms=500), 0)), [0])
        self.assertEqual(self.rec.requests, [])

    def test_new_event_after_late_link_reset_is_not_a_restart(self):
        self.seq.reboots_from_boot_time = True
        for s in range(4):
            self.seq.handle_event(event_msg(s), 0)
        self.seq.handle_current_sequence(1, RESET, 0)
        self.assertEqual(seqs(self.seq.handle_event(event_msg(4, time_boot_ms=1100), 0)), [4])
        self.assertEqual(self.seq.expected, 5)

    def test_copies_from_this_boot_asked_for_again_are_not_lost(self):
        # events from a new boot ran past the old expected number before
        # the reboot was noticed
        self.seq.reboots_from_boot_time = True
        for s in range(3):
            self.seq.handle_event(event_msg(s, time_boot_ms=1000 + s * 100), 0)
        self.seq.clock_ms = 2000
        for s in range(3):
            self.seq.handle_event(event_msg(s, time_boot_ms=100 + s * 100), 0)
        for s in (3, 4):
            self.seq.handle_event(event_msg(s, time_boot_ms=100 + s * 100), 0)
        self.seq.clock_ms = 600
        self.assertEqual(seqs(self.seq.reboot(0, 600)), [0, 1, 2])
        self.seq.handle_current_sequence(4, 0, 0)
        for s in (3, 4):
            self.seq.handle_event(event_msg(s, time_boot_ms=100 + s * 100), 0)
        self.assertEqual(self.seq.expected, 5)
        self.assertEqual(self.seq.requested, None)
        self.assertEqual(self.rec.lost, [])

    def test_copy_from_before_reboot_does_not_advance(self):
        self.seq.reboots_from_boot_time = True
        self.seq.handle_event(event_msg(5, time_boot_ms=59000), 0)
        self.seq.clock_ms = 2000
        self.seq.reboot(0, 2000)
        self.seq.handle_current_sequence(4, 0, 0)
        # a copy of the last boot's 5, then this boot's
        self.assertEqual(self.seq.handle_event(event_msg(5, time_boot_ms=59000), 0), [])
        self.assertEqual(seqs(self.seq.handle_event(event_msg(5, time_boot_ms=1500), 0)), [5])

    def test_event_held_ahead_replayed_on_reboot(self):
        self.seq.reboots_from_boot_time = True
        for s in range(3):
            self.seq.handle_event(event_msg(s, time_boot_ms=1000 + s * 100), 0)
        # from a new boot, ahead of the old expected number
        self.seq.handle_event(event_msg(5, time_boot_ms=900), 0)
        self.assertEqual(seqs(self.seq.reboot(0, 1500)), [5])

    def test_event_stamped_just_after_confirmation_replayed(self):
        self.seq.reboots_from_boot_time = True
        self.seq.handle_event(event_msg(40, time_boot_ms=60000), 0)
        self.seq.handle_event(event_msg(0, time_boot_ms=2600), 0)
        self.assertEqual(seqs(self.seq.reboot(0, 2500)), [0])

    def test_events_in_same_millisecond_replayed_in_order(self):
        self.seq.reboots_from_boot_time = True
        self.seq.handle_event(event_msg(40, time_boot_ms=60000), 0)
        self.seq.handle_event(event_msg(1, time_boot_ms=2400), 0)
        self.seq.handle_event(event_msg(0, time_boot_ms=2400), 0)
        self.assertEqual(seqs(self.seq.reboot(0, 2500)), [0, 1])

    def test_older_current_sequence_keeps_request(self):
        self.seq.handle_event(event_msg(5), 0)
        self.seq.handle_current_sequence(8, 0, 0)
        # from a lagging link
        self.seq.handle_current_sequence(6, 0, 0)
        self.assertEqual(self.seq.requested, (6, 8))

    def test_old_event_ignored_when_boot_time_known(self):
        self.seq.reboots_from_boot_time = True
        self.seq.handle_event(event_msg(40, time_boot_ms=60000), 0)
        # re-sent for another GCS, or answering a request already given up on
        self.assertEqual(self.seq.handle_event(event_msg(38, time_boot_ms=2000), 0), [])
        self.assertEqual(seqs(self.seq.handle_event(event_msg(41, time_boot_ms=61000), 0)), [41])
        self.assertEqual(self.rec.requests, [])


class FormatTest(unittest.TestCase):
    COMPONENT = {
        "enums": {
            "mode_t": {"type": "uint8_t", "entries": {
                "1": {"name": "one", "description": "One"},
            }},
            "bits_t": {"type": "uint8_t", "is_bitfield": True, "entries": {
                "1": {"name": "a", "description": "A"},
                "4": {"name": "c", "description": "C"},
            }},
        },
    }

    def values(self, types, arguments):
        event = {"arguments": [{"type": t, "name": "x"} for t in types]}
        return mavproxy_event.argument_values(self.COMPONENT, event, arguments)

    def test_basic_and_enum_arguments(self):
        self.assertEqual(self.values(["uint8_t", "mode_t", "mode_t", "int16_t"], [7, 1, 3, 0xfe, 0xff]),
                         [7, "One", "(unknown: 3)", -2])

    def test_bitfield_argument(self):
        self.assertEqual(self.values(["bits_t"], [5]), ["A | C"])
        self.assertEqual(self.values(["bits_t"], [0]), ["none"])

    def test_format_message(self):
        fmt = mavproxy_event.format_message
        self.assertEqual(fmt("mode {1} failed", ["Loiter"]), "mode Loiter failed")
        self.assertEqual(fmt("alt {1:.1m}", [1.25]), "alt 1.2")
        self.assertEqual(fmt("check <param>FENCE_ENABLE</param>", []), "check FENCE_ENABLE")
        self.assertEqual(fmt("x {2} < 5", [1]), "x {2} < 5")


EVENTS_METADATA = {
    "version": 2,
    "components": {
        "1": {
            "namespace": "ardupilot",
            "enums": {},
            "event_groups": {"default": {"events": {
                "10": {"name": "fence_enable", "message": "Fence enabled"},
                "65546": {"name": "error_flight_mode", "message": "Failed to change to mode {1}",
                          "description": "The argument is the mode number",
                          "arguments": [{"type": "uint8_t", "name": "mode"}]},
            }}},
        },
    },
}
OTHER_METADATA = {
    "version": 2,
    "components": {"1": {"event_groups": {"default": {"events": {
        "10": {"name": "other", "message": "Other component event"},
    }}}}},
}


def files_for(events_metadata, events_path="@ROMFS/events.json.xz"):
    events = lzma.compress(json.dumps(events_metadata).encode(), format=lzma.FORMAT_XZ)
    general = json.dumps({"version": 1, "metadataTypes": [
        {"type": 4, "uri": "mftp://" + events_path, "fileCrc": mavproxy_event.metadata_crc(events)}]}).encode()
    return {"@SYS/general_metadata.json": general, events_path: events}


class FakeFTP:
    def __init__(self):
        # files keyed by (sysid, compid) and path
        self.files = {}
        self.gets = []
        self.pending = []

    def cmd_get(self, args, callback=None, callback_progress=None,
                target_system=None, target_component=None, max_size=None):
        self.gets.append((target_system, target_component, args[0]))
        contents = self.files.get((target_system, target_component), {}).get(args[0])
        self.pending.append((callback, None if contents is None else io.BytesIO(contents)))

    def complete(self):
        pending = self.pending
        self.pending = []
        for (callback, fh) in pending:
            callback(fh)


class FakeMAV:
    def __init__(self):
        self.sent = []

    def request_event_send(self, *args):
        self.sent.append(('REQUEST_EVENT',) + args)

    def command_long_send(self, target_system, target_component, command, confirmation, *params):
        self.sent.append(('COMMAND_LONG', target_system, target_component, command, params[0]))


class FakeConsole:
    def __init__(self):
        self.lines = []

    def writeln(self, text, fg='black', bg='white'):
        self.lines.append((text, fg, bg))


class FakeLink:
    def colors_for_severity(self, severity):
        return ('fg%u' % severity, 'bg%u' % severity)


class FakeMPState:
    def __init__(self):
        self.public_modules = {}
        self.command_map = {}
        self.completions = {}
        self.completion_functions = {}
        self.multi_instance = {}
        self.instance_count = {}
        self.console = FakeConsole()
        self.settings = types.SimpleNamespace(source_system=255, source_component=190,
                                              target_system=1, target_component=1)
        self.mav = FakeMAV()
        self.modules = {'link': FakeLink()}
        # the selected link, and the link each system was last heard on
        self.selected = types.SimpleNamespace(mav=self.mav, sysid_state={1: None})
        self.links = {}

    def module(self, name):
        return self.modules.get(name)

    def master(self, target_sysid=-1):
        return self.links.get(target_sysid, self.selected)


def component_information(uri, crc, sysid=1, compid=1):
    return types.SimpleNamespace(
        general_metadata_uri=uri, general_metadata_file_crc=crc,
        get_type=lambda: 'COMPONENT_INFORMATION',
        get_srcSystem=lambda: sysid, get_srcComponent=lambda: compid)


class EventModuleTest(unittest.TestCase):
    def setUp(self):
        self.mpstate = FakeMPState()
        self.ftp = FakeFTP()
        self.mpstate.modules['ftp'] = self.ftp
        self.module = mavproxy_event.event(self.mpstate)
        cache = tempfile.TemporaryDirectory()
        self.addCleanup(cache.cleanup)
        self.module.cache_dir = cache.name

    def lines(self):
        return [text for (text, fg, bg) in self.mpstate.console.lines]

    def connect(self, sysid=1, compid=1, metadata=EVENTS_METADATA):
        '''take a component through fetching its metadata'''
        files = files_for(metadata)
        self.ftp.files[(sysid, compid)] = files
        self.module.idle_task()
        general = files["@SYS/general_metadata.json"]
        self.module.mavlink_packet(component_information(
            "mftp://@SYS/general_metadata.json", mavproxy_event.metadata_crc(general), sysid, compid))
        self.module.idle_task()
        self.ftp.complete()
        self.module.idle_task()
        self.ftp.complete()

    def test_metadata_fetched_and_events_decoded_at_level(self):
        self.module.mavlink_packet(event_msg(0, 0x0100000a, log_levels=0x55))
        self.module.idle_task()
        self.assertIn(('COMMAND_LONG', 1, 1, mavproxy_event.MAV_CMD_REQUEST_MESSAGE,
                       mavproxy_event.MAVLINK_MSG_ID_COMPONENT_INFORMATION), self.mpstate.mav.sent)
        # held until the metadata arrives
        self.assertEqual(self.lines(), [])
        self.connect()
        self.assertEqual(self.ftp.gets, [(1, 1, "@SYS/general_metadata.json"), (1, 1, "@ROMFS/events.json.xz")])
        self.module.mavlink_packet(event_msg(1, 0x0101000a, log_levels=0x44, arguments=[14]))
        self.assertEqual(self.mpstate.console.lines, [
            ("Event: Fence enabled", 'fg5', 'bg5'),
            ("Event: Failed to change to mode 14", 'fg4', 'bg4'),
        ])

    def test_metadata_cached_by_crc(self):
        self.module.mavlink_packet(event_msg(0, 0x0100000a))
        self.connect()
        self.assertEqual(len(self.ftp.gets), 2)
        # a new connection to a component with the same files fetches nothing
        self.module.components.clear()
        self.module.mavlink_packet(event_msg(5, 0x0100000a))
        self.connect()
        self.assertEqual(len(self.ftp.gets), 2)
        self.assertEqual(self.lines(), ["Event: Fence enabled"] * 2)

    def test_metadata_per_component(self):
        self.module.mavlink_packet(event_msg(0, 0x0100000a, sysid=1, compid=1))
        self.module.mavlink_packet(event_msg(0, 0x0100000a, sysid=2, compid=1))
        self.connect(sysid=1)
        self.connect(sysid=2, metadata=OTHER_METADATA)
        self.assertEqual(sorted(self.lines()), ["Event (2:1): Other component event", "Event: Fence enabled"])

    def test_no_ftp_module(self):
        del self.mpstate.modules['ftp']
        self.module.mavlink_packet(event_msg(0, 0x0100000a))
        self.module.idle_task()
        self.module.mavlink_packet(component_information("mftp://@SYS/general_metadata.json", 1))
        for i in range(3):
            self.module.idle_task()
        self.assertEqual(self.lines(), [])
        self.assertIn("fetching", self.module.status_text())

    def test_no_component_information(self):
        self.module.mavlink_packet(event_msg(0, 0x0100000a, log_levels=0x33))
        now = 0
        for i in range(mavproxy_event.COMPONENT_INFORMATION_TRIES * 2 + 1):
            self.module.components[(1, 1)].update(now)
            now += mavproxy_event.COMPONENT_INFORMATION_TIMEOUT
        self.assertEqual(self.mpstate.console.lines, [("Event: unknown event 0x0100000a", 'fg3', 'bg3')])
        self.assertIn("no COMPONENT_INFORMATION", self.module.status_text())

    def test_events_for_others_and_disabled_levels_not_shown(self):
        self.module.mavlink_packet(event_msg(0, 0x0100000a))
        self.connect()
        self.module.mavlink_packet(event_msg(1, 0x0100000a, destination_system=7))
        self.module.mavlink_packet(event_msg(2, 0x0100000a, log_levels=0x88))
        self.module.mavlink_packet(event_msg(3, 0x0100000a))
        self.assertEqual(self.lines(), ["Event: Fence enabled", "Event: Fence enabled"])

    def test_missed_event_requested(self):
        self.module.mavlink_packet(event_msg(0, 0x0100000a))
        self.connect()
        self.module.mavlink_packet(event_msg(2, 0x0100000a))
        self.assertIn(('REQUEST_EVENT', 1, 1, 1, 1), self.mpstate.mav.sent)

    def test_bad_crc_used_but_not_cached(self):
        self.module.mavlink_packet(event_msg(0, 0x0100000a))
        files = files_for(EVENTS_METADATA)
        self.ftp.files[(1, 1)] = files
        self.module.idle_task()
        self.module.mavlink_packet(component_information("mftp://@SYS/general_metadata.json", 1234))
        self.module.idle_task()
        self.ftp.complete()
        self.module.idle_task()
        self.ftp.complete()
        self.assertEqual(self.lines(), ["Event: Fence enabled"])
        self.assertEqual(self.module.cache_get(1234), None)

    def boot_time(self, time_boot_ms, sysid=1, compid=1):
        '''a message carrying the sender's time since boot'''
        self.module.mavlink_packet(types.SimpleNamespace(
            time_boot_ms=time_boot_ms, get_type=lambda: 'SYSTEM_TIME',
            get_srcSystem=lambda: sysid, get_srcComponent=lambda: compid))

    def test_reboot_detected_from_boot_time(self):
        self.module.mavlink_packet(event_msg(40, 0x0100000a, time_boot_ms=59000))
        self.connect()
        self.boot_time(60000)
        sent = len(self.mpstate.mav.sent)
        for t in (1500, 2000, 2500):
            self.boot_time(t)
        # after the reboot the sequence starts again, and the metadata
        # is asked for again in case the firmware changed
        self.module.mavlink_packet(event_msg(0, 0x0100000a, time_boot_ms=1600))
        self.assertEqual(self.lines(), ["Event: Fence enabled"] * 2)
        self.module.idle_task()
        self.assertIn(('COMMAND_LONG', 1, 1, mavproxy_event.MAV_CMD_REQUEST_MESSAGE,
                       mavproxy_event.MAVLINK_MSG_ID_COMPONENT_INFORMATION), self.mpstate.mav.sent[sent:])

    def test_events_before_reboot_noticed_are_shown(self):
        self.module.mavlink_packet(event_msg(40, 0x0100000a, time_boot_ms=59000))
        self.connect()
        self.boot_time(60000)
        # events from after a reboot can arrive before any other message
        # does, and look like old ones
        self.module.mavlink_packet(event_msg(0, 0x0100000a, time_boot_ms=2400))
        self.module.mavlink_packet(event_msg(1, 0x0101000a, time_boot_ms=2450, log_levels=0x44, arguments=[3]))
        self.assertEqual(self.lines(), ["Event: Fence enabled"])
        for t in (2900, 3400, 3900):
            self.boot_time(t)
        self.assertEqual(self.lines(), ["Event: Fence enabled"] * 2 + ["Event: Failed to change to mode 3"])

    def test_events_held_without_reboot_are_forgotten(self):
        self.module.mavlink_packet(event_msg(40, 0x0100000a, time_boot_ms=59000))
        self.connect()
        self.boot_time(60000)
        self.module.mavlink_packet(event_msg(3, 0x0100000a, time_boot_ms=2400))
        sequence = self.module.components[(1, 1)].sequence
        self.assertEqual(len(sequence.suspects), 1)
        sequence.update(time.time() + mavproxy_event.SUSPECT_TIMEOUT)
        self.assertEqual(sequence.suspects, [])

    def component_information_requested(self, sent):
        return (('COMMAND_LONG', 1, 1, mavproxy_event.MAV_CMD_REQUEST_MESSAGE,
                 mavproxy_event.MAVLINK_MSG_ID_COMPONENT_INFORMATION) in self.mpstate.mav.sent[sent:])

    def test_lagging_burst_is_not_a_reboot(self):
        self.module.mavlink_packet(event_msg(40, 0x0100000a, time_boot_ms=59000))
        self.connect()
        self.boot_time(60000)
        sent = len(self.mpstate.mav.sent)
        # three in a row from a link 4s behind
        for t in (56000, 56100, 56200):
            self.boot_time(t)
        self.boot_time(60500)
        self.module.idle_task()
        self.assertEqual(self.module.components[(1, 1)].sequence.expected, 41)
        self.assertFalse(self.component_information_requested(sent))

    def test_restart_from_reset_flag_finds_metadata_again(self):
        self.module.mavlink_packet(event_msg(40, 0x0100000a, time_boot_ms=59000))
        self.connect()
        sent = len(self.mpstate.mav.sent)
        self.module.mavlink_packet(types.SimpleNamespace(
            sequence=65535, flags=RESET, get_type=lambda: 'CURRENT_EVENT_SEQUENCE',
            get_srcSystem=lambda: 1, get_srcComponent=lambda: 1))
        self.module.idle_task()
        self.assertTrue(self.component_information_requested(sent))

    def test_metadata_dropped_when_new_firmware_has_none(self):
        self.module.mavlink_packet(event_msg(40, 0x0100000a, time_boot_ms=59000))
        self.connect()
        self.boot_time(60000)
        for t in (1500, 2000, 2500):
            self.boot_time(t)
        self.module.idle_task()
        self.module.mavlink_packet(component_information("", 0))
        self.module.mavlink_packet(event_msg(0, 0x0100000a, time_boot_ms=2600))
        self.assertEqual(self.lines(), ["Event: Fence enabled", "Event: unknown event 0x0100000a"])

    def test_events_metadata_of_wrong_shape(self):
        self.module.mavlink_packet(event_msg(0, 0x0100000a))
        self.connect(metadata={"components": {"1": []}})
        self.module.mavlink_packet(event_msg(1, 0x0100000a))
        self.assertEqual(len(self.lines()), 2)
        self.assertIn("bad metadata", self.lines()[0])
        self.module.mavlink_packet(event_msg(0, 0x0100000a, sysid=2))
        self.connect(sysid=2, metadata={"components": []})
        self.assertIn("unknown event", self.lines()[2])

    def test_general_metadata_of_wrong_shape(self):
        self.module.mavlink_packet(event_msg(0, 0x0100000a))
        general = json.dumps({"version": 1, "metadataTypes": [{"type": 4, "uri": 5}]}).encode()
        self.ftp.files[(1, 1)] = {"@SYS/general_metadata.json": general}
        self.module.idle_task()
        self.module.mavlink_packet(component_information(
            "mftp://@SYS/general_metadata.json", mavproxy_event.metadata_crc(general)))
        self.module.idle_task()
        self.ftp.complete()
        self.module.idle_task()
        self.assertEqual(self.lines(), ["Event: unknown event 0x0100000a"])
        # other components still find their metadata
        self.module.mavlink_packet(event_msg(0, 0x0100000a, sysid=2))
        self.connect(sysid=2)
        self.assertEqual(self.lines()[1:], ["Event (2:1): Fence enabled"])

    def test_events_dropped_before_metadata_are_counted(self):
        del self.mpstate.modules['ftp']
        for s in range(mavproxy_event.MAX_UNDECODED + 10):
            self.module.mavlink_packet(event_msg(s, 0x0100000a))
        self.assertEqual(self.module.components[(1, 1)].sequence.events_lost, 10)

    def test_stray_sample_does_not_hide_reboot(self):
        self.module.mavlink_packet(event_msg(40, 0x0100000a, time_boot_ms=59000))
        self.connect()
        self.boot_time(60000)
        sent = len(self.mpstate.mav.sent)
        # one late sample from a lagging link, then a reboot
        self.boot_time(56000)
        for t in (1500, 2000, 2500):
            self.boot_time(t)
        self.module.idle_task()
        self.assertTrue(self.component_information_requested(sent))

    def test_reset_then_boot_time_restarts_once(self):
        self.module.mavlink_packet(event_msg(40, 0x0100000a, time_boot_ms=59000))
        self.connect()
        self.boot_time(60000)
        self.module.mavlink_packet(types.SimpleNamespace(
            sequence=65535, flags=RESET, get_type=lambda: 'CURRENT_EVENT_SEQUENCE',
            get_srcSystem=lambda: 1, get_srcComponent=lambda: 1))
        self.module.mavlink_packet(event_msg(0, 0x0100000a, time_boot_ms=1400))
        component = self.module.components[(1, 1)]
        self.assertEqual(component.restarts, 1)
        for t in (1500, 2000, 2500):
            self.boot_time(t)
        self.assertEqual(component.restarts, 1)
        self.assertEqual(component.sequence.expected, 1)

    def test_metadata_looked_for_again_after_no_answer(self):
        self.module.mavlink_packet(event_msg(0, 0x0100000a))
        component = self.module.components[(1, 1)]
        now = 0
        for i in range(mavproxy_event.COMPONENT_INFORMATION_TRIES * 2 + 1):
            component.update(now)
            now += mavproxy_event.COMPONENT_INFORMATION_TIMEOUT
        self.assertIn("no COMPONENT_INFORMATION", self.module.status_text())
        sent = len(self.mpstate.mav.sent)
        component.update(now + mavproxy_event.METADATA_RETRY_DELAY)
        self.assertTrue(self.component_information_requested(sent))

    def test_no_metadata_published_is_final(self):
        self.module.mavlink_packet(event_msg(0, 0x0100000a))
        self.module.idle_task()
        self.module.mavlink_packet(component_information("", 0))
        component = self.module.components[(1, 1)]
        sent = len(self.mpstate.mav.sent)
        component.update(time.time() + mavproxy_event.METADATA_RETRY_DELAY * 2)
        self.assertFalse(self.component_information_requested(sent))

    def test_events_not_shown_are_not_held(self):
        for s in range(mavproxy_event.MAX_UNDECODED + 10):
            self.module.mavlink_packet(event_msg(s, 0x0100000a, log_levels=0x88))
        self.module.mavlink_packet(event_msg(60, 0x0100000a))
        self.connect()
        self.assertEqual(self.lines(), ["Event: Fence enabled"])
        self.assertEqual(self.module.components[(1, 1)].sequence.events_lost, 0)

    def test_lagging_link_is_not_a_reboot(self):
        self.module.mavlink_packet(event_msg(40, 0x0100000a, time_boot_ms=59000))
        self.connect()
        sent = len(self.mpstate.mav.sent)
        # two links, one 4s behind the other
        for t in range(60000, 63000, 500):
            self.boot_time(t)
            self.boot_time(t - 4000)
        # a copy of the event from the lagging link
        self.module.mavlink_packet(event_msg(40, 0x0100000a, time_boot_ms=59000))
        self.module.idle_task()
        self.assertEqual(self.module.components[(1, 1)].sequence.expected, 41)
        self.assertEqual(self.mpstate.mav.sent[sent:], [])
        self.assertEqual(self.lines(), ["Event: Fence enabled"])

    def test_copies_not_shown_again_after_reboot(self):
        self.module.mavlink_packet(event_msg(40, 0x0100000a, time_boot_ms=59000))
        self.connect()
        self.boot_time(60000)
        for t in (1500, 2000, 2500):
            self.boot_time(t)
        # an old copy, e.g. from a link which stopped and then resumed
        self.module.mavlink_packet(event_msg(40, 0x0100000a, time_boot_ms=59000))
        self.assertEqual(self.lines(), ["Event: Fence enabled"])

    def test_reboot_during_download_finds_metadata_again(self):
        self.module.mavlink_packet(event_msg(0, 0x0100000a, time_boot_ms=59000))
        files = files_for(EVENTS_METADATA)
        self.ftp.files[(1, 1)] = files
        self.module.idle_task()
        crc = mavproxy_event.metadata_crc(files["@SYS/general_metadata.json"])
        self.module.mavlink_packet(component_information("mftp://@SYS/general_metadata.json", crc))
        self.module.idle_task()
        component = self.module.components[(1, 1)]
        self.assertEqual(component.state, 'fetching')
        self.boot_time(60000)
        for t in (1500, 2000, 2500):
            self.boot_time(t)
        sent = len(self.mpstate.mav.sent)
        self.ftp.complete()
        self.module.idle_task()
        self.assertIn(('COMMAND_LONG', 1, 1, mavproxy_event.MAV_CMD_REQUEST_MESSAGE,
                       mavproxy_event.MAVLINK_MSG_ID_COMPONENT_INFORMATION), self.mpstate.mav.sent[sent:])

    def test_resent_event_not_shown_again(self):
        self.module.mavlink_packet(event_msg(40, 0x0100000a, time_boot_ms=59000))
        self.connect()
        self.boot_time(60000)
        self.module.mavlink_packet(event_msg(41, 0x0100000a, time_boot_ms=70000))
        # re-sent for another GCS
        self.module.mavlink_packet(event_msg(40, 0x0100000a, time_boot_ms=59000))
        self.assertEqual(self.lines(), ["Event: Fence enabled"] * 2)
        self.assertEqual([s for s in self.mpstate.mav.sent if s[0] == 'REQUEST_EVENT'], [])

    def test_unload_ignores_pending_fetch(self):
        self.module.mavlink_packet(event_msg(0, 0x0100000a))
        files = files_for(EVENTS_METADATA)
        self.ftp.files[(1, 1)] = files
        self.module.idle_task()
        crc = mavproxy_event.metadata_crc(files["@SYS/general_metadata.json"])
        self.module.mavlink_packet(component_information("mftp://@SYS/general_metadata.json", crc))
        self.module.idle_task()
        self.module.unload()
        self.ftp.complete()
        self.assertEqual(self.lines(), [])
        self.assertEqual(self.module.cache_get(crc), None)

    def test_gets_packets_from_other_vehicles(self):
        self.assertTrue(self.module.multi_vehicle)

    def test_requests_sent_on_the_vehicles_link(self):
        # vehicle 2 is not heard on the selected link
        other = FakeMAV()
        self.mpstate.links[2] = types.SimpleNamespace(mav=other, sysid_state={2: None})
        self.module.mavlink_packet(event_msg(0, 0x0100000a, sysid=2))
        self.module.idle_task()
        self.module.mavlink_packet(event_msg(2, 0x0100000a, sysid=2))
        self.assertIn(('REQUEST_EVENT', 2, 1, 1, 1), other.sent)
        self.assertNotIn(('REQUEST_EVENT', 2, 1, 1, 1), self.mpstate.mav.sent)

    def test_requests_stay_on_the_selected_link(self):
        # a companion computer's newer heartbeat on another link must
        # not move requests for the autopilot to it
        other = FakeMAV()
        self.mpstate.links[1] = types.SimpleNamespace(mav=other, sysid_state={1: None})
        self.module.mavlink_packet(event_msg(0, 0x0100000a))
        self.module.mavlink_packet(event_msg(2, 0x0100000a))
        self.assertIn(('REQUEST_EVENT', 1, 1, 1, 1), self.mpstate.mav.sent)
        self.assertEqual([x for x in other.sent if x[0] == 'REQUEST_EVENT'], [])

    def test_no_prefix_when_targeting_all_components(self):
        self.mpstate.settings.target_component = 0
        self.module.mavlink_packet(event_msg(0, 0x0100000a))
        self.connect()
        self.assertEqual(self.lines(), ["Event: Fence enabled"])


class URITest(unittest.TestCase):
    def test_parse(self):
        self.assertEqual(mavproxy_event.parse_mftp_uri("mftp://@ROMFS/events.json.xz"),
                         (None, "@ROMFS/events.json.xz"))
        self.assertEqual(mavproxy_event.parse_mftp_uri("mftp://[;comp=100]metadata.json"),
                         (100, "metadata.json"))
        self.assertEqual(mavproxy_event.parse_mftp_uri("https://example.com/x.json"), None)

    def test_crc_matches_ardupilot(self):
        # general metadata from ArduPilot SITL, and the CRC it sent in
        # COMPONENT_INFORMATION
        general = (b'{"version":1,"metadataTypes":[{"type":4,'
                   b'"uri":"mftp://@ROMFS/events.json.xz","fileCrc":4151502586}]}')
        self.assertEqual(mavproxy_event.metadata_crc(general), 0x46e62534)


if __name__ == '__main__':
    unittest.main()
