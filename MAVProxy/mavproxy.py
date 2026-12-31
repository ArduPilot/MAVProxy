#!/usr/bin/env python3
'''
mavproxy - a MAVLink proxy program

Copyright Andrew Tridgell 2011
Released under the GNU GPL version 3 or later

AP_FLAKE8_CLEAN
'''

import fnmatch
import glob
import json
import os
import platform
import select
import serial
import shlex
import signal
import socket
import struct
import sys
import threading
import time
import traceback

from importlib import reload
from multiprocessing import active_children
from queue import Empty
from types import SimpleNamespace

from pymavlink import mavutil

from MAVProxy.modules.lib import textconsole
from MAVProxy.modules.lib import mp_util
from MAVProxy.modules.lib import rline
from MAVProxy.modules.lib import sitl_output
from MAVProxy.modules.lib import mp_module
from MAVProxy.modules.lib import mp_substitute
from MAVProxy.modules.lib import multiproc
from MAVProxy.modules.mavproxy_link import preferred_ports

# adding all this allows pyinstaller to build a working windows executable
# note that using --hidden-import does not work for these modules
try:
    multiproc.freeze_support()
    from pymavlink import mavwp  # noqa
    import matplotlib  # noqa
    import HTMLParser  # noqa
except Exception:
    pass

# screensaver dbus syntax swiped from
# https://stackoverflow.com/questions/10885337/inhibit-screensaver-with-python
screensaver_interface = None
screensaver_cookie = None
try:
    import atexit
    import dbus
    bus = dbus.SessionBus()
    saver = bus.get_object('org.freedesktop.ScreenSaver', '/ScreenSaver')
    screensaver_interface = dbus.Interface(saver, dbus_interface='org.freedesktop.ScreenSaver')
    if screensaver_cookie is not None:
        atexit.register(screensaver_interface.UnInhibit, [screensaver_cookie])
except Exception:
    pass

if __name__ == '__main__':
    multiproc.freeze_support()

# The MAVLink version being used (None, "1.0", "2.0")
mavversion = None
mpstate = None


class ShutdownRequested(Exception):
    '''raised in the main thread by the fatal-signal handler to break it
    out of the blocking read for user input'''
    pass


# a repeat fatal signal within this many seconds of the first is taken
# as impatience rather than a request to abandon the clean shutdown:
SHUTDOWN_GRACE = 5

# sent to the main thread to interrupt it; nothing else here uses this
# one, and its default action is to ignore it
POKE_SIGNAL = getattr(signal, 'SIGURG', None)


class MPStatus(object):
    '''hold status information about the mavproxy'''
    def __init__(self):
        self.gps = None
        self.msgs = {}
        self.msg_count = {}
        self.counters = {'MasterIn' : [], 'MasterOut' : 0, 'FGearIn' : 0, 'FGearOut' : 0, 'Slave' : 0}
        self.bytecounters = {'MasterIn': []}
        self.setup_mode = opts.setup
        self.mav_error = 0
        self.altitude = 0
        self.last_distance_announce = 0.0
        self.stop_event = threading.Event()
        # exit status once stop_event is set; error paths set it non-zero
        self.exit_code = 0
        self.flightmode = 'MAV'
        self.last_mode_announce = 0
        self.last_mode_announced = 'MAV'
        self.logdir = None
        self.last_heartbeat = 0
        self.last_message = 0
        self.heartbeat_error = False
        self.last_apm_msg = None
        self.last_apm_msg_time = 0
        self.statustexts_by_sysidcompid = {}
        self.highest_msec = {}
        self.have_gps_lock = False
        self.lost_gps_lock = False
        self.last_gps_lock = 0
        self.watch = None
        self.watch_verbose = False
        self.last_streamrate1 = -1
        self.last_streamrate2 = -1
        self.last_seq = 0
        self.armed = False
        self.last_bytecounter_calc = 0

    class ByteCounter(object):
        def __init__(self):
            self.total_count = 0
            self.current_count = 0
            self.buckets = []
            self.max_buckets = 10  # 10 seconds

        def update(self, bytecount):
            self.total_count += bytecount
            self.current_count += bytecount

        def rotate(self):
            '''move current count into a bucket, zero count'''
            # huge assumption made that we're called rapidly enough to
            # not need to rotate multiple buckets.
            self.buckets.append(self.current_count)
            self.current_count = 0
            if len(self.buckets) > self.max_buckets:
                self.buckets = self.buckets[-self.max_buckets:]

        def rate(self):
            if len(self.buckets) == 0:
                return 0
            total = 0
            for bucket in self.buckets:
                total += bucket
            return total/float(len(self.buckets))

        def total(self):
            return self.total_count

    def update_bytecounters(self):
        '''rotate bytecounter buckets if required'''
        now = time.time()
        time_delta = now - self.last_bytecounter_calc
        if time_delta < 1:
            return
        self.last_bytecounter_calc = now

        for counter in self.bytecounters['MasterIn']:
            counter.rotate()

    def show(self, f, pattern=None, verbose=False):
        '''write status to status.txt'''
        if pattern is None:
            f.write('Counters: ')
            for c in self.counters:
                f.write('%s:%s ' % (c, self.counters[c]))
            f.write('\n')
            f.write('MAV Errors: %u\n' % self.mav_error)
            f.write(str(self.gps)+'\n')
        for m in sorted(self.msgs.keys()):
            if pattern is not None:
                if not fnmatch.fnmatch(str(m).upper(), pattern.upper()):
                    continue
                if getattr(self.msgs[m], '_instance_field', None) is not None and m.find('[') == -1 and pattern.find('*') != -1:  # noqa:E501
                    # only show instance versions for patterns
                    continue
            msg = None
            sysid = mpstate.settings.target_system
            for mav in mpstate.mav_master:
                if sysid not in mav.sysid_state:
                    continue
                if m not in mav.sysid_state[sysid].messages:
                    continue
                msg2 = mav.sysid_state[sysid].messages[m]
                if msg is None or msg2._timestamp > msg._timestamp:
                    msg = msg2
            if msg is None:
                continue
            if verbose:
                try:
                    mavutil.dump_message_verbose(f, msg)
                    f.write("\n")
                except AttributeError as e:
                    if "has no attribute 'dump_message_verbose'" in str(e):
                        print("pymavlink update required for --verbose")
                    else:
                        raise e
            else:
                f.write("%u: %s\n" % (self.msg_count[m], str(msg)))

    def write(self):
        '''write status to status.txt'''
        f = open('status.txt', mode='w')
        self.show(f)
        f.close()


def say_text(text, priority='important'):
    '''text output - default function for say()'''
    mpstate.console.writeln(text)


def say(text, priority='important'):
    '''text and/or speech output'''
    mpstate.functions.say(text, priority)


def add_input(cmd, immediate=False):
    '''add some command input to be processed'''
    if immediate:
        process_stdin(cmd)
    else:
        mpstate.input_queue.put(cmd)


class MAVFunctions(object):
    '''core functions available in modules'''
    def __init__(self):
        self.process_stdin = add_input
        self.param_set = param_set
        self.get_mav_param = get_mav_param
        self.say = say_text
        # input handler can be overridden by a module
        self.input_handler = None


class MPState(object):
    '''holds state of mavproxy'''
    def __init__(self):
        self.console = textconsole.SimpleConsole()
        self.command_map = None
        self.map = None
        self.map_functions = {}
        self.click_location = None
        self.click_time = None
        self.vehicle_type = None
        self.vehicle_name = None
        self.aircraft_dir = None
        self.logqueue_raw = None
        self.logqueue = None
        self.rl = None
        self.input_queue = None
        self.input_count = None
        self.empty_input_count = None
        from MAVProxy.modules.lib.mp_settings import MPSettings, MPSetting
        self.settings = MPSettings([
            MPSetting('link', int, 1, 'Primary Link', tab='Link', range=(0, 100), increment=1),
            MPSetting('streamrate', int, 4, 'Stream rate link1', range=(-1, 500), increment=1),
            MPSetting('streamrate2', int, 4, 'Stream rate link2', range=(-1, 500), increment=1),
            MPSetting('heartbeat', float, 1, 'Heartbeat rate (Hz)', range=(0, 100), increment=0.1),
            MPSetting('mavfwd', bool, True, 'Allow forwarded control'),
            MPSetting('mavfwd_disarmed', bool, True, 'Allow forwarded control when disarmed'),
            MPSetting('mavfwd_rate', bool, False, 'Allow forwarded rate control'),
            MPSetting('mavfwd_link', int, -1, 'Forward to a specific link'),
            MPSetting('mavfwd_signing', bool, True, 'Sign forwarded messages'),
            MPSetting('shownoise', bool, True, 'Show non-MAVLink data'),
            MPSetting('baudrate', int, opts.baudrate, 'baudrate for new links', range=(0, 10000000), increment=1),
            MPSetting('rtscts', bool, opts.rtscts, 'enable flow control'),
            MPSetting('select_timeout', float, 0.01, 'select timeout'),

            MPSetting('altreadout', int, 10, 'Altitude Readout',
                      range=(0, 100), increment=1, tab='Announcements'),
            MPSetting('distreadout', int, 200, 'Distance Readout', range=(0, 10000), increment=1),

            MPSetting('moddebug', int, opts.moddebug, 'Module Debug Level', range=(0, 4), increment=1, tab='Debug'),
            MPSetting('script_fatal', bool, False, 'fatal error on bad script', tab='Debug'),
            MPSetting('compdebug', int, 0, 'Computation Debug Mask', range=(0, 3), tab='Debug'),
            MPSetting('flushlogs', bool, False, 'Flush logs on every packet'),
            MPSetting('requireexit', bool, False, 'Require exit command'),
            MPSetting('wpupdates', bool, True, 'Announce waypoint updates'),
            MPSetting('wpterrainadjust', bool, True, 'Adjust alt of moved wp using terrain'),
            MPSetting('wp_use_mission_int', bool, True, 'use MISSION_ITEM_INT messages'),
            MPSetting('wp_use_waypoint_set_current', bool, False, 'use deprecated WAYPOINT_SET_CURRENT message'),

            MPSetting('basealt', int, 0, 'Base Altitude', range=(0, 30000), increment=1, tab='Altitude'),
            MPSetting('wpalt', int, 100, 'Default WP Altitude', range=(0, 10000), increment=1),
            MPSetting('rallyalt', int, 90, 'Default Rally Altitude', range=(0, 10000), increment=1),
            MPSetting('terrainalt', str, 'Auto', 'Use terrain altitudes', choice=['Auto', 'True', 'False']),
            MPSetting('guidedalt', int, 100, 'Default "Fly To" Altitude', range=(0, 10000), increment=1),
            MPSetting('guided_use_reposition', bool, True, 'Use MAV_CMD_DO_REPOSITION for guided fly-to'),
            MPSetting('rally_breakalt', int, 40, 'Default Rally Break Altitude', range=(0, 10000), increment=1),
            MPSetting('rally_flags', int, 0, 'Default Rally Flags', range=(0, 10000), increment=1),

            MPSetting('source_system', int, 255, 'MAVLink Source system', range=(0, 0xFFFFFFFF), tab='MAVLink'),
            MPSetting('source_component', int, 230, 'MAVLink Source component', range=(0, 255), increment=1),
            MPSetting('target_system', int, 0, 'MAVLink target system', range=(0, 0xFFFFFFFF)),
            MPSetting('target_component', int, 0, 'MAVLink target component', range=(0, 255), increment=1),
            MPSetting('state_basedir', str, None, 'base directory for logs and aircraft directories'),
            MPSetting('allow_unsigned', bool, True, 'whether unsigned packets will be accepted'),

            MPSetting('dist_unit', str, 'm', 'distance unit', choice=['m', 'nm', 'miles'], tab='Units'),
            MPSetting('height_unit', str, 'm', 'height unit', choice=['m', 'feet']),
            MPSetting('speed_unit', str, 'm/s', 'height unit', choice=['m/s', 'knots', 'mph']),
            MPSetting('flytoframe', str, 'AboveHome', 'frame for FlyTo', choice=['AboveHome', 'AGL', 'AMSL']),

            MPSetting('fwdpos', bool, False, 'Forward GLOBAL_POSITION_INT on all links'),
            MPSetting('checkdelay', bool, True, 'check for link delay'),
            MPSetting('param_ftp', bool, True, 'try ftp for parameter download'),
            MPSetting('param_docs', bool, True, 'show help for parameters'),

            MPSetting('vehicle_name', str, '', 'Vehicle Name', tab='Vehicle'),

            MPSetting('all_vehicle_command_acks', bool, True, "Show COMMAND_ACKs even if they're targetted at other vehicles"),

            MPSetting('sys_status_error_warn_interval', int, 30, 'interval to warn of autopilot software failure'),

            MPSetting('inhibit_screensaver_when_armed', bool, False, 'inhibit screensaver while vehicle armed'),

            MPSetting('timeout', int, 5, 'Number of seconds with no packets for a link to considered down', range=(0, 255), increment=1),  # noqa
        ])

        self.completions = {
            "script"         : ["(FILENAME)"],
            "set"            : ["(SETTING)"],
            "status"         : ["(VARIABLE)"],
            "module"    : ["list",
                           "load (AVAILMODULES)",
                           "<unload|reload> (LOADEDMODULES)"]
        }

        self.status = MPStatus()

        # master mavlink device
        self.mav_master = None

        # mavlink outputs
        self.mav_outputs = []
        self.sysid_outputs = {}

        # Mapping of all detected sysid's to links
        # Key is link id, value is all detected sysid's/compid's in that link
        # Dict of self.vehicle_link_map[linknumber] = set([(sysid1,compid1), (sysid2,compid2), ...])
        self.vehicle_link_map = {}

        # SITL output
        self.sitl_output = None

        self.mav_param_by_sysid = {}
        self.mav_param_by_sysid[(self.settings.target_system, self.settings.target_component)] = mavparm.MAVParmDict()
        self.modules = []
        self.public_modules = {}
        self.functions = MAVFunctions()
        self.select_extra = {}
        self.continue_mode = False
        self.aliases = {}
        import platform
        self.system = platform.system()
        self.multi_instance = {}
        self.instance_count = {}
        self.is_sitl = False
        self.start_time_s = time.time()
        self.attitude_time_s = 0
        self.position = None

    @property
    def mav_param(self):
        '''map mav_param onto the current target system parameters'''
        compid = self.settings.target_component
        if compid == 0:
            compid = 1
        sysid = (self.settings.target_system, compid)
        if sysid not in self.mav_param_by_sysid:
            self.mav_param_by_sysid[sysid] = mavparm.MAVParmDict()
        return self.mav_param_by_sysid[sysid]

    def module(self, name):
        '''Find a public module (most modules are private)'''
        if name in self.public_modules:
            return self.public_modules[name]
        return None

    def load_module(self, modname, quiet=False, **kwargs):
        '''load a module'''
        modpaths = ['MAVProxy.modules.mavproxy_%s' % modname, modname]
        for (m, pm) in mpstate.modules:
            if m.name == modname and modname not in mpstate.multi_instance:
                if not quiet:
                    print("module %s already loaded" % modname)
                # don't report an error
                return True
        ex = None
        ex_modpath = None

        def callback_module_owner(cb):
            try:
                target = getattr(cb, 'func', cb)
                owner = getattr(target, '__self__', None)
            except ReferenceError:
                return None, True
            if isinstance(owner, mp_module.MPModule):
                return owner, False
            return None, False

        def iter_callback_owners(commands, completion_fns):
            for entry in (commands or {}).values():
                cb = entry[0] if isinstance(entry, tuple) and entry else None
                owner, _ = callback_module_owner(cb)
                if owner is not None:
                    yield owner
            for cb in (completion_fns or {}).values():
                owner, _ = callback_module_owner(cb)
                if owner is not None:
                    yield owner

        load_ctx = getattr(mpstate, '_load_module_ctx', None)
        owns_load_ctx = load_ctx is None
        if owns_load_ctx:
            initial_loaded = {id(mod): mod for (mod, _) in mpstate.modules}
            initial_stale = {}
            for owner in iter_callback_owners(
                mpstate.command_map,
                getattr(mpstate, 'completion_functions', None),
            ):
                if id(owner) not in initial_loaded:
                    initial_stale[id(owner)] = owner
            for mod in mpstate.public_modules.values():
                if isinstance(mod, mp_module.MPModule) and id(mod) not in initial_loaded:
                    initial_stale[id(mod)] = mod
            load_ctx = {
                'known_loaded': initial_loaded,
                'stale': initial_stale,
            }
            mpstate._load_module_ctx = load_ctx

        try:
            for modpath in modpaths:
                prev_modules = [mod for (mod, _) in mpstate.modules]
                for mod in prev_modules:
                    load_ctx['known_loaded'][id(mod)] = mod
                prev_public = dict(mpstate.public_modules)
                prev_multi = {k: list(v) for k, v in mpstate.multi_instance.items()}
                prev_counts = dict(mpstate.instance_count)
                prev_commands = dict(mpstate.command_map) if mpstate.command_map is not None else None
                prev_completions = dict(mpstate.completions)
                prev_completion_fns = (
                    dict(mpstate.completion_functions)
                    if getattr(mpstate, 'completion_functions', None) is not None
                    else None
                )
                prev_map = mpstate.map
                prev_map_functions = dict(mpstate.map_functions)
                enclosing_owners = {}
                if not owns_load_ctx:
                    for owner in iter_callback_owners(prev_commands, prev_completion_fns):
                        if (id(owner) not in load_ctx['known_loaded'] and
                                id(owner) not in load_ctx['stale']):
                            enclosing_owners[id(owner)] = owner
                    for mod in prev_public.values():
                        if (isinstance(mod, mp_module.MPModule) and
                                id(mod) not in load_ctx['known_loaded'] and
                                id(mod) not in load_ctx['stale']):
                            enclosing_owners[id(mod)] = mod

                def restore_module_state():
                    loaded_ids = {id(mod) for (mod, _) in mpstate.modules}
                    for name, mod in list(mpstate.public_modules.items()):
                        if id(mod) not in loaded_ids and mod is not prev_public.get(name):
                            if (name in prev_public and
                                    (id(prev_public[name]) in loaded_ids or
                                     id(prev_public[name]) in enclosing_owners)):
                                mpstate.public_modules[name] = prev_public[name]
                            else:
                                del mpstate.public_modules[name]
                    for base_name, instances in list(mpstate.multi_instance.items()):
                        prev_ids = {id(mod) for mod in prev_multi.get(base_name, ())}
                        kept = [mod for mod in instances if id(mod) in loaded_ids or id(mod) in prev_ids]
                        if len(kept) != len(instances):
                            if kept:
                                mpstate.multi_instance[base_name] = kept
                                max_instance = max(
                                    (getattr(mod, 'instance', 0) for mod in kept),
                                    default=0,
                                )
                                mpstate.instance_count[base_name] = max(
                                    prev_counts.get(base_name, 0), len(kept), max_instance
                                )
                            else:
                                del mpstate.multi_instance[base_name]
                                if base_name in prev_counts:
                                    mpstate.instance_count[base_name] = prev_counts[base_name]
                                else:
                                    mpstate.instance_count.pop(base_name, None)

                    def is_unloaded_module_callback(cb):
                        owner, expired = callback_module_owner(cb)
                        if expired:
                            return True
                        return (
                            owner is not None and
                            id(owner) not in loaded_ids and
                            id(owner) not in enclosing_owners
                        )

                    # Skip shared command/completion/map rollback if init() changed loaded modules.
                    cur_modules = [mod for (mod, _) in mpstate.modules]
                    modules_unchanged = (
                        len(cur_modules) == len(prev_modules) and
                        all(cur is prev for cur, prev in zip(cur_modules, prev_modules))
                    )
                    if modules_unchanged:
                        skipped_commands = set()
                        if prev_commands is not None and mpstate.command_map is not None:
                            mpstate.command_map.clear()
                            for cmd_name, entry in prev_commands.items():
                                cb = entry[0] if isinstance(entry, tuple) and entry else None
                                if is_unloaded_module_callback(cb):
                                    skipped_commands.add(cmd_name)
                                else:
                                    mpstate.command_map[cmd_name] = entry
                        mpstate.completions.clear()
                        for cmd_name, comp in prev_completions.items():
                            if cmd_name not in skipped_commands:
                                mpstate.completions[cmd_name] = comp
                        if (prev_completion_fns is not None and
                                getattr(mpstate, 'completion_functions', None) is not None):
                            mpstate.completion_functions.clear()
                            for fn_name, cb in prev_completion_fns.items():
                                if not is_unloaded_module_callback(cb):
                                    mpstate.completion_functions[fn_name] = cb
                        prev_map_dead = (
                            prev_map is not None and
                            callable(getattr(prev_map, 'is_alive', None)) and
                            not prev_map.is_alive()
                        )
                        if mpstate.map is not None and mpstate.map is not prev_map:
                            mpstate.map = None if prev_map_dead else prev_map
                        if mpstate.map_functions and mpstate.map_functions != prev_map_functions:
                            mpstate.map_functions.clear()
                            if not prev_map_dead:
                                mpstate.map_functions.update(prev_map_functions)

                try:
                    m = import_package(modpath)
                    reload(m)
                    try:
                        module = m.init(mpstate, **kwargs)
                    except BaseException:
                        restore_module_state()
                        raise
                    if isinstance(module, mp_module.MPModule):
                        mpstate.modules.append((module, m))
                        load_ctx['known_loaded'][id(module)] = module
                        if not quiet:
                            if kwargs:
                                print("Loaded module %s with kwargs = %s" % (modname, kwargs))
                            else:
                                print("Loaded module %s" % (modname,))
                        return True
                    else:
                        restore_module_state()
                        ex = "%s.init did not return a MPModule instance" % modname
                        break
                except ImportError as msg:
                    # keep the first real failure, so a fallback modpath's "No
                    # module named X" cannot hide it. A ModuleNotFoundError naming
                    # the modpath we just tried only says that path does not exist,
                    # so let a later attempt replace it with its own reason
                    if (ex is None or
                            (isinstance(ex, ModuleNotFoundError) and ex.name == ex_modpath)):
                        ex = msg
                        ex_modpath = modpath
                    if mpstate.settings.moddebug > 1:
                        print(get_exception_stacktrace(msg))
        finally:
            if owns_load_ctx:
                mpstate._load_module_ctx = None
        help_traceback = ""
        if mpstate.settings.moddebug < 3:
            help_traceback = " Use 'set moddebug 3' in the MAVProxy console to enable traceback"
        print("Failed to load module: %s.%s" % (ex, help_traceback))
        return False

    def unload_module(self, modname):
        '''unload a module'''
        for (m, pm) in mpstate.modules:
            if m.name == modname:
                if hasattr(m, 'unload'):
                    t = threading.Thread(target=lambda : m.unload(), name="unload %s" % modname)
                    t.start()
                    t.join(timeout=5)
                    if t.is_alive():
                        print("unload on module %s did not complete" % m.name)
                        mpstate.modules.remove((m, pm))
                        return False
                mpstate.modules.remove((m, pm))
                if modname in mpstate.public_modules:
                    del mpstate.public_modules[modname]
                print("Unloaded module %s" % modname)
                return True
        print("Unable to find module %s" % modname)
        return False

    def master(self, target_sysid=-1):
        '''return the currently chosen mavlink master object'''
        if len(self.mav_master) == 0:
            return None
        if self.settings.link > len(self.mav_master):
            self.settings.link = 1

        if target_sysid != -1:
            # if we're looking for a specific system ID then try to find best
            # link for that
            best_link = None
            best_timestamp = 0
            for m in self.mav_master:
                try:
                    tstamp = m.sysid_state[target_sysid].messages['HEARTBEAT']._timestamp
                except Exception:
                    continue
                if tstamp > best_timestamp:
                    best_link = m
                    best_timestamp = tstamp
            if best_link is not None:
                return best_link

        # try to use one with no link error
        if not self.mav_master[self.settings.link-1].linkerror:
            return self.mav_master[self.settings.link-1]
        for m in self.mav_master:
            if not m.linkerror:
                return m
        return self.mav_master[self.settings.link-1]

    def foreach_mav(self, sysid, compid, closure):
        # Send mavlink message only on all links that contain vehicle (sysid, compid)
        # More efficient than just blasting all links, when sending targetted messages
        # Also useful for sending messages to non-selected vehicles
        for linkNumber, vehicleList in self.vehicle_link_map.items():
            if (sysid, compid) not in vehicleList:
                continue
            closure(self.mav_master[linkNumber].mav)

    def notify_click(self):
        notify_mods = ['map', 'misseditor']
        for modname in notify_mods:
            mod = self.module(modname)
            if mod is not None:
                mod.click_updated()

    def click(self, latlng):
        if latlng is None:
            self.click_location = None
            self.click_time = None
            self.notify_click()
            return

        (lat, lng) = latlng
        if lat is None:
            print("Bad Lat")
            return
        if lng is None:
            print("Bad lng")
            return
        self.click_location = (lat, lng)
        self.click_time = time.time()
        self.notify_click()


def get_mav_param(param, default=None):
    '''return a EEPROM parameter value'''
    return mpstate.mav_param.get(param, default)


def param_set(name, value, retries=3):
    '''set a parameter'''
    name = name.upper()
    return mpstate.mav_param.mavset(mpstate.master(), name, value, retries=retries)


def cmd_script(args):
    '''run a script'''
    if len(args) < 1:
        print("usage: script <filename>")
        return

    run_script(args[0])


def cmd_set(args):
    '''control mavproxy options'''
    mpstate.settings.command(args)


def cmd_status(args):
    '''show status'''
    verbose = False
    if "--verbose" in args:
        verbose = True
        args = list(filter(lambda x : x != "--verbose", args))
    if len(args) == 0:
        mpstate.status.show(sys.stdout, pattern=None, verbose=verbose)
    else:
        for pattern in args:
            mpstate.status.show(sys.stdout, pattern=pattern, verbose=verbose)


def cmd_setup(args):
    mpstate.status.setup_mode = True
    mpstate.rl.set_prompt("")


def cmd_reset(args):
    master = mpstate.master()
    if master is None:
        print("No master link")
        return
    print("Resetting master")
    master.reset()


def cmd_click(args):
    '''synthesise click at lat/lon; no arguments is "unclick"'''
    usage = "click <show|LAT_EXPRESSION LNG_EXPRESSION>"
    if len(args) == 0:
        mpstate.click(None)
        return
    if len(args) < 1:
        print(usage)
        return
    if args[0] == "show":
        print("%.8f %.8f" % mpstate.click_location)
        return
    if len(args) < 2:
        print(usage)
        return
    lat = mavutil.evaluate_expression(args[0], mpstate.master().messages)
    lng = mavutil.evaluate_expression(args[1], mpstate.master().messages)
    mpstate.click((lat, lng))


def cmd_watch(args):
    '''watch a mavlink packet pattern'''
    if len(args) == 0:
        mpstate.status.watch = None
        mpstate.status.watch_verbose = False
        return
    if "--verbose" in args:
        mpstate.status.watch_verbose = True
        args.remove('--verbose')
    else:
        mpstate.status.watch_verbose = False

    mpstate.status.watch = args
    print("Watching %s" % mpstate.status.watch)


def generate_kwargs(args):
    kwargs = {}
    module_components = args.split(":{", 1)
    module_name = module_components[0]
    if (len(module_components) == 2 and module_components[1].endswith("}")):
        # assume json
        try:
            module_args = "{"+module_components[1]
            kwargs = json.loads(module_args)
        except ValueError as e:
            print('Invalid JSON argument: {0} ({1})'.format(module_args,
                                                            repr(e)))
    return (module_name, kwargs)


def get_exception_stacktrace(e):
    if sys.version_info[0] >= 3:
        ret = "%s\n" % e
        ret += ''.join(traceback.format_exception(type(e),
                                                  e,
                                                  tb=e.__traceback__))
        return ret
    return traceback.format_exc(e)


def cmd_module(args):
    '''module commands'''
    usage = "usage: module <list|load|reload|unload>"
    if len(args) < 1:
        print(usage)
        return
    if args[0] == "list":
        mods = []
        for (m, pm) in mpstate.modules:
            mods.append(m)
        mods = sorted(mods, key=lambda m : m.name)
        for m in mods:
            print("%s: %s" % (m.name, m.description))
    elif args[0] == "load":
        if len(args) < 2:
            print("usage: module load <name>")
            return
        (modname, kwargs) = generate_kwargs(args[1])
        try:
            mpstate.load_module(modname, **kwargs)
        except TypeError as ex:
            print(ex)
            print("%s module does not support keyword arguments" % modname)
            return
    elif args[0] == "reload":
        if len(args) < 2:
            print("usage: module reload <name>")
            return
        (modname, kwargs) = generate_kwargs(args[1])
        pmodule = None
        for (m, pm) in mpstate.modules:
            if m.name == modname:
                pmodule = pm
        if pmodule is None:
            print("Module %s not loaded" % modname)
            return
        if mpstate.unload_module(modname):
            try:
                reload(pmodule)
            except ImportError:
                clear_zipimport_cache()
                reload(pmodule)
            try:
                if mpstate.load_module(modname, quiet=True, **kwargs):
                    print("Reloaded module %s" % modname)
            except TypeError:
                print("%s module does not support keyword arguments" % modname)
    elif args[0] == "unload":
        if len(args) < 2:
            print("usage: module unload <name>")
            return
        modname = os.path.basename(args[1])
        mpstate.unload_module(modname)
    else:
        print(usage)


def cmd_alias(args):
    '''alias commands'''
    usage = "usage: alias <add|remove|list>"
    if len(args) < 1 or args[0] == "list":
        if len(args) >= 2:
            wildcard = args[1].upper()
        else:
            wildcard = '*'
        for a in sorted(mpstate.aliases.keys()):
            if fnmatch.fnmatch(a.upper(), wildcard):
                print("%-15s : %s" % (a, mpstate.aliases[a]))
    elif args[0] == "add":
        if len(args) < 3:
            print(usage)
            return
        a = args[1]
        mpstate.aliases[a] = ' '.join(args[2:])
    elif args[0] == "remove":
        if len(args) != 2:
            print(usage)
            return
        a = args[1]
        if a in mpstate.aliases:
            mpstate.aliases.pop(a)
        else:
            print("no alias %s" % a)
    else:
        print(usage)
        return


def clear_zipimport_cache():
    """Clear out cached entries from _zip_directory_cache.
    See http://www.digi.com/wiki/developer/index.php/Error_messages"""
    import sys
    import zipimport

    syspath_backup = list(sys.path)
    zipimport._zip_directory_cache.clear()

    # load back items onto sys.path
    sys.path = syspath_backup
    # add this too: see https://mail.python.org/pipermail/python-list/2005-May/353229.html
    sys.path_importer_cache.clear()

# http://stackoverflow.com/questions/211100/pythons-import-doesnt-work-as-expected
# has info on why this is necessary.


def import_package(name):
    """Given a package name like 'foo.bar.quux', imports the package
    and returns the desired module."""
    try:
        mod = __import__(name)
    except ImportError:
        clear_zipimport_cache()
        mod = __import__(name)

    components = name.split('.')
    for comp in components[1:]:
        mod = getattr(mod, comp)
    return mod


command_map = {
    'script'  : (cmd_script,   'run a script of MAVProxy commands'), # noqa:E241
    'setup'   : (cmd_setup,    'go into setup mode'), # noqa:E241
    'reset'   : (cmd_reset,    'reopen the connection to the MAVLink master'), # noqa:E241
    'click'   : (cmd_click,    'set click location'), # noqa:E241
    'status'  : (cmd_status,   'show status'), # noqa:E241
    'set'     : (cmd_set,      'mavproxy settings'), # noqa:E241
    'watch'   : (cmd_watch,    'watch a MAVLink pattern'), # noqa:E241
    'module'  : (cmd_module,   'module commands'), # noqa:E241
    'alias'   : (cmd_alias,    'command aliases') # noqa:E241
}


def shlex_quotes(value):
    '''see http://stackoverflow.com/questions/6868382/python-shlex-split-ignore-single-quotes'''
    lex = shlex.shlex(value)
    lex.quotes = '"'
    lex.whitespace_split = True
    lex.commenters = ''
    return list(lex)


def process_stdin(line):
    '''handle commands from user'''
    if line is None:
        sys.exit(0)

    # allow for modules to override input handling
    if mpstate.functions.input_handler is not None:
        mpstate.functions.input_handler(line)
        return

    line = line.strip()

    if mpstate.status.setup_mode:
        # in setup mode we send strings straight to the master
        if line == '.':
            mpstate.status.setup_mode = False
            mpstate.status.flightmode = "MAV"
            mpstate.rl.set_prompt("MAV> ")
            return
        master = mpstate.master()
        if master is None:
            print("No master link, use '.' to leave setup mode")
            return
        if line != '+++':
            line += '\r'
        for c in line:
            time.sleep(0.01)
            if sys.version_info.major >= 3:
                master.write(bytes(c, "ascii"))
            else:
                master.write(c)
        return

    if not line:
        return

    try:
        args = shlex_quotes(line)
    except Exception as e:
        print("Caught shlex exception: %s" % str(e))
        return

    # strip surrounding quotes - shlex leaves them in place
    new_args = []
    for arg in args:
        new_arg = arg
        for q in "'", '"':
            if arg.startswith(q) and arg.endswith(q):
                new_arg = arg[1:-1]
                break
        new_args.append(new_arg)
    args = new_args

    cmd = args[0]
    while cmd in mpstate.aliases:
        line = mpstate.aliases[cmd]
        args = shlex.split(line) + args[1:]
        cmd = args[0]

    if cmd == 'help':
        k = command_map.keys()
        k = sorted(k)
        for cmd in k:
            (fn, help) = command_map[cmd]
            print("%-15s : %s" % (cmd, help))
        return
    if cmd == 'exit' and mpstate.settings.requireexit:
        mpstate.status.stop_event.set()
        return

    if cmd not in command_map:
        for (m, pm) in mpstate.modules:
            if hasattr(m, 'unknown_command'):
                try:
                    if m.unknown_command(args):
                        return
                except Exception as e:
                    print("ERROR in command: %s" % str(e))
        print("Unknown command '%s'" % line)
        return
    (fn, help) = command_map[cmd]
    try:
        fn(args[1:])
    except Exception as e:
        print("ERROR in command %s: %s" % (args[1:], str(e)))
        if mpstate.settings.moddebug > 1:
            traceback.print_exc()


def process_master(m):
    '''process packets from the MAVLink master'''
    try:
        s = m.recv(16*1024)
    except Exception:
        time.sleep(0.1)
        return
    # prevent a dead serial port from causing the CPU to spin. The user hitting enter will
    # cause it to try and reconnect
    if len(s) == 0:
        time.sleep(0.1)
        return

    mpstate.status.bytecounters['MasterIn'][m.linknum].update(len(s))

    if (mpstate.settings.compdebug & 1) != 0:
        return

    if mpstate.logqueue_raw:
        mpstate.logqueue_raw.put(bytearray(s))

    if mpstate.status.setup_mode:
        if mpstate.system == 'Windows':
            # strip nsh ansi codes
            s = s.replace("\033[K", "")
        if sys.version_info.major >= 3:
            sys.stdout.write(str(s, "ascii", "ignore"))
        else:
            sys.stdout.write(str(s))
        sys.stdout.flush()
        return

    if m.first_byte and mavversion is None:
        m.auto_mavlink_version(s)
    msgs = m.mav.parse_buffer(s)
    if msgs:
        for msg in msgs:
            sysid = msg.get_srcSystem()
            if sysid in mpstate.sysid_outputs:
                # the message has been handled by a specialised
                # handler for this system
                continue
            if getattr(m, '_timestamp', None) is None:
                m.post_message(msg)
            if msg.get_type() == "BAD_DATA":
                if opts.show_errors:
                    mpstate.console.writeln("MAV error: %s" % msg)
                mpstate.status.mav_error += 1


def process_mavlink(slave):
    '''process packets from MAVLink slaves, forwarding to the master'''
    try:
        buf = slave.recv()
    except socket.error:
        return
    try:
        if slave.first_byte and mavversion is None:
            slave.auto_mavlink_version(buf)
        msgs = slave.mav.parse_buffer(buf)
    except mavutil.mavlink.MAVError as e:
        mpstate.console.error("Bad MAVLink slave message from %s: %s" % (slave.address, e.message))
        return
    if msgs is None:
        return
    allow_fwd = mpstate.settings.mavfwd
    if not allow_fwd and mpstate.settings.mavfwd_disarmed and not mpstate.master(-1).motors_armed():
        allow_fwd = True
    if mpstate.status.setup_mode:
        allow_fwd = False
    if allow_fwd:
        for m in msgs:
            # The dialect metadata also recognizes fields such as MANUAL_CONTROL.target.
            if hasattr(m, 'get_target_system'):
                target_sysid = m.get_target_system()
            else:
                target_sysid = getattr(m, 'target_system', None)
            if target_sysid is None:
                target_sysid = -1
            if mpstate.settings.mavfwd_link > 0 and mpstate.settings.mavfwd_link <= len(mpstate.mav_master):
                output = mpstate.mav_master[mpstate.settings.mavfwd_link-1]
            else:
                # find best link by sysid
                output = mpstate.master(target_sysid)
            if (mpstate.settings.mavfwd_signing and
                    output.mav.signing.sign_outgoing and
                    (m._header.incompat_flags & mavutil.mavlink.MAVLINK_IFLAG_SIGNED) == 0):
                # repack the message if this is a signed link and not already signed
                m.pack(output.mav)

            output.write(m.get_msgbuf())
            if mpstate.logqueue:
                usec = int(time.time() * 1.0e6)
                mpstate.logqueue.put(bytearray(struct.pack('>Q', usec) + m.get_msgbuf()))
            if mpstate.status.watch:
                for msg_type in mpstate.status.watch:
                    if fnmatch.fnmatch(m.get_type().upper(), msg_type.upper()):
                        mpstate.console.writeln('> ' + str(m))
                        break
    mpstate.status.counters['Slave'] += 1


def mkdir_p(dir):
    '''like mkdir -p'''
    if not dir:
        return
    if dir.endswith("/"):
        mkdir_p(dir[:-1])
        return
    if os.path.isdir(dir):
        return
    mkdir_p(os.path.dirname(dir))
    os.mkdir(dir)


class DiscardQueue(object):
    '''stands in for a telemetry log queue once writing that log has
    failed.  Nothing will ever read the real queue again, so producers
    must stop putting to it or it grows without bound: this is falsy,
    so the usual "if mpstate.logqueue:" skips it, and put() discards
    for anyone who checked just before it was swapped in'''
    def __bool__(self):
        return False

    def put(self, *args, **kwargs):
        pass


def log_name(logfile):
    return getattr(logfile, 'name', 'log')


def drain_log_queue(queue, logfile, tend):
    '''empty one log queue into its file, giving up at tend.

    Returns a (still-working, wrote-something) tuple.  A write failure
    is reported and ends the drain of this queue only; the caller must
    still get to the other queue.
    '''
    wrote = False
    try:
        # the timed get only costs us its full timeout when the queue
        # is idle, so emptying the queue here never throttles the drain:
        while time.time() < tend:
            try:
                data = queue.get(block=True, timeout=0.01)
            except Empty:
                return (True, wrote)
            logfile.write(bytearray(data))
            wrote = True
            if queue.empty():
                # don't wait for more: with a record arriving at least
                # every 10ms that wait never ends, and the caller has
                # the other log to get to
                return (True, wrote)
        return (True, wrote)
    except Exception as ex:
        # e.g. disk full or file closed - the very conditions under
        # which a log queue backs up in the first place
        print("Writing %s failed: %s" % (log_name(logfile), ex))
        return (False, wrote)


def flush_log(logfile):
    '''flush a log, returning False if that failed'''
    try:
        logfile.flush()
        return True
    except Exception as ex:
        print("Flushing %s failed: %s" % (log_name(logfile), ex))
        return False


def write_logs(logs):
    '''write out the log queues until shutdown is requested.

    A log whose writing fails is stopped on its own, so the other one
    carries on.  Returns the logs still working.
    '''
    live = logs[:]
    next_flush = time.time() + 10
    while len(live) and not mpstate.status.stop_event.is_set():
        flush = mpstate.settings.flushlogs or time.time() >= next_flush
        if flush:
            next_flush = time.time() + 10
        for log in live[:]:
            (attr, queue, logfile) = log
            # each log gets a bounded slice, so one kept busy - even
            # faster than we can write it - can not starve the other
            (ok, wrote) = drain_log_queue(queue, logfile, time.time() + 0.1)
            if ok and flush:
                ok = flush_log(logfile)
            if not ok:
                setattr(mpstate, attr, DiscardQueue())
                live.remove(log)
                print("Logging to %s has stopped" % log_name(logfile))
    return live


def wait_for_main_loop():
    '''main_loop only notices stop_event at the top of each iteration,
    so it can still be logging packets; give it a bounded time to
    finish before we decide the queues are empty'''
    # it is created after this thread, so may not exist - or not have
    # been started - yet on an early exit; is_alive() is False for an
    # unstarted thread, where join() would raise:
    main_thread = getattr(mpstate.status, 'thread', None)
    if (main_thread is None or
            main_thread is threading.current_thread() or
            not main_thread.is_alive()):
        return
    main_thread.join(timeout=1)
    if main_thread.is_alive():
        print("main_loop still running at exit; the end of the log may be missing")


def log_writer():
    '''log writing thread'''
    # (the mpstate attribute holding the queue, the queue, its file)
    logs = [('logqueue_raw', mpstate.logqueue_raw, mpstate.logfile_raw),
            ('logqueue', mpstate.logqueue, mpstate.logfile)]
    try:
        live = write_logs(logs)
        if len(live):
            wait_for_main_loop()
            drain_log_queues(live)
    finally:
        # These are multiprocessing queues, so each has a feeder thread
        # which will still be blocked writing into a full pipe if we
        # stop reading with data still queued - or which can be
        # part-way through writing something the drain did not see.
        # multiprocessing's atexit handler joins those feeder threads,
        # so leaving one blocked hangs MAVProxy forever at exit, after
        # every module has already been unloaded.  So whatever happened
        # above - a print() to a closed pipe will raise, say - this has
        # to run:
        for (attr, queue, logfile) in logs:
            if not mpstate.status.stop_event.is_set():
                # we are leaving while MAVProxy carries on, so nothing
                # will read this queue again
                setattr(mpstate, attr, DiscardQueue())
            try:
                queue.cancel_join_thread()
            except Exception:
                pass


def drain_log_queues(logs, timeout=2):
    '''write out whatever is left in the log queues as we shut down.

    timeout bounds the time we spend entering the drain loops; a write
    or a flush onto stuck storage can still block for longer than that.
    '''
    tend = time.time() + timeout
    # main_loop should have stopped putting to the queues by now
    # (module threads may still be sending; we do not wait for
    # those), but a feeder thread can be part-way through pushing
    # what it has into the pipe, so a single empty queue does not
    # mean we are done; wait for two idle passes:
    live = logs[:]
    idle_passes = 0
    while len(live) and idle_passes < 2 and time.time() < tend:
        wrote = False
        # hand each queue an equal share of what is left of the
        # budget, so slow writes on one can not consume all of it
        # and leave the other never drained at all:
        share = max(0, tend - time.time()) / len(live)
        for log in live[:]:
            (attr, queue, logfile) = log
            (ok, queue_wrote) = drain_log_queue(queue,
                                                logfile,
                                                time.time() + share)
            wrote = wrote or queue_wrote
            if not ok:
                # writing this log is failing; stop retrying it,
                # but keep draining the other one.  main_loop may
                # not have stopped, so stop it filling this queue
                setattr(mpstate, attr, DiscardQueue())
                live.remove(log)
        if wrote:
            idle_passes = 0
        else:
            idle_passes += 1
    if time.time() >= tend:
        print("Timed out draining log queues; the end of the log may be missing")
    for (attr, queue, logfile) in live:
        if not flush_log(logfile):
            # as for a write failing above
            setattr(mpstate, attr, DiscardQueue())


# If state_basedir is NOT set then paths for logs and aircraft
# directories are relative to mavproxy's cwd
def log_paths():
    '''Returns tuple (logdir, telemetry_log_filepath, raw_telemetry_log_filepath)'''
    if opts.aircraft is not None:
        dirname = ""
        if opts.mission is not None:
            print(opts.mission)
            dirname += "%s/logs/%s/Mission%s" % (opts.aircraft, time.strftime("%Y-%m-%d"), opts.mission)
        else:
            dirname += "%s/logs/%s" % (opts.aircraft, time.strftime("%Y-%m-%d"))
        # dirname is currently relative.  Possibly add state_basedir:
        if mpstate.settings.state_basedir is not None:
            dirname = os.path.join(mpstate.settings.state_basedir, dirname)
        mkdir_p(dirname)
        highest = None
        for i in range(1, 10000):
            fdir = os.path.join(dirname, 'flight%u' % i)
            if not os.path.exists(fdir):
                break
            highest = fdir
        if mpstate.continue_mode and highest is not None:
            fdir = highest
        elif os.path.exists(fdir):
            print("Flight logs full")
            sys.exit(1)
        logname = 'flight.tlog'
        logdir = fdir
    else:
        logname = os.path.basename(opts.logfile)
        dir_path = os.path.dirname(opts.logfile)
        if not os.path.isabs(dir_path) and mpstate.settings.state_basedir is not None:
            dir_path = os.path.join(mpstate.settings.state_basedir, dir_path)

        logdir = dir_path

    mkdir_p(logdir)
    return (logdir,
            os.path.join(logdir, logname),
            os.path.join(logdir, logname + '.raw'))


def open_telemetry_logs(logpath_telem, logpath_telem_raw):
    '''open log files'''
    if opts.append_log or opts.continue_mode:
        mode = 'ab'
    else:
        mode = 'wb'

    try:
        mpstate.logfile = open(logpath_telem, mode=mode)
        mpstate.logfile_raw = open(logpath_telem_raw, mode=mode)
        print("Log Directory: %s" % mpstate.status.logdir)
        print("Telemetry log: %s" % logpath_telem)

        # make sure there's enough free disk space for the logfile (>200Mb)
        # statvfs doesn't work in Windows
        if platform.system() != 'Windows':
            stat = os.statvfs(logpath_telem)
            if stat.f_bfree*stat.f_bsize < 209715200:
                print("ERROR: Not enough free disk space for logfile")
                mpstate.status.exit_code = 1
                mpstate.status.stop_event.set()
                return

        # use a separate thread for writing to the logfile to prevent
        # delays during disk writes (important as delays can be long if camera
        # app is running)
        t = threading.Thread(target=log_writer, name='log_writer')
        t.start()
    except Exception as e:
        print("ERROR: opening log file for writing: %s" % e)
        mpstate.status.exit_code = 1
        mpstate.status.stop_event.set()
        return


def set_stream_rates():
    '''set mavlink stream rates'''
    if (not msg_period.trigger() and
        mpstate.status.last_streamrate1 == mpstate.settings.streamrate and
            mpstate.status.last_streamrate2 == mpstate.settings.streamrate2):
        return
    mpstate.status.last_streamrate1 = mpstate.settings.streamrate
    mpstate.status.last_streamrate2 = mpstate.settings.streamrate2
    for master in mpstate.mav_master:
        if master.linknum == 0:
            rate = mpstate.settings.streamrate
        else:
            rate = mpstate.settings.streamrate2
        if rate != -1 and mpstate.settings.streamrate != -1:
            # Send to all detected vehicles in this link
            for (sysid, compid) in mpstate.vehicle_link_map[master.linknum]:
                master.mav.request_data_stream_send(sysid, compid,
                                                    mavutil.mavlink.MAV_DATA_STREAM_ALL,
                                                    rate, 1)


def check_link_status():
    '''check status of master links'''
    tnow = time.time()
    if mpstate.status.last_message != 0 and tnow > mpstate.status.last_message + mpstate.settings.timeout:
        say("no link")
        mpstate.status.heartbeat_error = True
    for master in mpstate.mav_master:
        if not master.linkerror and (tnow > master.last_message + mpstate.settings.timeout or master.portdead):
            say("link %s down" % (mp_module.MPModule.link_label(master)))
            master.linkerror = True


def send_heartbeat(master):
    if master.mavlink10():
        master.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                                  0, 0, 0)
    else:
        MAV_GROUND = 5
        MAV_AUTOPILOT_NONE = 4
        master.mav.heartbeat_send(MAV_GROUND, MAV_AUTOPILOT_NONE)


def periodic_tasks():
    '''run periodic checks'''
    if mpstate.status.setup_mode:
        return

    if (mpstate.settings.compdebug & 2) != 0:
        return

    if mpstate.settings.heartbeat != 0:
        heartbeat_period.frequency = mpstate.settings.heartbeat

    if heartbeat_period.trigger() and mpstate.settings.heartbeat != 0:
        mpstate.status.counters['MasterOut'] += 1
        for master in mpstate.mav_master:
            send_heartbeat(master)

    if heartbeat_check_period.trigger():
        check_link_status()

    set_stream_rates()

    mpstate.status.update_bytecounters()

    # call optional module idle tasks. These are called at several hundred Hz
    for (m, pm) in mpstate.modules:
        if hasattr(m, 'idle_task'):
            try:
                m.idle_task()
            except Exception as msg:
                if mpstate.settings.moddebug == 1:
                    print(msg)
                elif mpstate.settings.moddebug > 1:
                    print(get_exception_stacktrace(msg))

        # also see if the module should be unloaded:
        if m.needs_unloading:
            mpstate.unload_module(m.name)


def main_loop():
    '''main processing loop'''

    global screensaver_cookie

    if not mpstate.status.setup_mode and not opts.nowait:
        for master in mpstate.mav_master:
            if master.linknum != 0:
                break
            print("Waiting for heartbeat from %s" % master.address)
            send_heartbeat(master)
            master.wait_heartbeat(timeout=0.1)
        set_stream_rates()

    while True:
        if mpstate is None or mpstate.status.stop_event.is_set():
            return

        # enable or disable screensaver:
        if (mpstate.settings.inhibit_screensaver_when_armed and
                screensaver_interface is not None):
            if mpstate.status.armed and screensaver_cookie is None:
                # now we can inhibit the screensaver
                screensaver_cookie = screensaver_interface.Inhibit("MAVProxy",
                                                                   "Vehicle is armed")
            elif not mpstate.status.armed and screensaver_cookie is not None:
                # we can also restore it
                screensaver_interface.UnInhibit(screensaver_cookie)
                screensaver_cookie = None

        while not mpstate.input_queue.empty():
            line = mpstate.input_queue.get()
            mpstate.input_count += 1
            cmds = line.split(';')
            if len(cmds) == 1 and cmds[0] == "":
                mpstate.empty_input_count += 1
            for c in cmds:
                process_stdin(c)

        for master in mpstate.mav_master:
            if master.fd is None:
                try:
                    if master.port.inWaiting() > 0:
                        process_master(master)
                except serial.SerialException:
                    pass

        periodic_tasks()

        rin = []
        for master in mpstate.mav_master:
            if master.fd is not None and not master.portdead:
                rin.append(master.fd)
        for m in mpstate.mav_outputs:
            if m.fd is not None:
                rin.append(m.fd)
        for sysid in mpstate.sysid_outputs:
            m = mpstate.sysid_outputs[sysid]
            if m.fd is not None:
                rin.append(m.fd)
        if rin == []:
            time.sleep(0.0001)
            continue

        for fd in mpstate.select_extra:
            if fd is not None:
                rin.append(fd)
        try:
            (rin, win, xin) = select.select(rin, [], [], mpstate.settings.select_timeout)
        except select.error:
            continue

        if mpstate is None:
            return

        for fd in rin:
            if mpstate is None:
                return
            for master in mpstate.mav_master:
                if fd == master.fd:
                    process_master(master)
                    if mpstate is None:
                        return
                    continue
            for m in mpstate.mav_outputs:
                if fd == m.fd:
                    process_mavlink(m)
                    if mpstate is None:
                        return
                    continue

            for sysid in mpstate.sysid_outputs:
                m = mpstate.sysid_outputs[sysid]
                if fd == m.fd:
                    process_mavlink(m)
                    if mpstate is None:
                        return
                    continue

            # this allow modules to register their own file descriptors
            # for the main select loop
            if fd in mpstate.select_extra:
                try:
                    # call the registered read function
                    (fn, args) = mpstate.select_extra[fd]
                    fn(args)
                except Exception as msg:
                    if mpstate.settings.moddebug == 1:
                        print(msg)
                    # on an exception, remove it from the select list
                    mpstate.select_extra.pop(fd)


def input_loop():
    '''wait for user input'''
    while not mpstate.status.stop_event.is_set():
        try:
            line = mpstate.rl.input()
            mpstate.input_queue.put(line)
        except EOFError:
            mpstate.status.stop_event.set()
        except IOError:
            mpstate.status.exit_code = 1
            mpstate.status.stop_event.set()


def run_script(scriptfile):
    '''run a script file'''
    try:
        f = open(scriptfile, mode='r')
    except Exception:
        return
    mpstate.console.writeln("Running script %s" % scriptfile)
    sub = mp_substitute.MAVSubstitute()
    for line in f:
        line = line.strip()
        if line == "" or line.startswith('#'):
            continue
        try:
            line = sub.substitute(line, os.environ)
        except mp_substitute.MAVSubstituteError as ex:
            print("Bad variable: %s" % str(ex))
            if mpstate.settings.script_fatal:
                mpstate.status.exit_code = 1
                sys.exit(1)
            continue
        if line.startswith('@'):
            line = line[1:]
        else:
            mpstate.console.writeln("-> %s" % line)
        process_stdin(line)
    f.close()


def set_mav_version(mav10, mav20, autoProtocol, mavversionArg):
    '''Set the Mavlink version based on commandline options'''
#    if(mav10 == True or mav20 == True or autoProtocol == True):
#        print("Warning: Using deprecated --mav10, --mav20 or --auto-protocol options. Use --mavversion instead")

    # sanity check the options
    if (mav10 or mav20) and autoProtocol:
        print("Error: Can't have [--mav10, --mav20] and --auto-protocol both True")
        sys.exit(1)
    if mav10 and mav20:
        print("Error: Can't have --mav10 and --mav20 both True")
        sys.exit(1)
    if mavversionArg is not None and (mav10 or mav20 or autoProtocol):
        print("Error: Can't use --mavversion with legacy (--mav10, --mav20 or --auto-protocol) options")
        sys.exit(1)

    # and set the specific mavlink version (False = autodetect)
    global mavversion
    if mavversionArg == "1.0" or mav10:
        os.environ['MAVLINK09'] = '1'
        mavversion = "1"
    else:
        os.environ['MAVLINK20'] = '1'
        mavversion = "2"


def run_startup_scripts():
    start_scripts = []
    if not opts.setup:
        if 'HOME' in os.environ:
            start_scripts.append(os.path.join(os.environ['HOME'], ".mavinit.scr"))
        start_script = mp_util.dot_mavproxy("mavinit.scr")
        start_scripts.append(start_script)
    if (mpstate.settings.state_basedir is not None and
            opts.aircraft is not None):
        start_script = os.path.join(mpstate.aircraft_dir, "mavinit.scr")
        start_scripts.append(start_script)
    for start_script in start_scripts:
        if os.path.exists(start_script):
            print("Running script (%s)" % (start_script))
            run_script(start_script)

    if opts.aircraft is not None:
        start_script = os.path.join(opts.aircraft, "mavinit.scr")
        if os.path.exists(start_script):
            run_script(start_script)
        else:
            print("no script %s" % start_script)


def choose_serial_port(serial_list, should_cancel=None):
    '''ask the user to choose between multiple serial port candidates with a
    GUI dialog. Returns the chosen SerialPort or None'''
    choices = []
    for p in serial_list:
        if platform.system() == 'Windows' and p.description:
            choices.append("%s: %s" % (p.device, p.description))
        else:
            choices.append(p.device)
    try:
        from MAVProxy.modules.lib.mp_menu import MPChoiceDialog
        idx = MPChoiceDialog(title='MAVProxy: choose serial port',
                             message='Choose the serial port to connect to',
                             choices=choices).show(should_cancel=should_cancel)
    except Exception:
        return None
    if idx is None:
        return None
    return serial_list[idx]


if __name__ == '__main__':
    from optparse import OptionParser
    parser = OptionParser("mavproxy.py [options]")

    parser.add_option("--master", dest="master", action='append',
                      metavar="DEVICE[,BAUD]", help="MAVLink master port and optional baud rate",
                      default=[])
    parser.add_option("", "--force-connected", dest="force_connected", help="Use master even if initial connection fails",
                      action='store_true', default=False)
    parser.add_option("--out", dest="output", action='append',
                      metavar="DEVICE[,BAUD]", help="MAVLink output port and optional baud rate",
                      default=[])
    parser.add_option("--baudrate", dest="baudrate", type='int',
                      help="default serial baud rate", default=57600)
    parser.add_option("--sitl", dest="sitl", default=None,
                      help="SITL RC output UDP host:port or Unix datagram uds:PATH")
    parser.add_option("--streamrate", dest="streamrate", default=4, type='int',
                      help="MAVLink stream rate")
    parser.add_option("--source-system", dest='SOURCE_SYSTEM', type='int',
                      default=255, help='MAVLink source system for this GCS')
    parser.add_option("--source-component", dest='SOURCE_COMPONENT', type='int',
                      default=230, help='MAVLink source component for this GCS')
    parser.add_option("--target-system", dest='TARGET_SYSTEM', type='int',
                      default=0, help='MAVLink target master system')
    parser.add_option("--target-component", dest='TARGET_COMPONENT', type='int',
                      default=0, help='MAVLink target master component')
    parser.add_option("--logfile", dest="logfile", help="MAVLink master logfile",
                      default='mav.tlog')
    parser.add_option("-a", "--append-log", dest="append_log", help="Append to log files",
                      action='store_true', default=False)
    parser.add_option("--quadcopter", dest="quadcopter", help="use quadcopter controls",
                      action='store_true', default=False)
    parser.add_option("--setup", dest="setup", help="start in setup mode",
                      action='store_true', default=False)
    parser.add_option("--nodtr", dest="nodtr", help="disable DTR drop on close",
                      action='store_true', default=False)
    parser.add_option("--show-errors", dest="show_errors", help="show MAVLink error packets",
                      action='store_true', default=False)
    parser.add_option("--speech", dest="speech", help="use text to speech",
                      action='store_true', default=False)
    parser.add_option("--aircraft", dest="aircraft", help="aircraft name", default=None)
    parser.add_option("--cmd", dest="cmd", help="initial commands", default=None, action='append')
    parser.add_option("--console", action='store_true', help="use GUI console")
    parser.add_option("--heartbeat-rate", dest="heartbeat", default=1, type='float',
                      help="MAVLink HEARTBEAT rate")
    if platform.system() == 'Windows':
        parser.add_option("--no-console", action='store_true', help="don't use GUI console")
    parser.add_option("--map", action='store_true', help="load map module")
    parser.add_option(
        '--load-module',
        action='append',
        default=[],
        help='Load the specified module. Can be used multiple times, or with a comma separated list')
    parser.add_option("--mav10", action='store_true', default=False, help="Use MAVLink protocol 1.0")
    parser.add_option("--mav20", action='store_true', default=False, help="Use MAVLink protocol 2.0")
    parser.add_option("--auto-protocol", action='store_true', default=False, help="Auto detect MAVLink protocol version")
    parser.add_option("--mavversion", type='choice', choices=['1.0', '2.0'] , help="Force MAVLink Version (1.0, 2.0). Otherwise autodetect version")  # noqa:E501
    parser.add_option("--nowait", action='store_true', default=False, help="don't wait for HEARTBEAT on startup")
    parser.add_option("-c", "--continue", dest='continue_mode', action='store_true', default=False, help="continue logs")
    parser.add_option("--dialect", default="all", help="MAVLink dialect")
    parser.add_option("--rtscts", action='store_true', help="enable hardware RTS/CTS flow control")
    parser.add_option("--moddebug", type=int, help="module debug level", default=0)
    parser.add_option("--mission", dest="mission", help="mission name", default=None)
    parser.add_option("--daemon", action='store_true', help="run in daemon mode, do not start interactive shell")
    parser.add_option("--non-interactive", action='store_true', help="do not start interactive shell")
    parser.add_option("--profile", action='store_true', help="run the Yappi python profiler")
    parser.add_option("--state-basedir", default=None, help="base directory for logs and aircraft directories")
    parser.add_option("--no-state", action='store_true', default=False, help="Don't save logs and other state to disk. Useful for read-only filesystems or long-running systems.")  # noqa:E501
    parser.add_option("--version", action='store_true', help="version information")
    parser.add_option("--default-modules", default="log,signing,wp,rally,fence,ftp,param,relay,tuneopt,arm,mode,calibration,rc,auxopt,misc,cmdlong,battery,terrain,output,adsb,layout", help='default module list')  # noqa:E501
    parser.add_option("--udp-timeout", dest="udp_timeout", default=0.0, type='float', help="Timeout for udp clients in seconds")  # noqa:E501
    parser.add_option("--retries", type=int, help="number of times to retry connection", default=3)
    parser.add_option("--no-startup-scripts", action='store_true', help="Do not run .mavinit.scr and other startup scripts")

    (opts, args) = parser.parse_args()
    if len(args) != 0:
        print("ERROR: mavproxy takes no position arguments; got (%s)" % str(args))
        sys.exit(1)

    # warn people about ModemManager which interferes badly with APM and Pixhawk
    if os.path.exists("/usr/sbin/ModemManager"):
        print("WARNING: You should uninstall ModemManager as it conflicts with APM and Pixhawk")

    # set the Mavlink version, if required
    set_mav_version(opts.mav10, opts.mav20, opts.auto_protocol, opts.mavversion)

    from pymavlink import mavparm
    mavutil.set_dialect(opts.dialect)

    # version information
    if opts.version:
        import importlib.metadata
        version = importlib.metadata.version("mavproxy")

        print("MAVProxy is a modular ground station using the mavlink protocol")
        print("MAVProxy Version: " + version)
        sys.exit(0)

    # global mavproxy state
    mpstate = MPState()
    mpstate.command_map = command_map
    mpstate.continue_mode = opts.continue_mode
    # queues for logging

    if not opts.no_state:
        mpstate.logqueue = multiproc.Queue()
        mpstate.logqueue_raw = multiproc.Queue()
    else:
        mpstate.logqueue = None
        mpstate.logqueue_raw = None

    if opts.speech:
        # start the speech-dispatcher early, so it doesn't inherit any ports from
        # modules/mavutil
        mpstate.load_module('speech')

    serial_list = mavutil.auto_detect_serial(preferred_list=preferred_ports)
    # Exclude bootloader ports from automatic connection selection.
    serial_list = [port for port in serial_list
                   if '-BL_' not in port.device and '_BL_' not in port.device]
    serial_list.sort(key=lambda x: x.device)

    # remove OTG2 ports for dual CDC
    if len(serial_list) == 2 and serial_list[0].device.startswith("/dev/serial/by-id"):
        if serial_list[0].device[:-1] == serial_list[1].device[0:-1]:
            serial_list.pop(1)

    if not opts.master:
        print('Auto-detected serial ports are:')
        for port in serial_list:
            print("%s" % port)

    # container for status information
    mpstate.settings.target_system = opts.TARGET_SYSTEM
    mpstate.settings.target_component = opts.TARGET_COMPONENT

    mpstate.mav_master = []

    # readline disables echo and canonical input while waiting at its prompt.
    # os._exit() skips readline's cleanup, so keep the original tty settings.
    terminal_attributes = None
    try:
        import termios
        terminal_fd = sys.stdin.fileno()
        terminal_attributes = termios.tcgetattr(terminal_fd)
    except Exception:
        # Windows, redirected stdin, or a terminal that has already closed.
        pass

    def restore_terminal():
        if terminal_attributes is not None:
            try:
                # A background process group must not stop here before _exit.
                if hasattr(signal, 'SIGTTOU'):
                    signal.signal(signal.SIGTTOU, signal.SIG_IGN)
                # Restore immediately; do not wait for pending output to drain.
                termios.tcsetattr(terminal_fd, termios.TCSANOW, terminal_attributes)
            except Exception:
                pass

    mpstate.rl = rline.rline("MAV> ", mpstate)

    # Signal handling.  When waiting for a command the main thread sits
    # in readline, and getting it out of there reliably takes some care:
    #
    #  - a read interrupted by a signal is simply restarted once the
    #    handler returns (PEP 475), so the handler has to raise to end
    #    it; setting stop_event alone would go unnoticed until the user
    #    happened to press enter
    #  - a signal sent to the process can be delivered to any of its
    #    threads, and Python only runs the handler once the main thread
    #    next executes bytecode - which readline's select() does not do
    #    unless it is itself interrupted
    #  - CPython silently discards an exception raised while readline is
    #    running our tab-completer
    #  - when one handler raises, input() runs any others still pending
    #    with that exception set, which fails with SystemError
    #
    # For a clean SIGTERM shutdown, the handler only records what was
    # asked for, and poke_handler is the one place that raises.  A
    # forwarder thread interrupts the main thread with POKE_SIGNAL:
    # once when woken through the wakeup fd, which happens whichever
    # thread took the signal, so that the handler gets to run; and then
    # repeatedly, once the handler has recorded a request, until the
    # main loop has acted on it.
    signal_state = SimpleNamespace(
        # when the first fatal signal (or other shutdown) was seen
        shutdown_started=None,
        # the forwarder thread's request pipe, if it is running
        request_fd=None,
        # how many times our handlers for the signals themselves have run
        handler_runs=0,
    )

    def handler_print(msg):
        # we can have interrupted a print() on this very thread, which
        # makes this one raise; the message is not worth dying for
        try:
            print(msg)
            sys.stdout.flush()
        except Exception:
            pass

    def in_input_loop(frame):
        '''was the main thread interrupted inside input_loop()?  Asking
        the stack, rather than keeping a flag, means the answer can not
        go stale whichever bytecode the signal lands on'''
        while frame is not None:
            if frame.f_code is input_loop.__code__:
                return True
            frame = frame.f_back
        return False

    def raise_to_end_input():
        raise ShutdownRequested()

    def poke_handler(signum=None, frame=None):
        if in_input_loop(frame) and mpstate.status.stop_event.is_set():
            raise_to_end_input()

    def request_pokes():
        '''ask the forwarder to keep interrupting the main thread until
        what we have just recorded is acted on'''
        try:
            os.write(signal_state.request_fd, b'!')
        except OSError:
            # full, so the forwarder has a request pending already
            pass

    def start_forwarder():
        '''start the forwarder thread, if we can'''
        if POKE_SIGNAL is None or not hasattr(signal, 'pthread_kill'):
            return
        (wakeup_r, wakeup_w) = os.pipe()
        (request_r, request_w) = os.pipe()
        os.set_blocking(wakeup_w, False)
        os.set_blocking(request_w, False)
        signal.signal(POKE_SIGNAL, poke_handler)
        signal.set_wakeup_fd(wakeup_w, warn_on_full_buffer=False)
        main_ident = threading.get_ident()

        def poke():
            signal.pthread_kill(main_ident, POKE_SIGNAL)

        def wanted():
            return (mpstate.status.stop_event.is_set() and
                    in_input_loop(sys._current_frames().get(main_ident)))

        def forwarder():
            while True:
                runs = signal_state.handler_runs
                (ready, _, _) = select.select([wakeup_r, request_r], [], [])
                if wakeup_r in ready:
                    received = os.read(wakeup_r, 256)
                    if any(s != POKE_SIGNAL for s in received):
                        # a handler is waiting to run on the main thread.
                        # A poke landing just before readline starts its
                        # select() is lost, so keep on until the handler
                        # has run - allowing for it having already run
                        # for an earlier signal this one merged with
                        deadline = time.monotonic() + 1
                        while (signal_state.handler_runs == runs and
                               time.monotonic() < deadline):
                            poke()
                            time.sleep(0.1)
                if request_r in ready:
                    os.read(request_r, 256)
                    while wanted():
                        poke()
                        time.sleep(0.1)

        threading.Thread(target=forwarder, name='signal_forwarder',
                         daemon=True).start()
        signal_state.request_fd = request_w

    def immediate_exit(signum, frame=None):
        '''Ctrl-C and Ctrl-\\ must also work during stuck module cleanup.'''
        signal_state.handler_runs += 1
        try:
            # Do not leave camera/map/console processes behind. Kill without
            # joining: their own signal handlers or cleanup may be stuck too.
            for child in active_children():
                try:
                    child.kill()
                except Exception:
                    pass
        finally:
            # No print, flush, module unload or atexit handler may delay this.
            restore_terminal()
            os._exit(128 + signum)

    def quit_handler(signum=None, frame=None):
        '''a fatal signal'''
        signal_state.handler_runs += 1
        now = time.monotonic()
        repeat = signal_state.shutdown_started is not None
        if repeat and now - signal_state.shutdown_started >= SHUTDOWN_GRACE:
            # wherever we are stuck - even still waiting for input
            handler_print('Clean shutdown impossible, forcing an exit')
            # not sys.exit(): SystemExit is swallowed if we have
            # interrupted interpreter shutdown joining a thread, which
            # is exactly where a stuck shutdown is likely to be
            restore_terminal()
            os._exit(1)
        if not repeat:
            signal_state.shutdown_started = now
        mpstate.status.stop_event.set()
        if in_input_loop(frame):
            # stop waiting for input.  This may be a repeat because our
            # first attempt was lost, so no message for it
            if signal_state.request_fd is None:
                raise_to_end_input()
            request_pokes()
            return
        # otherwise the main thread checks stop_event before it next
        # waits for input
        if repeat:
            handler_print("Shutdown in progress; signal again after %us to force an exit" %
                          SHUTDOWN_GRACE)

    def excepthook(*args):
        # the main thread is dying; the other threads have to be told,
        # as exit waits for them before multiprocessing's atexit
        # handler runs
        mpstate.status.stop_event.set()
        sys.__excepthook__(*args)
    sys.excepthook = excepthook

    # Terminal interrupts exit immediately; SIGTERM unloads modules cleanly.
    signal.signal(signal.SIGINT, immediate_exit)
    signal.signal(signal.SIGTERM, quit_handler)
    try:
        signal.signal(signal.SIGQUIT, immediate_exit)
        signal.signal(signal.SIGHUP, signal.SIG_IGN)
    except Exception:
        pass
    start_forwarder()

    mpstate.load_module('link', quiet=True)

    # load signing early to allow for use of ~/.mavproxy/signing.keys
    standard_modules = opts.default_modules.split(',')
    if 'signing' in standard_modules:
        mpstate.load_module('signing', quiet=True)

    mpstate.settings.source_system = opts.SOURCE_SYSTEM
    mpstate.settings.source_component = opts.SOURCE_COMPONENT

    # open master link
    for mdev in opts.master:
        if mdev.find('?') != -1 or mdev.find('*') != -1:
            for m in glob.glob(mdev):
                if not mpstate.module('link').link_add(m, force_connected=opts.force_connected, retries=opts.retries):
                    sys.exit(1)
        elif not mpstate.module('link').link_add(mdev, force_connected=opts.force_connected, retries=opts.retries):
            sys.exit(1)

    if not opts.master and len(serial_list) == 1:
        print("Connecting to %s" % serial_list[0])
        mpstate.module('link').link_add(serial_list[0].device)
    elif not opts.master and len(serial_list) > 1:
        # if no display, assume running CLI mode and exit
        if platform.system() != 'Windows' and "DISPLAY" not in os.environ:
            print("Warning: multiple possible serial ports. Use 'link add' to add a port, or restart using --master to select a single port")  # noqa:E501
            sys.exit(1)
        port = None
        if not opts.daemon and not opts.non_interactive:
            port = choose_serial_port(serial_list, should_cancel=mpstate.status.stop_event.is_set)
        if port is not None:
            print("Connecting to %s" % port)
            mpstate.module('link').link_add(port.device)
        else:
            print("Warning: multiple possible serial ports. Use console GUI or 'link add' to add port, or restart using --master to select a single port")  # noqa:E501
    elif not opts.master:
        wifi_device = '0.0.0.0:14550'
        mpstate.module('link').link_add(wifi_device)

    # open any mavlink output ports
    for port in opts.output:
        # cope with older pymavlink
        if opts.udp_timeout > 0:
            mpstate.mav_outputs.append(mavutil.mavlink_connection(
                port,
                baud=int(opts.baudrate),
                input=False,
                udp_timeout=opts.udp_timeout,
                autoreconnect=True
            ))
        else:
            mpstate.mav_outputs.append(mavutil.mavlink_connection(port, baud=int(opts.baudrate),
                                                                  input=False, autoreconnect=True))

    if opts.sitl:
        mpstate.sitl_output = sitl_output.connection(opts.sitl)

    mpstate.settings.streamrate = opts.streamrate
    mpstate.settings.streamrate2 = opts.streamrate

    mpstate.settings.heartbeat = opts.heartbeat

    if opts.state_basedir is not None:
        mpstate.settings.state_basedir = opts.state_basedir

    msg_period = mavutil.periodic_event(1.0/15)
    heartbeat_period = mavutil.periodic_event(1)
    heartbeat_check_period = mavutil.periodic_event(0.33)

    mpstate.input_queue = multiproc.Queue()
    mpstate.input_count = 0
    mpstate.empty_input_count = 0
    if opts.setup:
        mpstate.rl.set_prompt("")

    # call this early so that logdir is setup based on --aircraft
    if not opts.no_state:
        (mpstate.status.logdir, logpath_telem, logpath_telem_raw) = log_paths()

    for module in opts.load_module:
        modlist = module.split(',')
        for mod in modlist:
            process_stdin('module load %s' % (mod))

    if not opts.setup:
        # some core functionality is in modules
        for m in standard_modules:
            if m:
                mpstate.load_module(m, quiet=True)

    if platform.system() != 'Windows':
        if opts.console:
            process_stdin('module load console')
    else:
        # default to having console on windows
        if opts.console or not opts.no_console:
            process_stdin('module load console')

    if opts.map:
        process_stdin('module load map')

    if (mpstate.settings.state_basedir is not None and
            opts.aircraft is not None):
        mpstate.aircraft_dir = os.path.join(mpstate.settings.state_basedir, opts.aircraft)
    elif opts.aircraft is not None:
        mpstate.aircraft_dir = opts.aircraft

    if opts.aircraft is not None and not opts.no_state:
        # flight notes are stored per aircraft, so are only useful with --aircraft,
        # and are state, so are not wanted with --no-state
        mpstate.load_module('notes', quiet=True)

    if not opts.no_startup_scripts:
        run_startup_scripts()

    if opts.cmd is not None:
        for cstr in opts.cmd:
            cmds = cstr.split(';')
            for c in cmds:
                process_stdin(c)

    if opts.profile:
        import yappi    # We do the import here so that we won't barf if run normally and yappi not available
        yappi.start()

    # log all packets from the master, for later replay
    if not opts.no_state:
        open_telemetry_logs(logpath_telem, logpath_telem_raw)
    else:
        print("Note: Not saving telemetry logs")

    # run main loop as a thread
    mpstate.status.thread = threading.Thread(target=main_loop, name='main_loop')
    mpstate.status.thread.daemon = True
    mpstate.status.thread.start()

    # use main program for input. This ensures the terminal cleans
    # up on exit
    while not mpstate.status.stop_event.is_set():
        try:
            if opts.daemon or opts.non_interactive:
                time.sleep(0.1)
            else:
                input_loop()
        except ShutdownRequested:
            # a fatal signal arrived while we were waiting for input;
            # stop_event is already set, so fall through to the cleanup
            # below
            pass
        except SystemError as ex:
            # a signal handler ran while our exception was on its way
            # out of input(); see the signal handling above
            if isinstance(ex.__cause__, KeyboardInterrupt):
                immediate_exit(signal.SIGINT)
            elif not isinstance(ex.__cause__, ShutdownRequested):
                # not one of ours.  Report it, but still unload the
                # modules rather than dying here
                traceback.print_exc()
                mpstate.status.exit_code = 1
                mpstate.status.stop_event.set()
        except KeyboardInterrupt:
            immediate_exit(signal.SIGINT)
    if signal_state.shutdown_started is None:
        # a shutdown by some other means - the exit command -
        # gets the same grace against a repeat signal
        signal_state.shutdown_started = time.monotonic()

    if opts.profile:
        yappi.get_func_stats().print_all()
        yappi.get_thread_stats().print_all()

    # this loop executes after leaving the above loop and is for cleanup on exit
    for (m, pm) in mpstate.modules:
        if hasattr(m, 'unload'):
            print("Unloading module %s" % m.name)
            try:
                m.unload()
            except Exception as ex:
                # e.g. its child process was already killed by the
                # same Ctrl-C; that must not cost us the other modules
                print("Unloading module %s failed: %s" % (m.name, ex))

    sys.exit(mpstate.status.exit_code)
