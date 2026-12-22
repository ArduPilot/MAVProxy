import time
from pymavlink import mavutil
import traceback
import sys

class MPModule(object):
    '''
    The base class for all modules
    '''

    def __init__(self, mpstate, name, description=None, public=False, multi_instance=False, multi_vehicle=False):
        '''
        Constructor

        if public is true other modules can find this module instance with module('name')
        '''
        self.mpstate = mpstate
        self.name = name
        self.needs_unloading = False
        self.multi_instance = multi_instance
        self.multi_vehicle = multi_vehicle
        self.named_float_seq = 0

        if description is None:
            self.description = name + " handling"
        else:
            self.description = description
        if multi_instance:
            if not name in mpstate.multi_instance:
                mpstate.multi_instance[name] = []
                mpstate.instance_count[name] = 0
            mpstate.multi_instance[name].append(self)
            mpstate.instance_count[name] += 1
            self.instance = mpstate.instance_count[name]
            if self.instance > 1:
                # make the name distincitive, so self.module('map2') works
                self.name += str(self.instance)
        if public:
            mpstate.public_modules[self.name] = self

    #
    # Overridable hooks follow...
    #

    def idle_task(self):
        pass

    def unload(self):
        if self.multi_instance and self.name in self.mpstate.multi_instance:
            self.mpstate.multi_instance.pop(self.name)

    def unknown_command(self, args):
        '''Return True if we have handled the unknown command'''
        return False

    def mavlink_packet(self, packet):
        pass

    #
    # Methods for subclass use
    #

    def module(self, name):
        '''Find a public module (most modules are private)'''
        return self.mpstate.module(name)

    def module_matching(self, name):
        '''Find a list of modules matching a wildcard pattern'''
        import fnmatch
        ret = []
        for mname in self.mpstate.public_modules.keys():
            if fnmatch.fnmatch(mname, name):
                ret.append(self.mpstate.public_modules[mname])
        return ret

    def get_time(self):
        '''get time, using ATTITUDE.time_boot_ms if in SITL with SIM_SPEEDUP != 1'''
        systime = time.time() - self.mpstate.start_time_s
        if not self.mpstate.is_sitl:
            return systime
        try:
            speedup = int(self.get_mav_param('SIM_SPEEDUP',1))
        except Exception:
            return systime
        if speedup != 1:
            return self.mpstate.attitude_time_s
        return systime

    @property
    def console(self):
        return self.mpstate.console

    @property
    def status(self):
        return self.mpstate.status

    @property
    def mav_param(self):
        return self.mpstate.mav_param

    @property
    def settings(self):
        return self.mpstate.settings

    @property
    def vehicle_type(self):
        return self.mpstate.vehicle_type

    @property
    def vehicle_name(self):
        return self.mpstate.vehicle_name

    @property
    def sitl_output(self):
        return self.mpstate.sitl_output

    @property
    def target_system(self):
        return self.settings.target_system

    @property
    def target_component(self):
        return self.settings.target_component

    @property
    def master(self):
        return self.mpstate.master()

    @property
    def continue_mode(self):
        return self.mpstate.continue_mode

    @property
    def logdir(self):
        return self.mpstate.status.logdir

    def say(self, msg, priority='important'):
        return self.mpstate.functions.say(msg)

    def get_mav_param(self, param_name, default=None):
        return self.mpstate.functions.get_mav_param(param_name, default)

    def default_circle_radius(self):
        '''the radius a circling mission item uses when it does not carry one
        of its own.

        This is the forward-flight loiter radius: vehicles without one (a
        multicopter, say) sit at the point rather than circling it, so None
        is the right answer for them and nothing should be drawn
        '''
        return self.get_mav_param('WP_LOITER_RAD')

    def param_set(self, name, value, retries=3):
        self.mpstate.functions.param_set(name, value, retries)

    def add_command(self, name, callback, description, completions=None):
        self.mpstate.command_map[name] = (callback, description)
        if completions is not None:
            self.mpstate.completions[name] = completions

    def remove_command(self, name):
        if name in self.mpstate.command_map:
            del self.mpstate.command_map[name]
        if name in self.mpstate.completions:
            del self.mpstate.completions[name]

    def add_completion_function(self, name, callback):
        self.mpstate.completion_functions[name] = callback

    def parse_key_value_args(self, args, valid_keys, values):
        '''split "key=value" arguments into the values dict.

        valid_keys maps each accepted (lower-case) key to a callable used
        to convert its value (e.g. int, float, str), so values ends up
        holding correctly-typed entries.  Returns True on success, or
        prints an error and returns False for an argument which is not in
        key=value form, an unknown key, or a value which will not convert.
        '''
        for arg in args:
            if '=' not in arg:
                print("Argument '%s' is not in key=value form" % arg)
                return False
            (key, value) = arg.split('=', 1)
            key = key.lower()
            if key not in valid_keys:
                print("Unknown argument '%s'" % key)
                return False
            try:
                values[key] = valid_keys[key](value)
            except ValueError:
                print("Invalid value '%s' for argument '%s'" % (value, key))
                return False
        return True

    def parse_key_value_spec(self, args, spec, values):
        '''parse "key=value" arguments according to an argument spec.

        spec is an ordered dict mapping each canonical key to a dict of
        facets; the facets used here are:
          type      callable used to convert the value (required)
          synonyms  list of alternative spellings folded onto this key
          required  if True, the key must be supplied
        Converted, synonym-folded values are stored in the values dict.
        Returns True on success, or prints an error and returns False.
        See parse_key_value_args() and format_key_value_help().
        '''
        valid_keys = {}
        for (key, facets) in spec.items():
            valid_keys[key] = facets['type']
            for synonym in facets.get('synonyms', []):
                valid_keys[synonym] = facets['type']

        if not self.parse_key_value_args(args, valid_keys, values):
            return False

        # fold each synonym onto its canonical key; an explicit canonical
        # key wins over a synonym if both were supplied
        for (key, facets) in spec.items():
            for synonym in facets.get('synonyms', []):
                if synonym in values:
                    synonym_value = values.pop(synonym)
                    if key not in values:
                        values[key] = synonym_value

        for (key, facets) in spec.items():
            if facets.get('required') and key not in values:
                print("%s is required" % key)
                return False
        return True

    def format_key_value_help(self, spec):
        '''return a list of aligned description lines for an argument spec.

        Each line describes one key (with any synonyms) and its help text,
        marking required keys.  See parse_key_value_spec().
        '''
        names = {}
        for (key, facets) in spec.items():
            names[key] = '/'.join([key] + facets.get('synonyms', []))
        width = max(len(n) for n in names.values())
        lines = []
        for (key, facets) in spec.items():
            text = facets.get('help', '')
            if facets.get('required'):
                text += ' (required)'
            lines.append("  %-*s  %s" % (width, names[key], text))
        return lines

    def flyto_frame_units(self):
        '''return a frame string and unit'''
        return "%s %s" % (self.settings.height_unit, self.settings.flytoframe)

    def flyto_frame(self, frame=None):
        '''return the MAVLink frame for a selection or the current Fly To setting'''
        if frame is None:
            frame = self.settings.flytoframe
        if frame == "AGL":
            return mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT
        if frame == "AMSL":
            return mavutil.mavlink.MAV_FRAME_GLOBAL
        return mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT

    def dist_string(self, val_meters):
        '''return a distance as a string'''
        if self.settings.dist_unit == 'nm':
            return "%.1fnm" % (val_meters * 0.000539957)
        if self.settings.dist_unit == 'miles':
            return "%.1fmiles" % (val_meters * 0.000621371)
        return "%um" % val_meters

    def height_convert_units(self, val_meters):
        '''return a height in configured units'''
        if self.settings.height_unit == 'feet':
            return val_meters * 3.28084
        return val_meters

    def height_convert_from_units(self, val):
        '''convert a height from configured units'''
        if self.settings.height_unit == 'feet':
            return val / 3.28084
        return val
    
    def height_string(self, val_meters):
        '''return a height as a string'''
        if self.settings.height_unit == 'feet':
            return "%uft" % (val_meters * 3.28084)
        return "%um" % val_meters

    def speed_convert_units(self, val_ms):
        '''return a speed in configured units'''
        if self.settings.speed_unit == 'knots':
            return val_ms * 1.94384
        elif self.settings.speed_unit == 'mph':
            return val_ms * 2.23694
        return val_ms

    def speed_string(self, val_ms):
        '''return a speed as a string'''
        if self.settings.speed_unit == 'knots':
            return "%ukn" % (val_ms * 1.94384)
        elif self.settings.speed_unit == 'mph':
            return "%umph" % (val_ms * 2.23694)
        return "%um/s" % val_ms

    def set_prompt(self, prompt):
        '''set prompt for command line'''
        if prompt and self.settings.vehicle_name:
            # add in optional vehicle name
            prompt = self.settings.vehicle_name + ':' + prompt
        self.mpstate.rl.set_prompt(prompt)
            
    @staticmethod
    def link_label(link):
        '''return a link label as a string'''
        if hasattr(link, 'label'):
            label = link.label
        else:
            label = str(link.linknum+1)
        return label

    def message_is_from_primary_vehicle(self, msg):
        '''see if a msg is from our primary vehicle'''
        sysid = msg.get_srcSystem()
        compid = msg.get_srcComponent()
        if ((self.target_system == 0 or self.target_system == sysid) and
           (self.target_component == 0 or self.target_component == compid)):
            return True
        return False

    def send_named_float(self, name, value):
        '''inject a NAMED_VALUE_FLOAT into the local master input, so it becomes available
           for graphs, logging and status command'''

        # use the ATTITUDE message for time stamp
        att = self.master.messages.get('ATTITUDE',None)
        if att is None:
            return
        msec = att.time_boot_ms
        ename = name.encode('ASCII')
        if len(ename) < 10:
            ename += bytes([0] * (10-len(ename)))
        m = self.master.mav.named_value_float_encode(msec, bytearray(ename), value)
        m.pack(self.master.mav)
        m._header.srcSystem = att._header.srcSystem
        m._header.srcComponent = mavutil.mavlink.MAV_COMP_ID_TELEMETRY_RADIO
        m._header.seq = self.named_float_seq
        self.named_float_seq = (self.named_float_seq+1) % 256
        m.name = name
        self.mpstate.module('link').master_callback(m, self.master)
    
    def get_exception_stacktrace(self, e):
        ret = "%s\n" % e
        ret += ''.join(traceback.format_exception(type(e), e, tb=e.__traceback__))
        return ret

