"""
    MAVProxy geofence module

AP_FLAKE8_CLEAN
"""
import copy
import time

from pymavlink import mavextra
from pymavlink import mavutil
from pymavlink import mavwp

from MAVProxy.modules.lib import mission_item_protocol
from MAVProxy.modules.lib import mp_util

if mp_util.has_wxpython:
    from MAVProxy.modules.lib.mp_menu import MPMenuCallTextDialog
    from MAVProxy.modules.lib.mp_menu import MPMenuItem

DEFAULT_CIRCLE_SIZE = 500

# pymavlink may not yet carry the enumeration entry for the
# home-centred inclusion circle.  Fall back to its known value (from
# development.xml) so we don't raise AttributeError on older pymavlink:
MAV_CMD_NAV_FENCE_HOME_CIRCLE_INCLUSION = getattr(
    mavutil.mavlink, "MAV_CMD_NAV_FENCE_HOME_CIRCLE_INCLUSION", 5005)

# likewise MAV_CMD_NAV_SET_FENCE_ACTION and the MAV_FENCE_ACTION enumeration
# (development.xml), which give a fence area its breach actions:
MAV_CMD_NAV_SET_FENCE_ACTION = getattr(
    mavutil.mavlink, "MAV_CMD_NAV_SET_FENCE_ACTION", 5006)
MAV_FENCE_ACTION_NAMES = {
    0: "DEFAULT",
    1: "REPORT",
    2: "HOLD",
    3: "GOTO_RETURN_POINT",
    4: "BREADCRUMB_RETURN",
    5: "RTL",
    6: "LAND",
    7: "DESCEND",
    8: "TERMINATE",
    9: "CONTINGENCY",
}
if "MAV_FENCE_ACTION" in mavutil.mavlink.enums:
    MAV_FENCE_ACTION_NAMES = {
        value: entry.name[len("MAV_FENCE_ACTION_"):]
        for (value, entry) in mavutil.mavlink.enums["MAV_FENCE_ACTION"].items()
        if entry.name.startswith("MAV_FENCE_ACTION_") and not entry.name.endswith("_ENUM_END")
    }
MAV_FENCE_ACTION_DEFAULT = 0
# other names accepted for actions: SmartRTL is ArduPilot's breadcrumb return
FENCE_ACTION_ALIASES = {
    "SMART_RTL": "BREADCRUMB_RETURN",
}
# number of actions MAV_CMD_NAV_SET_FENCE_ACTION carries (params 1-3)
NUM_FENCE_ACTIONS = 3


def fence_action_name(value):
    '''returns the name of a MAV_FENCE_ACTION value'''
    return MAV_FENCE_ACTION_NAMES.get(int(value), str(int(value)))


def parse_fence_action(text):
    '''returns the MAV_FENCE_ACTION value named (or numbered) by text, or None'''
    name = text.upper()
    if name.startswith("MAV_FENCE_ACTION_"):
        name = name[len("MAV_FENCE_ACTION_"):]
    name = FENCE_ACTION_ALIASES.get(name, name)
    for (value, n) in MAV_FENCE_ACTION_NAMES.items():
        if n == name:
            return value
    try:
        return int(text)
    except ValueError:
        return None


class FenceModule(mission_item_protocol.MissionItemProtocolModule):
    '''uses common MISSION_ITEM protocol base class to provide fence
    upload/download
    '''

    def __init__(self, mpstate):
        super().__init__(mpstate, "fence", "fence point management (new)", public=True)
        self.present = False
        self.enabled = False
        self.healthy = True

    def gui_menu_items(self):
        ret = super().gui_menu_items()
        ret.extend([
            MPMenuItem(
                'Add Inclusion Circle', 'Add Inclusion Circle', '# fence addcircle inc ',
                handler=MPMenuCallTextDialog(
                    title='Radius (m)',
                    default=DEFAULT_CIRCLE_SIZE
                )
            ),
            MPMenuItem(
                'Add Exclusion Circle', 'Add Exclusion Circle', '# fence addcircle exc ',
                handler=MPMenuCallTextDialog(
                    title='Radius (m)',
                    default=DEFAULT_CIRCLE_SIZE
                )
            ),
            MPMenuItem(
                'Draw Inclusion Poly', 'Draw Inclusion Poly', '# fence draw inc ',
            ),
            MPMenuItem(
                'Draw Exclusion Poly', 'Draw Exclusion Poly', '# fence draw exc ',
            ),
            MPMenuItem(
                'Add Return Point', 'Add Return Point', '# fence addreturnpoint',
            ),
            MPMenuItem(
                'Add Home Centered Inclusion Circle', 'Add Home Inclusion Circle', '# fence addhomecircle ',
                handler=MPMenuCallTextDialog(
                    title='Radius (m)',
                    default=DEFAULT_CIRCLE_SIZE
                )
            ),
        ])
        return ret

    def command_name(self):
        '''command-line command name'''
        return "fence"

    # def fence_point(self, i):
    #     return self.wploader.fence_point(i)

    def count(self):
        '''return number of waypoints'''
        return self.wploader.count()

    def circles_of_type(self, t):
        '''return a list of Circle fences of a specific type - a single
        MISSION_ITEM'''
        ret = []
        loader = self.wploader
        for i in range(0, loader.count()):
            p = loader.item(i)
            if p is None:
                print("Bad loader item (%u)" % i)
                return []
            if p.command != t:
                continue
            ret.append(p)

        return ret

    def inclusion_circles(self):
        '''return a list of Circle inclusion fences - a single MISSION_ITEM each'''
        return self.circles_of_type(mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION)

    def home_inclusion_circles(self):
        '''return a list of around-home Circle inclusion fences - a single MISSION_ITEM each'''
        return self.circles_of_type(MAV_CMD_NAV_FENCE_HOME_CIRCLE_INCLUSION)

    def exclusion_circles(self):
        '''return a list of Circle exclusion fences - a single MISSION_ITEM each'''
        return self.circles_of_type(mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION)

    def polygons_of_type(self, t):
        '''return a list of polygon fences of a specific type - each a list of
        items'''
        ret = []
        loader = self.wploader
        state_outside = 99
        state_inside = 98
        current_polygon = []
        current_expected_length = 0
        state = state_outside
        for i in range(0, loader.count()):
            p = loader.item(i)
            if p is None:
                print("Bad loader item (%u)" % i)
                return []
            if p.command == t:
                # sanity checks:
                if p.param1 < 3:
                    print("Bad vertex count (%u) in seq=%u" % (p.param1, p.seq))
                    continue
                if state == state_outside:
                    # starting a new polygon
                    state = state_inside
                    current_expected_length = p.param1
                    current_polygon = []
                    current_polygon.append(p)
                    continue
                if state == state_inside:
                    # if the count is different and we're in state
                    # inside then the current polygon is invalid.
                    # Discard it.
                    if p.param1 != current_expected_length:
                        print("Short polygon found, discarding")
                        current_expected_length = p.param1
                        current_polygon = []
                        current_polygon.append(p)
                        continue
                    current_polygon.append(p)
                    if len(current_polygon) == current_expected_length:
                        ret.append(current_polygon)
                        state = state_outside
                    continue
                print("Unknown state (%s)" % str(state))
            else:
                if state == state_inside:
                    if len(current_polygon) != current_expected_length:
                        print("Short polygon found")
                    else:
                        ret.append(current_polygon)
                    state = state_outside
                    continue
                if state == state_outside:
                    continue
                print("Unknown state (%s)" % str(state))
        return ret

    def inclusion_polygons(self):
        '''return a list of polygon inclusion fences - each a list of items'''
        return self.polygons_of_type(mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION)

    def exclusion_polygons(self):
        '''return a list of polygon exclusion fences - each a list of items'''
        return self.polygons_of_type(mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION)

    def returnpoint(self):
        '''return a return point if one exists'''
        loader = self.wploader
        for i in range(0, loader.count()):
            p = loader.item(i)
            if p is None:
                print("Bad loader item (%u)" % i)
                return []
            if p.command != mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT:
                continue
            return p
        return None

    def mission_ftp_name(self):
        return "@MISSION/fence.dat"

    @staticmethod
    def loader_class():
        return mavwp.MissionItemProtocol_Fence

    def mav_mission_type(self):
        return mavutil.mavlink.MAV_MISSION_TYPE_FENCE

    def itemstype(self):
        '''returns description of items in the plural'''
        return 'fence items'

    def itemtype(self):
        '''returns description of item'''
        return 'fence item'

    def handle_sys_status(self, m):
        '''function to handle SYS_STATUS packets, used by both old and new module'''
        bits = mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE

        present = ((m.onboard_control_sensors_present & bits) == bits)
        if self.present is False and present is True:
            self.say("fence present")
        elif self.present is True and present is False:
            self.say("fence removed")
        self.present = present

        enabled = ((m.onboard_control_sensors_enabled & bits) == bits)
        if self.enabled is False and enabled is True:
            self.say("fence enabled")
        elif self.enabled is True and enabled is False:
            self.say("fence disabled")
        self.enabled = enabled

        healthy = ((m.onboard_control_sensors_health & bits) == bits)
        if self.healthy is False and healthy is True:
            self.say("fence OK")
        elif self.healthy is True and healthy is False:
            self.say("fence breach")
        self.healthy = healthy

        # console output for fence:
        if not self.present:
            self.console.set_status('Fence', 'FEN', row=0, fg='black')
        elif self.enabled is False:
            self.console.set_status('Fence', 'FEN', row=0, fg='grey')
        elif self.enabled is True and self.healthy is True:
            self.console.set_status('Fence', 'FEN', row=0, fg='green')
        elif self.enabled is True and self.healthy is False:
            self.console.set_status('Fence', 'FEN', row=0, fg='red')

    def mavlink_packet(self, m):
        if m.get_type() == 'SYS_STATUS' and self.message_is_from_primary_vehicle(m):
            self.handle_sys_status(m)
        super().mavlink_packet(m)

    def apply_function_to_points(self, function):
        if not self.check_have_list():
            return
        for i in range(self.wploader.count()):
            item = self.wploader.item(i)
            if item.command in (MAV_CMD_NAV_SET_FENCE_ACTION, MAV_CMD_NAV_FENCE_HOME_CIRCLE_INCLUSION):
                # no position of its own
                continue
            function(i, item)

    def fence_draw_callback(self, points):
        '''callback from drawing a fence'''

        self.add_polyfence(self.drawing_fence_type, points)

    def add_polyfence(self, fence_type, points):
        if len(points) < 3:
            print("Too few points")
            return
        items = []
        for p in points:
            m = mavutil.mavlink.MAVLink_mission_item_int_message(
                self.target_system,
                self.target_component,
                0,    # seq
                mavutil.mavlink.MAV_FRAME_GLOBAL,    # frame
                fence_type,    # command
                0,    # current
                0,    # autocontinue
                len(points), # param1,
                0.0,  # param2,
                0.0,  # param3
                0.0,  # param4
                int(p[0]*1e7),  # x (latitude)
                int(p[1]*1e7),  # y (longitude)
                0,                     # z (altitude)
                self.mav_mission_type(),
            )
            items.append(m)

        self.append(items)
        self.push_to_vehicle()

    def push_to_vehicle(self):
        self.send_all_items()
        self.wploader.last_change = time.time()

    def cmd_draw(self, args):
        '''convenience / compatability / slow learner command to work like the
        old module - i.e. a single inclusion polyfence'''
        # TODO: emit this only if there actually are complex fences:
        if not self.check_have_list():
            return

        if len(args) == 0:
            print("WARNING!  You want 'fence draw inc' or 'fence draw exc'")
            return
        if args[0] in ("inc", "inclusion"):
            self.drawing_fence_type = mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION
            draw_colour = (128, 128, 255)
        elif args[0] in ("exc", "exclusion"):
            self.drawing_fence_type = mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION
            draw_colour = (255, 128, 128)
        else:
            print("fence draw <inc|inclusion|exc|exclusion>")
            return

        if 'draw_lines' not in self.mpstate.map_functions:
            print("No map drawing available")
            return

        self.mpstate.map_functions['draw_lines'](self.fence_draw_callback,
                                                 colour=draw_colour)
        print("Drawing fence on map")

    def cmd_addcircle(self, args):
        '''adds a circle to the map click position of specific type/radius'''
        if not self.check_have_list():
            return
        if len(args) < 2:
            print("Usage: fence setcircle inclusion|exclusion RADIUS")
            return
        t = args[0]
        radius = float(args[1])

        latlon = self.mpstate.click_location
        if latlon is None:
            print("No click position available")
            return

        if t in ["inclusion", "inc"]:
            command = mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION
        elif t in ["exclusion", "exc"]:
            command = mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION
        else:
            print("%s is not one of inclusion|exclusion" % t)
            return

        m = mavutil.mavlink.MAVLink_mission_item_int_message(
            self.target_system,
            self.target_component,
            0,    # seq
            mavutil.mavlink.MAV_FRAME_GLOBAL,    # frame
            command,    # command
            0,    # current
            0,    # autocontinue
            radius, # param1,
            0.0,  # param2,
            0.0,  # param3
            0.0,  # param4
            int(latlon[0] * 1e7),  # x (latitude)
            int(latlon[1] * 1e7),  # y (longitude)
            0,                     # z (altitude)
            self.mav_mission_type(),
        )
        self.append(m)
        self.send_all_items()

    def cmd_addhomecircle(self, args):
        '''adds a home-centered circle to the map with given radius'''
        if not self.check_have_list():
            return
        if len(args) < 1:
            print("Usage: fence addhomecircle RADIUS")
            return
        radius = float(args[0])

        m = mavutil.mavlink.MAVLink_mission_item_int_message(
            self.target_system,
            self.target_component,
            0,  # seq
            mavutil.mavlink.MAV_FRAME_GLOBAL,  # frame
            MAV_CMD_NAV_FENCE_HOME_CIRCLE_INCLUSION,  # command
            0,    # current
            0,    # autocontinue
            radius, # param1,
            0.0,  # param2,
            0.0,  # param3
            0.0,  # param4
            0,  # x (latitude), ignored
            0,  # y (longitude), ignored
            0,  # z (altitude)
            self.mav_mission_type(),
        )
        self.append(m)
        self.send_all_items()

    def cmd_addreturnpoint(self, args):
        '''adds a returnpoint at the map click location'''
        if not self.check_have_list():
            return
        latlon = self.mpstate.click_location
        m = mavutil.mavlink.MAVLink_mission_item_int_message(
            self.target_system,
            self.target_component,
            0,    # seq
            mavutil.mavlink.MAV_FRAME_GLOBAL,    # frame
            mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT,    # command
            0,    # current
            0,    # autocontinue
            0, # param1,
            0.0,  # param2,
            0.0,  # param3
            0.0,  # param4
            int(latlon[0] * 1e7),  # x (latitude)
            int(latlon[1] * 1e7),  # y (longitude)
            0,                     # z (altitude)
            self.mav_mission_type(),
        )
        self.append(m)
        self.send_all_items()

    def cmd_addpoly(self, args):
        '''adds a number of waypoints equally spaced around a circle around
        click point

        '''
        if not self.check_have_list():
            return
        if len(args) < 1:
            print("Need at least 1 argument (<inclusion|inc|exclusion|exc>", "<radius>" "<pointcount>", "<rotation>")
            return
        t = args[0]
        count = 4
        radius = 20
        rotation = 0
        if len(args) > 1:
            radius = float(args[1])
        if len(args) > 2:
            count = int(args[2])
        if len(args) > 3:
            rotation = float(args[3])

        if count < 3:
            print("Invalid count (%s)" % str(count))
            return
        if radius <= 0:
            print("Invalid radius (%s)" % str(radius))
            return

        latlon = self.mpstate.click_location
        if latlon is None:
            print("No map click position available")
            return

        if t in ["inclusion", "inc"]:
            command = mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION
        elif t in ["exclusion", "exc"]:
            command = mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION
        else:
            print("%s is not one of inclusion|exclusion" % t)
            return

        items = []
        for i in range(0, count):
            (lat, lon) = mavextra.gps_newpos(latlon[0],
                                             latlon[1],
                                             360/float(count)*i + rotation,
                                             radius)

            m = mavutil.mavlink.MAVLink_mission_item_int_message(
                self.target_system,
                self.target_component,
                0,    # seq
                mavutil.mavlink.MAV_FRAME_GLOBAL,    # frame
                command,    # command
                0,    # current
                0,    # autocontinue
                count, # param1,
                0.0,  # param2,
                0.0,  # param3
                0.0,  # param4
                int(lat*1e7),  # x (latitude)
                int(lon*1e7),  # y (longitude)
                0,                     # z (altitude)
                self.mav_mission_type(),
            )
            items.append(m)

        for m in items:
            self.append(m)
        self.send_all_items()

    def area_start_seq(self, seq):
        '''returns the sequence number of the item starting the circle or
        polygon which includes item seq, or None'''
        if seq < 0 or seq >= self.wploader.count():
            return None
        item = self.wploader.item(seq)
        if item is None:
            return None
        if self.is_circle_item(item):
            return seq
        if self.is_polygon_item(item):
            for polygon in self.polygons_of_type(item.command):
                if polygon[0].seq <= seq <= polygon[-1].seq:
                    return polygon[0].seq
        return None

    def action_item_for(self, start_seq):
        '''returns the MAV_CMD_NAV_SET_FENCE_ACTION item giving the breach
        actions of the area starting at start_seq, or None'''
        if start_seq < 1:
            return None
        item = self.wploader.item(start_seq-1)
        if item is None or item.command != MAV_CMD_NAV_SET_FENCE_ACTION:
            return None
        return item

    def area_actions(self, start_seq):
        '''returns the list of breach actions of the area starting at
        start_seq; empty if it has none of its own'''
        item = self.action_item_for(start_seq)
        if item is None:
            return []
        ret = []
        for p in item.param1, item.param2, item.param3:
            if p != p or int(p) == MAV_FENCE_ACTION_DEFAULT:  # NaN or DEFAULT ends the list
                break
            ret.append(int(p))
        return ret

    def area_actions_string(self, start_seq):
        '''returns the breach actions of an area as text, e.g. "RTL>LAND"'''
        return ">".join([fence_action_name(a) for a in self.area_actions(start_seq)])

    def cmd_setaction(self, args):
        '''give a circle or polygon its breach actions'''
        if len(args) < 2 or len(args) > 1 + NUM_FENCE_ACTIONS:
            print("Usage: fence setaction SEQ ACTION [FALLBACK [FALLBACK]]")
            print("ACTION is one of: %s" % " ".join(sorted(MAV_FENCE_ACTION_NAMES.values())))
            return
        self.setaction(int(args[0]), args[1:])

    def setaction(self, seq, action_args):
        '''give the circle or polygon including item seq its breach actions'''
        actions = []
        for a in action_args:
            value = parse_fence_action(a)
            if value is None:
                print("Unknown fence action (%s)" % a)
                return
            actions.append(value)
        if MAV_FENCE_ACTION_DEFAULT in actions:
            # DEFAULT ends the list, so only DEFAULT may follow it
            first = actions.index(MAV_FENCE_ACTION_DEFAULT)
            if any(a != MAV_FENCE_ACTION_DEFAULT for a in actions[first:]):
                print("DEFAULT ends the list of fence actions; no action may follow it")
                return
            if first == 0:
                # no actions of its own, which needs no item
                self.clearaction(seq)
                return
        while len(actions) < NUM_FENCE_ACTIONS:
            actions.append(MAV_FENCE_ACTION_DEFAULT)
        if not self.check_have_list():
            return
        start_seq = self.area_start_seq(seq)
        if start_seq is None:
            print("Item %u is not part of a circle or polygon" % seq)
            return
        item = self.action_item_for(start_seq)
        if item is not None:
            (item.param1, item.param2, item.param3) = actions
            item.frame = mavutil.mavlink.MAV_FRAME_GLOBAL
            self.wploader.last_change = time.time()
        else:
            m = mavutil.mavlink.MAVLink_mission_item_int_message(
                self.target_system,
                self.target_component,
                0,    # seq
                mavutil.mavlink.MAV_FRAME_GLOBAL,    # frame
                MAV_CMD_NAV_SET_FENCE_ACTION,    # command
                0,    # current
                0,    # autocontinue
                actions[0],  # param1,
                actions[1],  # param2,
                actions[2],  # param3
                0.0,  # param4
                0,    # x
                0,    # y
                0,    # z
                self.mav_mission_type(),
            )
            self.wploader.insert(start_seq, m)
            self.wploader.expected_count += 1
        self.send_all_items()

    def cmd_clearaction(self, args):
        '''remove the breach actions of a circle or polygon'''
        if len(args) != 1:
            print("Usage: fence clearaction SEQ")
            return
        self.clearaction(int(args[0]))

    def setaction_at(self, seq, index, action):
        '''sets breach action number index (0 is the action, 1 and 2 its
        fallbacks) of the circle or polygon including item seq.
        MAV_FENCE_ACTION_DEFAULT ends the list there'''
        start_seq = self.area_start_seq(seq)
        if start_seq is None:
            print("Item %u is not part of a circle or polygon" % seq)
            return
        actions = self.area_actions(start_seq)
        if index > len(actions):
            print("Set the %s first" % ["breach action", "fallback action"][len(actions)])
            return
        if action == MAV_FENCE_ACTION_DEFAULT:
            actions = actions[:index]
        else:
            actions = actions[:index] + [action] + actions[index+1:]
        if len(actions) == 0:
            self.clearaction(seq)
            return
        self.setaction(seq, [str(a) for a in actions])

    def clearaction(self, seq):
        '''remove the breach actions of the circle or polygon including item seq'''
        if not self.check_have_list():
            return
        start_seq = self.area_start_seq(seq)
        if start_seq is None:
            print("Item %u is not part of a circle or polygon" % seq)
            return
        item = self.action_item_for(start_seq)
        if item is None:
            print("Item %u has no breach actions" % seq)
            return
        self.wploader.remove(item)
        self.wploader.expected_count -= 1
        self.send_all_items()

    def cmd_actions(self, args):
        '''list the circles and polygons with their breach actions'''
        if not self.check_have_list():
            return
        polygon_starts = set()
        for t in (mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
                  mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION):
            for polygon in self.polygons_of_type(t):
                polygon_starts.add(polygon[0].seq)
        names = {
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION: "inclusion circle",
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION: "exclusion circle",
            MAV_CMD_NAV_FENCE_HOME_CIRCLE_INCLUSION: "home inclusion circle",
            mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION: "inclusion polygon",
            mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION: "exclusion polygon",
        }
        for i in range(self.wploader.count()):
            item = self.wploader.item(i)
            if not (self.is_circle_item(item) or i in polygon_starts):
                continue
            actions = self.area_actions_string(i)
            if actions == "":
                actions = "(FENCE_ACTION)"
            print("%u %s: %s" % (i, names[item.command], actions))

    def remove_area_items(self, items):
        '''remove the items of a circle or polygon, and its breach actions'''
        action_item = self.action_item_for(items[0].seq)
        if action_item is not None:
            items = [action_item] + items
        self.wploader.remove(items)
        self.wploader.expected_count -= len(items)
        self.wploader.last_change = time.time()
        self.send_all_items()

    def cmd_remove(self, args):
        '''deny remove on fence - requires renumbering etc etc'''
        print("remove is not currently supported for fence.  Try removepolygon_point or removecircle")
        if not self.check_have_list():
            return

    def removereturnpoint(self, seq):
        '''remove returnpoint at offset seq'''
        if not self.check_have_list():
            return
        item = self.wploader.item(seq)
        if item is None:
            print("No item %s" % str(seq))
            return

        if item.command != mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT:
            print("Item %u is not a return point" % seq)
            return
        self.wploader.remove(item)
        self.wploader.expected_count -= 1
        self.wploader.last_change = time.time()
        self.send_all_items()

    def cmd_setcircleradius(self, args):
        if len(args) < 1:
            print("fence setcircleradius INDEX RADIUS")
            return

        if len(args) < 2:
            # this one will use the click position:
            self.setcircleradius(int(args[0]))
            return

        self.setcircleradius(int(args[0]), radius=float(args[1]))

    def cmd_movecircle(self, args):
        self.movecircle(int(args[0]))

    def removecircle(self, seq):
        '''remove circle at offset seq'''
        if not self.check_have_list():
            return
        item = self.wploader.item(seq)
        if item is None:
            print("No item %s" % str(seq))
            return

        if not self.is_circle_item(item):
            print("Item %u is not a circle" % seq)
            return
        self.remove_area_items([item])

    def movecircle(self, seq):
        '''moves circle at polygon_start_seqence to map click point
        '''
        if not self.check_have_list():
            return

        item = self.wploader.item(seq)
        if item is None:
            print("No item %s" % str(seq))
            return

        if not self.is_circle_item(item):
            print("Item %u is not a circle" % seq)
            return

        latlon = self.mpstate.click_location
        if latlon is None:
            print("No map click position available")
            return

        moving_item = self.wploader.item(seq)
        moving_item.x = latlon[0]
        moving_item.y = latlon[1]
        if moving_item.get_type() == "MISSION_ITEM_INT":
            moving_item.x *= 1e7
            moving_item.y *= 1e7
            moving_item.x = int(moving_item.x)
            moving_item.y = int(moving_item.y)

        self.wploader.set(moving_item, moving_item.seq)
        self.wploader.last_change = time.time()

        self.send_single_waypoint(moving_item.seq)

    def setcircleradius(self, seq, radius=None):
        '''change radius of circle at seq to radius
        '''
        if not self.check_have_list():
            return

        item = self.wploader.item(seq)
        if item is None:
            print("No item %s" % str(seq))
            return

        if not self.is_circle_item(item):
            print("Item %u is not a circle" % seq)
            return

        if radius is None:
            # calculate radius from clock position:
            latlon = self.mpstate.click_location
            if latlon is None:
                print("No click position available")
                return
            item_x = item.x
            item_y = item.y
            if item.get_type() == 'MISSION_ITEM_INT':
                item_x *= 1e-7
                item_y *= 1e-7
            radius = mavextra.distance_lat_lon(latlon[0], latlon[1], item_x, item_y)
        elif radius <= 0:
            print("radius must be positive")
            return

        changing_item = self.wploader.item(seq)
        changing_item.param1 = radius

        self.wploader.set(changing_item, changing_item.seq)
        self.wploader.last_change = time.time()

        self.send_single_waypoint(changing_item.seq)

    def is_circle_item(self, item):
        return item.command in [
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION,
            MAV_CMD_NAV_FENCE_HOME_CIRCLE_INCLUSION,
        ]

    def find_polygon_point(self, polygon_start_seq, item_offset):
        '''find polygon point selected on map
        returns first_item, item_offset
        '''
        first_item = self.wploader.item(polygon_start_seq)
        if first_item is None:
            print("No item at %u" % polygon_start_seq)
            return None, None
        if not self.is_polygon_item(first_item):
            print("Item %u is not a polygon vertex" % polygon_start_seq)
            return None, None
        original_count = int(first_item.param1)
        if item_offset == original_count:
            # selecting closing point on polygon selects first point
            item_offset = 0
        if item_offset > original_count:
            print("Out-of-range point")
            return None, None

        return first_item, item_offset

    def removepolygon_point(self, polygon_start_seq, item_offset):
        '''removes item at offset item_offset from the polygon starting at
        polygon_start_seq'''
        if not self.check_have_list():
            return

        items_to_set = []

        first_item, item_offset = self.find_polygon_point(polygon_start_seq, item_offset)
        if first_item is None:
            return
        original_count = int(first_item.param1)
        if original_count <= 3:
            print("Too few points to remove one")
            return

        dead_item_walking = self.wploader.item(polygon_start_seq + item_offset)

        # must reduce count in each of the polygons:
        for i in range(int(first_item.param1)):
            item = self.wploader.item(polygon_start_seq+i)
            if int(item.param1) != original_count:
                print("Invalid polygon starting at %u (count=%u), point %u (count=%u)" %
                      (polygon_start_seq, original_count, i, int(item.param1)))
                return
            item.param1 = item.param1 - 1
            items_to_set.append(item)

        for item in items_to_set:
            w = item
            self.wploader.set(w, w.seq)

        self.wploader.remove(dead_item_walking)
        self.wploader.expected_count -= 1
        self.wploader.last_change = time.time()
        self.send_all_items()

    def addpolygon_point(self, polygon_start_seq, item_offset):
        '''adds item at offset item_offset into the polygon starting at
        polygon_start_seq'''

        if not self.check_have_list():
            return

        items_to_set = []

        first_item = self.wploader.item(polygon_start_seq)
        if (first_item.command not in [
                mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION,
                mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION
        ]):
            print("Item %u is not a polygon vertex" % polygon_start_seq)
            return
        original_count = int(first_item.param1)
        if item_offset >= original_count:
            print("Out-of-range point")
            return

        # increase count in each of the polygon vertexes:
        for i in range(int(first_item.param1)):
            item = self.wploader.item(polygon_start_seq+i)
            if int(item.param1) != original_count:
                print("Invalid polygon starting at %u (count=%u), point %u (count=%u)" %
                      (polygon_start_seq, original_count, i, int(item.param1)))
                return
            item.param1 = item.param1 + 1
            items_to_set.append(item)

        for item in items_to_set:
            w = item
            self.wploader.set(w, w.seq)

        old_item = self.wploader.item(polygon_start_seq + item_offset)
        new_item = copy.copy(old_item)
        # reset latitude and longitude of new item to be half-way
        # between it and the preceeding point
        if item_offset == 0:
            prev_item_offset = original_count-1
        else:
            prev_item_offset = item_offset - 1
        prev_item = self.wploader.item(polygon_start_seq + prev_item_offset)
        new_item.x = (old_item.x + prev_item.x)/2
        new_item.y = (old_item.y + prev_item.y)/2
        self.wploader.insert(polygon_start_seq + item_offset, new_item)
        self.wploader.expected_count += 1
        self.wploader.last_change = time.time()
        self.send_all_items()

    def is_polygon_item(self, item):
        return item.command in [
            mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION,
            mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
        ]

    def cmd_removepolygon(self, args):
        self.removepolygon(int(args[0]))

    def removepolygon(self, seq):
        '''remove polygon at offset seq'''
        if not self.check_have_list():
            return

        first_item = self.wploader.item(seq)
        if first_item is None:
            print("Invalid item sequence number (%s)" % seq)
            return
        if not self.is_polygon_item(first_item):
            print("Item %u is not a polygon vertex" % seq)
            return

        items_to_remove = []
        for i in range(int(first_item.param1)):
            item = self.wploader.item(seq+i)
            if item is None:
                print("No item %s" % str(i))
                return
            if item.param1 != first_item.param1:
                print("Invalid polygon starting at %u (count=%u), point %u (count=%u)" %
                      (seq, int(first_item.param1), i, int(item.param1)))
                return
            if not self.is_polygon_item(item):
                print("Item %u point %u is not a polygon vertex" % (seq, i))
                return
            items_to_remove.append(item)

        self.remove_area_items(items_to_remove)

    def cmd_movepolypoint(self, args):
        '''moves item at offset item_offset in polygon starting at
        polygon_start_seqence to map click point'''
        if not self.check_have_list():
            return

        if len(args) < 2:
            print("Need first polygon point and vertex offset")
            return
        polygon_start_seq = int(args[0])
        item_offset = int(args[1])
        first_item, item_offset = self.find_polygon_point(polygon_start_seq, item_offset)
        if first_item is None:
            return

        latlon = self.mpstate.click_location
        if latlon is None:
            print("No map click position available")
            return

        moving_item = self.wploader.item(polygon_start_seq + item_offset)
        moving_item.x = latlon[0]
        moving_item.y = latlon[1]
        if moving_item.get_type() == "MISSION_ITEM_INT":
            moving_item.x *= 1e7
            moving_item.y *= 1e7
            moving_item.x = int(moving_item.x)
            moving_item.y = int(moving_item.y)

        self.wploader.set(moving_item, moving_item.seq)
        self.wploader.last_change = time.time()

        self.send_single_waypoint(moving_item.seq)

    def set_fence_enabled(self, do_enable):
        '''Enable or disable fence'''
        self.master.mav.command_long_send(
            self.target_system,
            self.target_component,
            mavutil.mavlink.MAV_CMD_DO_FENCE_ENABLE,
            0,
            do_enable,
            0,
            0,
            0,
            0,
            0,
            0)

    def cmd_enable(self, args):
        '''enable fence'''
        self.set_fence_enabled(1)

    def cmd_disable(self, args):
        '''disable fence'''
        self.set_fence_enabled(0)

    def commands(self):
        '''returns map from command name to handling function'''
        ret = super().commands()
        ret.update({
            'addcircle': (self.cmd_addcircle, ["<inclusion|inc|exclusion|exc>", "RADIUS"]),
            'addhomecircle': (self.cmd_addhomecircle, ["RADIUS"]),
            'movecircle': (self.cmd_movecircle, []),
            'setcircleradius': (self.cmd_setcircleradius, ["seq radius"]),
            'addpoly': (self.cmd_addpoly, ["<inclusion|inc|exclusion|exc>", "<radius>" "<pointcount>", "<rotation>"]),
            'movepolypoint': (self.cmd_movepolypoint, ["POLY_FIRSTPOINT", "POINT_OFFSET"]),
            'addreturnpoint': (self.cmd_addreturnpoint, []),
            'enable': self.cmd_enable,
            'disable': self.cmd_disable,
            'draw': self.cmd_draw,
            'removepolygon': (self.cmd_removepolygon, ["POLY_FIRSTPOINT"]),
            'setaction': (self.cmd_setaction, ["SEQ", "ACTION", "(FALLBACK)", "(FALLBACK)"]),
            'clearaction': (self.cmd_clearaction, ["SEQ"]),
            'actions': self.cmd_actions,
        })
        return ret


def init(mpstate):
    '''initialise module'''
    # see if pymavlink is new enough to support new protocols:
    oldmodule = "fenceitem_protocol"
    try:
        mavwp.MissionItemProtocol_Fence
    except AttributeError:
        print("pymavlink too old; using old %s module" % oldmodule)
        mpstate.load_module(oldmodule)
        for (m, pm) in mpstate.modules:
            if m.name == "fence":
                return m
        return None

    return FenceModule(mpstate)
