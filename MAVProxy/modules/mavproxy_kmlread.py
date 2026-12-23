#!/usr/bin/env python3
'''Module to add or clear kml layers on the map

Copyright Stephen Dade 2016
Released under the GNU GPL version 3 or later

AP_FLAKE8_CLEAN
'''

import copy
import random
import re

from pymavlink import mavutil

from MAVProxy.modules.lib import mp_module
from MAVProxy.modules.lib import mp_settings
# from MAVProxy.modules.lib.mp_settings import MPSetting
from MAVProxy.modules.mavproxy_map import mp_slipmap
from MAVProxy.modules.lib import mp_util
from MAVProxy.modules.lib import kmlread

if mp_util.has_wxpython:
    from MAVProxy.modules.lib.mp_menu import MPMenuCallFileDialog
    from MAVProxy.modules.lib.mp_menu import MPMenuCheckbox
    from MAVProxy.modules.lib.mp_menu import MPMenuItem
    from MAVProxy.modules.lib.mp_menu import MPMenuSeparator
    from MAVProxy.modules.lib.mp_menu import MPMenuSubMenu


def make_settings():
    '''the module's settings'''
    return mp_settings.MPSettings([
        # polygons which say how high the volume they bound goes are drawn
        # as that volume by maps which can draw one (the 3D map); otherwise
        # they are lines like any other polygon
        ('volumes', bool, False),
    ])


class KmlReadModule(mp_module.MPModule):
    def __init__(self, mpstate):
        super().__init__(mpstate, "kmlread", "Add kml or kmz layers to map", public=True)
        self.kml_settings = make_settings()
        self.add_command('kml', self.cmd_param, "kml map handling",
                         ["<clear|snapwp|snapfence>",
                          "<load> (FILENAME)", '<layers>',
                          'set (KMLSETTING)'])
        self.add_completion_function('(KMLSETTING)',
                                     self.kml_settings.completion)

        # allayers is all the loaded layers (slimap objects)
        # curlayers is only the layers displayed (checked) on the map (text list of layer names)
        self.allayers = []
        self.curlayers = []
        self.alltextlayers = []
        self.curtextlayers = []
        self.initialised_map_module = False
        self.menu_needs_refreshing = True
        self.map_objects = {}
        self.counter = 0
        self.last_change = 0

        # the fence manager
        self.snap_points = []

        # make the initial map menu
        if mp_util.has_wxpython:
            self.menu_fence = MPMenuSubMenu('Set Geofence', items=[])
            self.menu = MPMenuSubMenu(
                'KML Layers',
                items=[
                    MPMenuItem('Clear', 'Clear', '# kml clear'),
                ]
            )

    def cmd_param(self, args):
        '''control kml reading'''
        usage = "Usage: kml <clear | load (filename) | layers | toggle (layername) | colour (layername) (colour) | fence (inc|exc) (layername)> | snapfence | snapwp | set"  # noqa
        if len(args) < 1:
            print(usage)
            return
        elif args[0] == "clear":
            self.clearkml()
        elif args[0] == "snapwp":
            self.cmd_snap_wp(args[1:])
        elif args[0] == "snapfence":
            self.cmd_snap_fence(args[1:])
        elif args[0] == "load":
            if len(args) != 2:
                print("usage: kml load <filename>")
                return
            self.loadkml(args[1])
        elif args[0] == "layers":
            for layer in self.curlayers:
                print("Found layer: " + layer)
        elif args[0] == "toggle":
            self.togglekml(args[1])
        elif args[0] == "colour" or args[0] == "color":
            self.cmd_colour(args[1:])
        elif args[0] == "fence":
            self.fencekml(args[1:])
        elif args[0] == "set":
            before = [(name, self.kml_settings.get(name))
                      for name in self.kml_settings.list()]
            self.kml_settings.command(args[1:])
            after = [(name, self.kml_settings.get(name))
                     for name in self.kml_settings.list()]
            if after != before:
                # the objects are the same, but how a map draws them may
                # not be
                self.last_change += 1
        else:
            print(usage)
            return

    def cmd_snap_wp(self, args):
        '''snap waypoints to KML'''
        threshold = 10.0
        if len(args) > 0:
            threshold = float(args[0])
        wpmod = self.module('wp')
        wploader = wpmod.wploader
        changed = False
        for i in range(1, wploader.count()):
            w = wploader.wp(i)
            if not wploader.is_location_command(w.command):
                continue
            lat = w.x
            lon = w.y
            best = None
            best_dist = (threshold+1)*3
            for (snap_lat, snap_lon) in self.snap_points:
                dist = mp_util.gps_distance(lat, lon, snap_lat, snap_lon)
                if dist < best_dist:
                    best_dist = dist
                    best = (snap_lat, snap_lon)
            if best is not None and best_dist <= threshold:
                if w.x != best[0] or w.y != best[1]:
                    w.x = best[0]
                    w.y = best[1]
                    print("Snapping WP %u to %f %f" % (i, w.x, w.y))
                    wploader.set(w, i)
                    changed = True
            elif best is not None:
                if best_dist <= (threshold+1)*3:
                    print("Not snapping wp %u dist %.1f" % (i, best_dist))
        if changed:
            wpmod.send_all_waypoints()

    def cmd_snap_fence(self, args):
        '''snap fence to KML'''

        threshold = 10.0
        if len(args) > 0:
            threshold = float(args[0])

        fencemod = self.module('fence')
        if fencemod is None:
            print("fence module not loaded")
            return

        def fencepoint_snapper(offset, point_obj):
            best = None
            best_dist = (threshold+1)*3
            if isinstance(point_obj, mavutil.mavlink.MAVLink_mission_item_message):
                point = (point_obj.x, point_obj.y)
            elif isinstance(point_obj, mavutil.mavlink.MAVLink_mission_item_int_message):
                point = (point_obj.x * 1e-7, point_obj.y * 1e-7)
            else:
                raise TypeError(f"What's a {type(point_obj)}?")

            for snap_point in copy.copy(self.snap_points):
                if point == snap_point:
                    return

                dist = mp_util.gps_distance(point[0], point[1], snap_point[0], snap_point[1])
                if dist < best_dist:
                    best_dist = dist
                    best = snap_point

            if best is None:
                return

            if best_dist <= threshold:
                print("Snapping fence point %u to %f %f" % (offset, best[0], best[1]))
                if isinstance(point_obj, mavutil.mavlink.MAVLink_mission_item_message):
                    point_obj.x = best[0]
                    point_obj.y = best[1]
                elif isinstance(point_obj, mavutil.mavlink.MAVLink_mission_item_int_message):
                    point_obj.x = best[0] * 1e7
                    point_obj.y = best[1] * 1e7
                else:
                    raise TypeError(f"What's a {type(point_obj)}?")
                self.snapped_fencepoint = True
                return

            if best_dist <= (threshold+1)*3:
                print("Not snapping fence point %u dist %.1f" % (offset, best_dist))

        self.snapped_fencepoint = False
        fencemod.apply_function_to_points(fencepoint_snapper)
        if self.snapped_fencepoint:
            fencemod.push_to_vehicle()

    def cmd_colour(self, args):
        if len(args) < 2:
            print("kml colour LAYERNAME 0xBBGGRR")
            return
        (layername, colour) = args
        layer = self.find_layer(layername)
        if layer is None:
            print(f"No layer {layername}")
            return
        m = re.match(r"(?:0x)?(?P<red>[0-9A-Fa-f]{2})(?P<green>[0-9A-Fa-f]{2})(?P<blue>[0-9A-Fa-f]{2})", colour)
        if m is None:
            print("bad colour")
            return
        (red, green, blue) = (int(m.group("red"), 16),
                              int(m.group("green"), 16),
                              int(m.group("blue"), 16))
        self.remove_map_object(layer)
        layer.set_colour((red, green, blue))
        self.add_map_object(layer)

    def volume_ceiling(self, obj):
        '''how high the volume a map object bounds goes, as kmlread.Polygon
        has it, where the volumes setting asks for polygons to be drawn as
        volumes; otherwise None'''
        if not self.kml_settings.volumes:
            return None
        return getattr(obj, 'ceiling', None)

    def add_object_to_maps(self, obj):
        '''add an object to all maps'''
        for mp in self.module_matching('map*'):
            mp.map.add_object(obj)

    def remove_object_from_maps(self, obj):
        '''remove an object from all maps'''
        for mp in self.module_matching('map*'):
            mp.map.remove_object(obj.key)

    def remove_map_object(self, obj):
        '''remove an object from our stored list of objects, and the map
        module if it is loaded'''
        if obj.layer not in self.map_objects:
            raise ValueError(f"{obj.layer=} not in added map_objects")
        if obj.key not in self.map_objects[obj.layer]:
            raise ValueError(f"{obj.key=} not in added map_objects[{obj.key}] (map_objects[{obj.layer}][{obj.key}]")
        del self.map_objects[obj.layer][obj.key]
        if len(self.map_objects[obj.layer]) == 0:
            del self.map_objects[obj.layer]
        self.last_change += 1
        self.remove_object_from_maps(obj)

    def remove_all_map_objects(self):
        for layer in copy.deepcopy(self.map_objects):
            for key in copy.deepcopy(self.map_objects[layer]):
                self.remove_map_object(self.map_objects[layer][key])

    def add_map_object(self, obj):
        '''add an object to our stored list of objects, and the map
        module if it is loaded'''
        if obj.layer in self.map_objects and obj.key in self.map_objects[obj.layer]:
            print(f"Already have self.map_objects[{obj.layer=}][{obj.key=}]")
            return
        if obj.layer not in self.map_objects:
            self.map_objects[obj.layer] = {}
        self.map_objects[obj.layer][obj.key] = obj
        self.last_change += 1
        self.add_object_to_maps(obj)

    def add_objects_to_map_module_from_map_objects(self):
        for layer in self.map_objects:
            for obj in self.map_objects[layer].values():
                self.add_object_to_maps(obj)

    def fencekml(self, args):
        '''create a geofence from a layername'''
        usage = "kml fence inc|exc layername"
        if len(args) != 2:
            print(usage)
            return

        fencemod = self.module('fence')
        if fencemod is None:
            print("fence module not loaded")
            return

        (inc_or_exc, layername) = (args[0], args[1])
        if inc_or_exc in ["inc", "inclusion"]:
            fence_type = mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION
        elif inc_or_exc in ["exc", "exclusion"]:
            fence_type = mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION
        else:
            print(usage)
            return

        # find the layer, add it if found
        for layer in self.allayers:
            if layer.key != layername:
                continue

            points_copy = copy.copy(layer.points)
            if points_copy[-1] == points_copy[0]:
                points_copy.pop(-1)

            fencemod.add_polyfence(fence_type, points_copy)
            return

        print("Layer not found")

    def togglekml(self, layername):
        '''toggle the display of a kml'''
        # Strip quotation marks if neccessary
        if layername.startswith('"') and layername.endswith('"'):
            layername = layername[1:-1]
        # toggle layer off (plus associated text element)
        if layername in self.curlayers:
            for layer in self.curlayers:
                if layer == layername:
                    self.remove_map_object(self.find_layer(layer))
                    self.curlayers.remove(layername)
                    if layername in self.curtextlayers:
                        for clayer in self.curtextlayers:
                            if clayer == layername:
                                self.remove_map_object(self.find_layer(clayer))
                                self.curtextlayers.remove(clayer)
        # toggle layer on (plus associated text element)
        else:
            for layer in self.allayers:
                if layer.key == layername:
                    self.add_map_object(layer)
                    self.curlayers.append(layername)
                    for alayer in self.alltextlayers:
                        if alayer.key == layername:
                            self.add_map_object(alayer)
                            self.curtextlayers.append(layername)
        self.menu_needs_refreshing = True

    def find_layer(self, layername):
        for layer in self.allayers:
            if layer.key == layername:
                return layer
        return None

    def clearkml(self):
        '''Clear the kmls from the map'''
        # go through all the current layers and remove them
        self.remove_all_map_objects()
        self.allayers = []
        self.curlayers = []
        self.alltextlayers = []
        self.curtextlayers = []
        self.menu_needs_refreshing = True

    def add_polygon(self, name, coords, line_colour=None, ceiling=None,
                    folders=()):
        '''add a polygon to the KML list.  coords is a list of lat/lng tuples in degrees.
        ceiling is how high the volume it bounds goes, as kmlread.Polygon
        has it, and folders the folders it was in: the 3D map draws it as a
        volume where it has a ceiling'''
        self.snap_points.extend(coords)

        # print("Adding " + name)
        if line_colour is None:
            line_colour = (random.randint(0, 255), 0, random.randint(0, 255))
        layer_name = f"{name}-{self.counter}"
        curpoly = mp_slipmap.SlipPolygon(
            layer_name,
            coords,
            layer=2,
            linewidth=2,
            colour=line_colour,
        )
        # for the 3D map, which mirrors these
        curpoly.kml_name = name
        curpoly.ceiling = ceiling
        curpoly.kml_folders = list(folders)
        self.add_map_object(curpoly)
        self.allayers.append(curpoly)
        self.curlayers.append(layer_name)
        self.counter += 1

    def loadkml(self, filename):
        '''Load a kml from file and put it on the map'''
        # Open the zip file
        kml = kmlread.KMLRead(filename)
        kml.parse()
        nodes = kml.placemark_nodes()

        self.snap_points = []

        # go through each object in the kml...
        if nodes is None:
            print("No nodes found")
            return
        for n in nodes:
            try:
                point = kml.readObject(n)
            except Exception:
                continue
            if point is None:
                continue

            # and place any polygons on the map
            if isinstance(point, kmlread.Polygon):
                self.add_polygon(point.name, point.vertexes, point.line_colour,
                                 ceiling=point.ceiling, folders=point.folders)

            # and points - barrell image and text
            if isinstance(point, kmlread.Point):
                # print("Adding " + point.name)
                curpoint = mp_slipmap.SlipIcon(
                    point.name,
                    latlon=point.latlon,
                    layer=3,
                    img='barrell.png',
                    rotation=0,
                    follow=False,
                )
                curtext = mp_slipmap.SlipLabel(
                    point.name,
                    point=point.latlon,
                    layer=4,
                    label=point.name,
                    colour=(0, 255, 255),
                )
                self.add_map_object(curpoint)
                self.add_map_object(curtext)
                self.allayers.append(curpoint)
                self.alltextlayers.append(curtext)
                self.curlayers.append(point.name)
                self.curtextlayers.append(point.name)
        self.menu_needs_refreshing = True

    def idle_task(self):
        '''handle GUI elements'''
        if self.module('map') is None:
            self.initialised_map_module = False
            return
        if not self.initialised_map_module:
            self.menu_needs_refreshing = True
            self.add_objects_to_map_module_from_map_objects()
            self.initialised_map_module = True

        if self.menu_needs_refreshing:
            self.refresh_menu()
            self.menu_needs_refreshing = False

    def refresh_menu(self):
        if True:
            if not mp_util.has_wxpython:
                return

            # (re)create the menu
            # we don't dynamically update these yet due to a wx bug
            self.menu.items = [
                MPMenuItem('Clear', 'Clear', '# kml clear'),
                MPMenuItem(
                    'Load', 'Load', '# kml load ',
                    handler=MPMenuCallFileDialog(
                        flags=('open',),
                        title='KML Load',
                        wildcard='*.kml;*.kmz',
                    )
                ),
                self.menu_fence,
                MPMenuSeparator(),
            ]
            self.menu_fence.items = []
            for layer in self.allayers:
                # if it's a polygon, add it to the "set Geofence" list
                if isinstance(layer, mp_slipmap.SlipPolygon):
                    self.menu_fence.items.append(MPMenuItem(
                        layer.key,
                        layer.key,
                        '# kml fence \"' + layer.key + '\"',
                    ))
                # then add all the layers to the menu, ensuring to
                # check the active layers text elements aren't
                # included on the menu
                if layer.key.endswith('-text'):
                    continue

                checked = layer.key in self.curlayers
                self.menu.items.append(MPMenuCheckbox(
                    layer.key,
                    layer.key,
                    f'# kml toggle \"{layer.key}\"',
                    checked=checked,
                ))
            # and add the menu to the map popu menu
            self.module('map').add_menu(self.menu)
        self.menu_needs_refreshing = False

    def mavlink_packet(self, m):
        '''handle a mavlink packet'''


def init(mpstate):
    '''initialise module'''
    return KmlReadModule(mpstate)
