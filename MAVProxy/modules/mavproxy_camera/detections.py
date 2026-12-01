"""Plot objects a camera detects and geolocates itself.

The camera reports each object in a DATA96 message whose payload follows
the CAMERA_DETECTION message.

AP_FLAKE8_CLEAN
"""
import math
import struct
import time
from collections import OrderedDict

from MAVProxy.modules.lib import mp_util

# drawn after (above) the 'Thermal hotspots' layer: layers draw in name order
LAYER = 'Thermal objects'
LABEL_COLOUR = (255, 160, 160)
ICON = 'camera-small-red.png'

DATA96_TYPE = 68
DATA96_LEN = 80
VERSION = 1
FLAG_LOST = 2
TYPE_HEAT_SOURCE = 1
# version, camera_device_id, type, flags, level, pad, time_utc, time_boot_ms,
# object_id, lat, lon, alt, h_acc, radius, vel_n, vel_e, heading, data[6]
PAYLOAD = struct.Struct('<BBHHBxQIIiif5f6f')
# the largest uncertainty circle drawn
MAX_CIRCLE_M = 10000
# a track with no report for this long is shown as stale
SILENT_S = 30


class Detection:
    """one decoded report"""
    def __init__(self, values):
        (self.version, self.camera_device_id, self.type, self.flags, self.level, self.time_utc,
         self.time_boot_ms, self.object_id, lat, lon, self.alt, self.h_acc, self.radius,
         self.vel_n, self.vel_e, self.heading) = values[:16]
        self.lat, self.lon = lat * 1.0e-7, lon * 1.0e-7
        self.data = values[16:]

    @property
    def peak(self):
        return self.data[0]

    @property
    def lost(self):
        return bool(self.flags & FLAG_LOST)


def decode(message):
    """return a Detection for a detection DATA96 message, else None"""
    if getattr(message, 'type', None) != DATA96_TYPE or getattr(message, 'len', None) != DATA96_LEN:
        return None
    try:
        values = PAYLOAD.unpack(bytes(bytearray(message.data[:DATA96_LEN])))
    except (struct.error, TypeError, ValueError):
        return None
    detection = Detection(values)
    if detection.version != VERSION:
        return None
    if not (-90 <= detection.lat <= 90 and -180 <= detection.lon <= 180) or \
            (detection.lat == 0 and detection.lon == 0):
        return None
    return detection


class Track:
    """one object reported by one camera"""
    def __init__(self, key, detection):
        self.key = key
        # lost: the camera said so; silent: nothing heard for a while
        self.lost = False
        self.silent = False
        self.update(detection)

    def update(self, detection):
        self.latlon = (detection.lat, detection.lon)
        self.peak = detection.peak if detection.type == TYPE_HEAT_SOURCE else None
        self.h_acc = detection.h_acc
        self.heard = time.monotonic()
        self.silent = False

    @property
    def owner(self):
        return self.key[:2]

    def label(self):
        # the map font is ASCII only
        text = 'D%u' % self.key[3]
        if isinstance(self.peak, float) and math.isfinite(self.peak):
            text += ' %.0fC' % self.peak
        return '(%s)' % text if self.lost or self.silent else text


class CameraDetections:
    def __init__(self, module):
        self.module = module
        # every marker, oldest first
        self.markers = OrderedDict()
        # key -> marker name; an object keeps its marker when lost, and a later report revives it
        self.open = {}
        # (map, marker) pairs that have an uncertainty circle drawn
        self.circles = set()
        self.limit = 4000
        self.number = 0
        self.icon = None
        self.dirty = set()
        self.displays = ()
        self.next_silence_check = 0

    def command(self, args):
        if args == ['clear']:
            camera = self.module.command_camera
            self.clear(None if camera is None else (camera.system_id, camera.component_id))
            return
        if len(args) > 1 or (args and args[0] not in ('on', 'off')):
            raise ValueError('usage: camera detect [on|off|clear]')
        camera = self.module._selected_camera()
        if camera is None:
            return
        if args:
            camera.detect_enabled = args[0] == 'on'
        print('Camera %u:%u detections: %s' % (
            camera.system_id, camera.component_id,
            'on' if camera.detect_enabled else 'off'))

    def packet(self, camera, message):
        if not camera.detect_enabled or not mp_util.has_wxpython:
            return
        detection = decode(message)
        if detection is None:
            return
        source = (camera.system_id, camera.component_id, detection.camera_device_id)
        key = source + (detection.object_id,)
        name = self.open.get(key)
        track = self.markers.get(name) if name is not None else None
        if track is not None:
            # The newest to arrive wins, with no test of its time: an object may be reported
            # again long after it was lost, and a restarted camera numbers objects from 1 again.
            track.update(detection)
            track.lost = detection.lost
            self.markers.move_to_end(name)
            self.dirty.add(name)
            return
        # a lost report alone still says where the object was
        self.number += 1
        name = 'CameraDetect_%u_%u_%u' % (key[0], key[1], self.number)
        self.markers[name] = Track(key, detection)
        self.markers[name].lost = detection.lost
        self.open[key] = name
        self.dirty.add(name)
        while len(self.markers) > self.limit:
            oldest, track = self.markers.popitem(last=False)
            if self.open.get(track.key) == oldest:
                del self.open[track.key]
            self.remove(oldest, self.module.coverage.maps())

    def draw(self, names, displays):
        if not mp_util.has_wxpython or not displays:
            return
        from MAVProxy.modules.mavproxy_map import mp_slipmap
        for name in names:
            track = self.markers.get(name)
            if track is None:
                continue
            has_accuracy = math.isfinite(track.h_acc) and track.h_acc >= 0
            area = self.area_name(name)
            for display in displays:
                if self.icon is None:
                    self.icon = display.icon(ICON)
                if has_accuracy:
                    display.add_object(mp_slipmap.SlipCircle(
                        area, LAYER, track.latlon, min(track.h_acc, MAX_CIRCLE_M), (255, 0, 0), 1))
                elif (id(display), name) in self.circles:
                    display.remove_object(area)
                # below the icon, clear of a hotspot's label at the same place
                display.add_object(mp_slipmap.SlipIcon(
                    name, track.latlon, self.icon, layer=LAYER,
                    rotation=0, follow=False, label=track.label(),
                    colour=LABEL_COLOUR, label_below=True))
            for display in displays:
                if has_accuracy:
                    self.circles.add((id(display), name))
                else:
                    self.circles.discard((id(display), name))

    @staticmethod
    def area_name(name):
        # sorts before the icon, so the icon is drawn over the circle
        return name.replace('CameraDetect_', 'CameraDetectArea_')

    def remove(self, name, displays):
        self.dirty.discard(name)
        for display in displays:
            self.circles.discard((id(display), name))
            display.remove_object(name)
            display.remove_object(self.area_name(name))

    def idle(self):
        now = time.monotonic()
        if now >= self.next_silence_check:
            self.next_silence_check = now + 1
            for name, track in self.markers.items():
                if not track.lost and not track.silent and now - track.heard > SILENT_S:
                    track.silent = True
                    self.dirty.add(name)
        displays = self.module.coverage.maps()
        added = tuple(d for d in displays if d not in self.displays)
        if displays != self.displays:
            shown = {id(d) for d in displays}
            self.circles = {c for c in self.circles if c[0] in shown}
        self.displays = displays
        # a map opened since the last look gets everything; the others only what changed
        if added:
            self.draw(self.markers, added)
        if displays:
            self.draw(self.dirty, tuple(d for d in displays if d not in added))
            self.dirty.clear()

    def clear(self, owner=None):
        displays = self.module.coverage.maps()
        for name, track in list(self.markers.items()):
            if owner is not None and owner != track.owner:
                continue
            self.remove(name, displays)
            del self.markers[name]
            if self.open.get(track.key) == name:
                del self.open[track.key]
