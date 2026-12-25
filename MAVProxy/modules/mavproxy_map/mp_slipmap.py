#!/usr/bin/env python3
# -*- coding: utf-8 -*-
'''
slipmap based on mp_tile
Andrew Tridgell
June 2012
'''

import time

from MAVProxy.modules.mavproxy_map import mp_tile
from MAVProxy.modules.lib import mp_util
from MAVProxy.modules.lib import win_layout
from MAVProxy.modules.lib import multiproc
from MAVProxy.modules.mavproxy_map.mp_slipmap_util import *

cv2 = mp_util.import_cv2()


class MPSlipMap():
    '''
    a generic map viewer widget for use in mavproxy
    '''
    def __init__(self,
                 title='SlipMap',
                 lat=-35.362938,
                 lon=149.165085,
                 width=800,
                 height=600,
                 ground_width=1000,
                 tile_delay=0.3,
                 service="MicrosoftSat",
                 max_zoom=19,
                 debug=False,
                 brightness=0,
                 elevation=None,
                 download=True,
                 show_flightmode_legend=True,
                 timelim_pipe=None):

        self.lat = lat
        self.lon = lon
        self.width = width
        self.height = height
        self.ground_width = ground_width
        self.download = download
        self.service = service
        self.tile_delay = tile_delay
        self.debug = debug
        self.max_zoom = max_zoom
        self.elevation = elevation
        self.oldtext = None
        self.brightness = brightness
        self.legend = show_flightmode_legend
        self.timelim_pipe = timelim_pipe

        self.drag_step = 10

        self.title = title
        self.app_ready = multiproc.Event()
        self.event_queue = multiproc.Queue()
        self.object_queue = multiproc.Queue()
        self.close_window = multiproc.Semaphore()
        self.close_window.acquire()
        self.child = multiproc.Process(target=self.child_task)
        self.child.start()
        self._callbacks = set()

        # ensure the map application is ready before returning
        if not self._wait_ready(timeout=5.0):
            self.close()
            raise Exception("map not ready")

    def child_task(self):
        '''child process - this holds all the GUI elements'''
        mp_util.child_close_fds()

        from MAVProxy.modules.lib import wx_processguard # noqa:F401
        from MAVProxy.modules.lib.wx_loader import wx
        from MAVProxy.modules.mavproxy_map.mp_slipmap_ui import MPSlipMapFrame

        state = self

        self.mt = mp_tile.MPTile(download=self.download,
                                 service=self.service,
                                 tile_delay=self.tile_delay,
                                 debug=self.debug,
                                 max_zoom=self.max_zoom)
        state.layers = {}
        state.info = {}
        state.need_redraw = True

        self.app = wx.App(False)
        self.app.SetExitOnFrameDelete(True)
        self.app.frame = MPSlipMapFrame(state=self)
        self.app.frame.Show()
        self.app_ready.set()
        self.app.MainLoop()

    def close(self):
        '''close the window'''
        self.close_window.release()
        self.child.join(3)
        if self.child.is_alive():
            self.child.terminate()
            self.child.join(2)
        if self.child.is_alive():
            # A forked GUI may inherit MAVProxy's non-exiting SIGTERM handler.
            self.child.kill()
            self.child.join(2)

    def is_alive(self):
        '''check if graph is still going'''
        return self.child.is_alive()

    def add_object(self, obj):
        '''add or update an object on the map'''
        self.object_queue.put(obj)

    def remove_object(self, key):
        '''remove an object on the map by key'''
        self.object_queue.put(SlipRemoveObject(key))

    def set_zoom(self, ground_width):
        '''set ground width of view'''
        self.object_queue.put(SlipZoom(ground_width))

    def set_center(self, lat, lon):
        '''set center of view'''
        self.object_queue.put(SlipCenter((lat, lon)))

    def set_follow(self, enable):
        '''set follow on/off'''
        self.object_queue.put(SlipFollow(enable))

    def set_follow_object(self, key, enable):
        '''set follow on/off on an object'''
        self.object_queue.put(SlipFollowObject(key, enable))

    def hide_object(self, key, hide=True):
        '''hide an object on the map by key'''
        self.object_queue.put(SlipHideObject(key, hide))

    def set_position(self, key, latlon, layer='', rotation=0, label=None, colour=None):
        '''move an object on the map'''
        self.object_queue.put(SlipPosition(key, latlon, layer, rotation, label, colour))

    def event_queue_empty(self):
        '''return True if there are no events waiting to be processed'''
        return self.event_queue.empty()

    def set_layout(self, layout):
        '''set window layout'''
        self.object_queue.put(layout)

    def get_event(self):
        '''return next event or None'''
        if self.event_queue.empty():
            return None
        evt = self.event_queue.get()
        while isinstance(evt, win_layout.WinLayout):
            win_layout.set_layout(evt, self.set_layout)
            if self.event_queue.empty():
                return None
            evt = self.event_queue.get()
        return evt

    def add_callback(self, callback):
        '''add a callback for events from the map'''
        self._callbacks.add(callback)

    def check_events(self):
        '''check for events, calling registered callbacks as needed'''
        while not self.event_queue_empty():
            event = self.get_event()
            for callback in self._callbacks:
                callback(event)

    def icon(self, filename):
        '''load an icon from the data directory'''
        return mp_tile.mp_icon(filename)

    def _wait_ready(self, timeout):
        '''Wait at most timeout for the application to be ready

        Param
        -----
        timeout: float
            timeout in seconds

        Returns True if the map is ready, False if the timeout is reached.
        '''
        start_time = time.time()
        while time.time() - start_time < timeout:
            if self.app_ready.is_set():
                return True
            if not self.child.is_alive():
                return self.app_ready.is_set()
            time.sleep(0.1)
        return self.app_ready.is_set()


if __name__ == "__main__":
    multiproc.freeze_support()

    from argparse import ArgumentParser
    parser = ArgumentParser("mp_slipmap.py [options]")
    parser.add_argument("--lat", type=float, default=-26.582218, help="start latitude")
    parser.add_argument("--lon", type=float, default=151.840113, help="start longitude")
    parser.add_argument("--service", default="MicrosoftSat", help="tile service")
    parser.add_argument("--offline", action='store_true', default=False, help="no download")
    parser.add_argument("--delay", type=float, default=0.3, help="tile download delay")
    parser.add_argument("--max-zoom", type=int, default=19, help="maximum tile zoom")
    parser.add_argument("--debug", action='store_true', default=False, help="show debug info")
    parser.add_argument("--boundary", default=None, help="show boundary")
    parser.add_argument("--mission", default=[], action='append', help="show mission")
    parser.add_argument("--thumbnail", default=None, help="show thumbnail")
    parser.add_argument("--icon", default=None, help="show icon")
    parser.add_argument("--flag", default=[], type=str, action='append', help="flag positions")
    parser.add_argument("--grid", default=False, action='store_true', help="add a UTM grid")
    parser.add_argument("--verbose", action='store_true', default=False, help="show mount actions")
    parser.add_argument("--elevation", type=str, default="SRTM3", choices=["SRTM1", "SRTM3", "None"], help="Elevation model")
    args = parser.parse_args()

    sm = MPSlipMap(lat=args.lat,
                   lon=args.lon,
                   download=not args.offline,
                   service=args.service,
                   debug=args.debug,
                   max_zoom=args.max_zoom,
                   elevation=args.elevation,
                   tile_delay=args.delay)

    if args.boundary:
        boundary = mp_util.polygon_load(args.boundary)
        sm.add_object(SlipPolygon('boundary', boundary, layer=1, linewidth=2, colour=(0, 255, 0)))

    if args.mission:
        from pymavlink import mavwp
        for file in args.mission:
            wp = mavwp.MAVWPLoader()
            wp.load(file)
            boundary = wp.polygon()
            sm.add_object(SlipPolygon('mission-%s' % file, boundary, layer=1, linewidth=1, colour=(255, 255, 255)))

    if args.grid:
        sm.add_object(SlipGrid('grid', layer=3, linewidth=1, colour=(255, 255, 0)))

    if args.thumbnail:
        thumb = cv2.imread(args.thumbnail)
        sm.add_object(SlipThumbnail(
            'thumb',
            (args.lat, args.lon),
            layer=1,
            img=thumb,
            border_width=2,
            border_colour=(255, 0, 0),
        ))

    if args.icon:
        icon = cv2.imread(args.icon)
        sm.add_object(SlipIcon('icon', (args.lat, args.lon), icon, layer=3, rotation=90, follow=True))
        sm.set_position('icon', mp_util.gps_newpos(args.lat, args.lon, 180, 100), rotation=45)
        sm.add_object(SlipInfoImage('detail', icon))
        sm.add_object(SlipInfoText('detail text', 'test text'))

    for flag in args.flag:
        (lat, lon) = flag.split(',')
        icon = sm.icon('flag.png')
        sm.add_object(SlipIcon('icon - %s' % str(flag), (float(lat), float(lon)), icon, layer=3, rotation=0, follow=False))

    while sm.is_alive():
        while not sm.event_queue_empty():
            obj = sm.get_event()
            if not args.verbose:
                continue
            if isinstance(obj, SlipMouseEvent):
                print("Mouse event at %s (X/Y=%u/%u) for %u objects" % (obj.latlon,
                                                                        obj.event.X, obj.event.Y,
                                                                        len(obj.selected)))
            if isinstance(obj, SlipKeyEvent):
                print("Key event at %s for %u objects" % (obj.latlon, len(obj.selected)))
        time.sleep(0.1)
