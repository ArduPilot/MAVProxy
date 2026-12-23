'''
Child-process GUI for the 3D map: a wx frame hosting a VTK render window. A timer
drains the parent's object queue (element/camera updates) and the terrain
manager's async results, then renders.
'''

import math
import queue
import time

from MAVProxy.modules.lib.wx_loader import wx
from vtkmodules.wx.wxVTKRenderWindowInteractor import wxVTKRenderWindowInteractor

from MAVProxy.modules.mavproxy_map import mp_tile
from MAVProxy.modules.mavproxy_map3d.camera import TerrainCamera, TerrainStyle
from MAVProxy.modules.mavproxy_map3d.terrain import (
    TerrainManager, R, TILE_DOWNLOAD_THREADS, wrap_longitude)
from MAVProxy.modules.mavproxy_map3d.elements import ElementManager
from MAVProxy.modules.mavproxy_map3d.map3d import (
    MISSION_LABEL_SIZE, MISSION_STYLES, TRAIL_LENGTH, RIBBON_WIDTH,
    VOLUME_OPACITY)

import vtk

KML_REFRESH_DELAY = 0.5
# see-through layers VTK sorts, front to back, so that surfaces seen through
# one another are drawn in the right order
DEPTH_PEELS = 8
# while the camera moves, terrain results get this many seconds of each timer
# tick, until this long after the last wheel event
INTERACTION_BUDGET = 0.008
INTERACTION_HOLD = 0.3
# a volume or KML line refresh due waits for the camera to stop, but no
# longer than this
REFRESH_HOLD_MAX = 2.0


def refresh_ready(due, interacting):
    '''whether a refresh of the volumes or KML lines due then is to be done
    now.  It can take a while, so waits while the camera moves, for a
    while'''
    if due is None:
        return False
    now = time.monotonic()
    if interacting:
        return now >= due + REFRESH_HOLD_MAX
    return now >= due


class RenderSettingsDialog(wx.Dialog):
    def __init__(self, parent, values, on_preview):
        wx.Dialog.__init__(self, parent, title="3D Render Settings")
        self.on_preview = on_preview
        brightness, shading, wireframe, fpvfov = values

        self.brightness = wx.Slider(
            self, -1, int(round(brightness * 100.0)), 25, 200,
            style=wx.SL_HORIZONTAL | wx.SL_LABELS)
        self.shading = wx.CheckBox(self, -1, "Enable terrain lighting")
        self.shading.SetValue(shading)
        self.wireframe = wx.CheckBox(self, -1, "Render terrain as wireframe")
        self.wireframe.SetValue(wireframe)
        self.fpvfov = wx.SpinCtrlDouble(self, -1, min=20.0, max=150.0,
                                        inc=5.0)
        self.fpvfov.SetDigits(1)
        self.fpvfov.SetValue(fpvfov)

        grid = wx.FlexGridSizer(4, 2, 8, 12)
        grid.Add(wx.StaticText(self, -1, "Terrain brightness"), 0,
                 wx.ALIGN_CENTER_VERTICAL)
        grid.Add(self.brightness, 1, wx.EXPAND)
        grid.Add(wx.StaticText(self, -1, "Terrain shading"), 0,
                 wx.ALIGN_CENTER_VERTICAL)
        grid.Add(self.shading, 0, wx.ALIGN_CENTER_VERTICAL)
        grid.Add(wx.StaticText(self, -1, "Terrain geometry"), 0,
                 wx.ALIGN_CENTER_VERTICAL)
        grid.Add(self.wireframe, 0, wx.ALIGN_CENTER_VERTICAL)
        grid.Add(wx.StaticText(self, -1, "FPV field of view (degrees)"), 0,
                 wx.ALIGN_CENTER_VERTICAL)
        grid.Add(self.fpvfov, 0, wx.EXPAND)
        grid.AddGrowableCol(1, 1)

        sizer = wx.BoxSizer(wx.VERTICAL)
        sizer.Add(grid, 1, wx.ALL | wx.EXPAND, 12)
        sizer.Add(self.CreateButtonSizer(wx.OK | wx.CANCEL), 0,
                  wx.ALL | wx.ALIGN_RIGHT, 8)
        self.SetSizerAndFit(sizer)
        self.SetMinSize((480, self.GetSize()[1]))
        self.CentreOnParent()

        self.Bind(wx.EVT_SLIDER, self.on_control, self.brightness)
        self.Bind(wx.EVT_CHECKBOX, self.on_control, self.shading)
        self.Bind(wx.EVT_CHECKBOX, self.on_control, self.wireframe)
        self.Bind(wx.EVT_SPINCTRLDOUBLE, self.on_control, self.fpvfov)

    def values(self):
        return (self.brightness.GetValue() / 100.0,
                self.shading.GetValue(),
                self.wireframe.GetValue(),
                self.fpvfov.GetValue())

    def on_control(self, event):
        self.on_preview(self.values())
        event.Skip()


class Map3DFrame(wx.Frame):
    def __init__(self, state):
        wx.Frame.__init__(self, None, -1, state.title,
                          size=(state.width, state.height))
        self.state = state
        self.terrain = None
        self.elements = None
        self.tc = None
        self.wheel_steps = 0.0
        self.last_wheel_time = 0.0
        self.mt = None
        self.follow = bool(state.follow)
        self.last_vehicle = None
        self.last_vehicle_pose = None
        self.vehicle_type = None
        self.kml_features = []
        self.kml_refresh_due = None
        self.overlay_mesh_revision = -1
        self.fpv_enabled = False
        self.fpv_fov = min(150.0, max(20.0, float(state.fpvfov)))
        # how the mission is drawn, as the element manager's own defaults.
        # The parent pushes what it wants, which may be before there is a
        # scene to draw it in, so the frame holds it for init_scene
        self.mission_arrows = False
        self.mission_labelled = False
        self.mission_label_size = MISSION_LABEL_SIZE
        self.mission_style = MISSION_STYLES[0]
        self.trail_length = TRAIL_LENGTH
        self.trail_ribbon = False
        self.ribbon_width = RIBBON_WIDTH
        self.terrain_brightness = min(
            2.0, max(0.25, float(state.terrain_brightness)))
        self.terrain_shading = bool(state.terrain_shading)
        self.terrain_wireframe = bool(state.terrain_wireframe)
        self.saved_map_view = None
        # the flight volumes from a KML file
        self.volumes = []
        self.volume_opacity = VOLUME_OPACITY
        self.volume_labels = True
        self.volume_refresh_due = None

        self.widget = wxVTKRenderWindowInteractor(self, -1)
        self.widget.Enable(1)
        # replaces the stock handler, bound earlier, which zooms a full step
        # per event whatever its size
        self.widget.Bind(wx.EVT_MOUSEWHEEL, self.on_mouse_wheel)
        self.ren = vtk.vtkRenderer()
        self.ren.SetBackground(0.45, 0.62, 0.85)
        self.widget.GetRenderWindow().AddRenderer(self.ren)
        # the flight volumes are seen through, and through one another.
        # Depth peeling draws nothing see-through at all with multisampling
        # on some renderers, such as Mesa's llvmpipe, so FXAA smooths the
        # edges instead
        self.widget.GetRenderWindow().SetAlphaBitPlanes(1)
        self.widget.GetRenderWindow().SetMultiSamples(0)
        self.ren.SetUseFXAA(True)
        self.ren.SetUseDepthPeeling(True)
        self.ren.SetMaximumNumberOfPeels(DEPTH_PEELS)
        self.ren.SetOcclusionRatio(0.0)
        self.status_actor = vtk.vtkTextActor()
        self.status_actor.SetInput("Waiting for vehicle position...")
        self.status_actor.SetPosition(20, 20)
        self.status_actor.GetTextProperty().SetFontSize(18)
        self.status_actor.GetTextProperty().SetColor(1.0, 1.0, 1.0)
        self.ren.AddViewProp(self.status_actor)
        self.initial_render = True

        sizer = wx.BoxSizer(wx.VERTICAL)
        controls = wx.BoxSizer(wx.HORIZONTAL)
        self.follow_button = wx.ToggleButton(self, -1, "Follow")
        self.follow_button.SetValue(self.follow)
        self.follow_button.SetToolTip("Keep the normal 3D view on the aircraft")
        self.Bind(wx.EVT_TOGGLEBUTTON, self.on_follow_toggle,
                  self.follow_button)
        controls.Add(self.follow_button, 0, wx.ALL, 4)
        self.fpv_button = wx.ToggleButton(self, -1, "FPV View")
        self.fpv_button.SetToolTip("Toggle level-horizon first-person view")
        self.Bind(wx.EVT_TOGGLEBUTTON, self.on_fpv_toggle, self.fpv_button)
        controls.Add(self.fpv_button, 0, wx.ALL, 4)
        self.labels_check = wx.CheckBox(self, -1, "Labels")
        self.labels_check.SetValue(self.mission_labelled)
        self.labels_check.SetToolTip(
            "Number each mission item, as the 2D map does")
        self.Bind(wx.EVT_CHECKBOX, self.on_labels_toggle, self.labels_check)
        controls.Add(self.labels_check, 0,
                     wx.ALL | wx.ALIGN_CENTER_VERTICAL, 4)
        controls.Add(wx.StaticText(self, -1, "Mission"), 0,
                     wx.ALL | wx.ALIGN_CENTER_VERTICAL, 4)
        self.style_choice = wx.Choice(self, -1, choices=list(MISSION_STYLES))
        self.style_choice.SetStringSelection(self.mission_style)
        self.style_choice.SetToolTip(
            "Draw the mission as the path the vehicle flies, as the geometry "
            "of its items, or as plain lines from item to item")
        self.Bind(wx.EVT_CHOICE, self.on_style_choice, self.style_choice)
        controls.Add(self.style_choice, 0, wx.ALL, 4)
        gear = wx.ArtProvider.GetBitmap(wx.ART_HELP_SETTINGS, wx.ART_BUTTON,
                                        (16, 16))
        self.settings_button = wx.BitmapButton(self, -1, gear)
        self.settings_button.SetToolTip("3D render settings")
        self.Bind(wx.EVT_BUTTON, self.on_settings, self.settings_button)
        controls.Add(self.settings_button, 0, wx.ALL, 4)
        sizer.Add(controls, 0, wx.EXPAND)
        sizer.Add(self.widget, 1, wx.EXPAND)
        self.SetSizer(sizer)
        # without this the children keep their default position and the VTK
        # canvas sits over the controls. Only MSW lays out on its own.
        self.Layout()

        self.timer = wx.Timer(self)
        self.Bind(wx.EVT_TIMER, self.on_timer, self.timer)
        self.timer.Start(100)
        self.Bind(wx.EVT_CLOSE, self.on_close)
        # frame-wide so zoom works without the mouse giving the canvas focus
        self.Bind(wx.EVT_CHAR_HOOK, self.on_char_hook)

    def on_char_hook(self, event):
        key = event.GetKeyCode()
        if (self.tc is None or event.AltDown() or
                isinstance(self.FindFocus(), wx.TextEntry)):
            event.Skip()
            return
        # key down codes are unshifted, so '+' arrives as '=' on many layouts
        if key in (ord('+'), ord('='), wx.WXK_ADD, wx.WXK_NUMPAD_ADD):
            self.style.zoom_step(True)
        elif key in (ord('-'), ord('_'), wx.WXK_SUBTRACT,
                     wx.WXK_NUMPAD_SUBTRACT):
            self.style.zoom_step(False)
        else:
            event.Skip()

    def on_mouse_wheel(self, event):
        # a trackpad sends a stream of small wheel events where a mouse sends
        # one per notch, so zoom by the amount scrolled. Horizontal swipes
        # and zero deltas are ignored rather than read as zoom out
        rotation = event.GetWheelRotation()
        if (self.tc is None or rotation == 0 or
                event.GetWheelAxis() != wx.MOUSE_WHEEL_VERTICAL):
            return
        # events already queued are summed into one zoom and one render, so
        # a burst does not back up behind a terrain update and render each
        if self.wheel_steps == 0.0:
            wx.CallAfter(self.apply_wheel_zoom)
        self.wheel_steps += rotation / float(event.GetWheelDelta())

    def apply_wheel_zoom(self):
        steps, self.wheel_steps = self.wheel_steps, 0.0
        self.last_wheel_time = time.monotonic()
        if steps:
            self.style.zoom_step(steps > 0, abs(steps))

    # ----------------------------------------------------------------- scene
    def init_scene(self, lat0, lon0, amsl_ref):
        self.status_actor.SetInput("Loading terrain...")
        self.mt = mp_tile.MPTile(service=self.state.service, tile_delay=0.02,
                                 download_threads=TILE_DOWNLOAD_THREADS)
        self.terrain = TerrainManager(self.ren, self.mt, lat0, lon0,
                                      zexag=self.state.zexag,
                                      screen_h=self.GetClientSize()[1] or self.state.height,
                                      brightness=self.terrain_brightness,
                                      shading=self.terrain_shading,
                                      wireframe=self.terrain_wireframe)
        self.elements = ElementManager(self.ren, lat0, lon0, self.state.zexag)
        self.elements.set_mission_arrows(self.mission_arrows)
        self.elements.set_mission_label_size(self.mission_label_size)
        self.elements.set_mission_labels(self.mission_labelled)
        self.elements.set_mission_style(self.mission_style)
        self.elements.set_trail_length(self.trail_length)
        self.elements.set_trail_ribbon(self.trail_ribbon, self.ribbon_width)
        if self.vehicle_type is not None:
            self.elements.set_vehicle_type(self.vehicle_type)
        self.elements.set_terrain_height(self.terrain.height_at)
        self.elements.set_terrain_floor(self.terrain.lowest_height)
        self.elements.set_home(amsl_ref)
        self.elements.set_volumes(self.volumes, self.volume_opacity,
                                  self.volume_labels)
        self.update_overlays()
        self.elements.set_kml(self.kml_features, self.terrain.height_at,
                              refresh=False)
        self.overlay_mesh_revision = self.terrain.mesh_revision
        self.schedule_kml_refresh()
        span = 4000.0
        self.tc = TerrainCamera(self.ren.GetActiveCamera(),
                                focal=(0.0, 0.0, amsl_ref * self.state.zexag),
                                dist=1.6 * span, yaw=0.0, pitch=30.0)
        self.style = TerrainStyle(self.tc, on_change=self.on_camera_change)
        self.widget.SetInteractorStyle(self.style)
        if self.fpv_enabled:
            camera = self.ren.GetActiveCamera()
            self.saved_map_view = (list(self.tc.focal), self.tc.dist,
                                   self.tc.yaw, self.tc.pitch,
                                   camera.GetViewAngle())
            self.style.interaction_enabled = False
            self.style.cancel_drag()
            self.elements.set_vehicle_visible(False)
            camera.SetViewAngle(self.fpv_fov)
        self.terrain.update(self.tc)

    def on_fpv_toggle(self, event):
        self.set_fpv_enabled(self.fpv_button.GetValue())

    def on_follow_toggle(self, event):
        self.set_follow_enabled(self.follow_button.GetValue(), notify=True)

    def on_labels_toggle(self, event):
        self.set_mission_labels(self.labels_check.GetValue(), notify=True)

    def on_style_choice(self, event):
        self.set_mission_style(self.style_choice.GetStringSelection(),
                               notify=True)

    def set_mission_arrows(self, enable):
        self.mission_arrows = bool(enable)
        if self.elements is not None:
            self.elements.set_mission_arrows(self.mission_arrows)

    def set_mission_labels(self, enable, notify=False):
        self.mission_labelled = bool(enable)
        self.labels_check.SetValue(self.mission_labelled)
        if self.elements is not None:
            self.elements.set_mission_labels(self.mission_labelled)
            self.render()
        if notify:
            self.state.event_queue.put(
                ('mission_labels', self.mission_labelled))

    def set_mission_label_size(self, size):
        self.mission_label_size = int(size)
        if self.elements is not None:
            self.elements.set_mission_label_size(self.mission_label_size)
            self.render()

    def set_mission_style(self, style, notify=False):
        if style not in MISSION_STYLES:
            return
        self.mission_style = style
        self.style_choice.SetStringSelection(self.mission_style)
        if self.elements is not None:
            self.elements.set_mission_style(self.mission_style)
            self.render()
        if notify:
            # the parent draws the path flown only while it is asked for, so
            # it may send the mission again rather than just take this
            self.state.event_queue.put(('mission_style', self.mission_style))

    def set_volumes(self, volumes, opacity, labels):
        self.volumes = list(volumes)
        self.volume_opacity = opacity
        self.volume_labels = labels
        if self.elements is not None:
            self.elements.set_volumes(self.volumes, self.volume_opacity,
                                      self.volume_labels)
            self.update_overlays()
            self.render()

    def update_overlays(self):
        '''tell the terrain the tops of the volumes whose ceilings are above
        it, which it draws over itself.  Returns whether they changed'''
        return self.terrain.set_overlays(self.elements.volume_overlays())

    def schedule_volume_refresh(self):
        if self.elements is None or not self.volumes:
            self.volume_refresh_due = None
            return
        # put off no further while terrain keeps arriving, so the volumes
        # catch up with it at least every KML_REFRESH_DELAY
        if self.volume_refresh_due is None:
            self.volume_refresh_due = time.monotonic() + KML_REFRESH_DELAY

    def schedule_kml_refresh(self):
        if self.elements is None or not self.kml_features:
            self.kml_refresh_due = None
            return
        # put off no further while terrain keeps arriving, so the lines
        # catch up with it at least every KML_REFRESH_DELAY
        if self.kml_refresh_due is None:
            self.kml_refresh_due = time.monotonic() + KML_REFRESH_DELAY

    def render_settings(self):
        return (self.terrain_brightness, self.terrain_shading,
                self.terrain_wireframe, self.fpv_fov)

    def apply_render_settings(self, values, notify=False):
        brightness, shading, wireframe, fpvfov = values
        self.terrain_brightness = min(2.0, max(0.25, float(brightness)))
        self.terrain_shading = bool(shading)
        self.terrain_wireframe = bool(wireframe)
        self.set_fpv_fov(fpvfov)
        if self.terrain is not None:
            self.terrain.set_render_settings(
                self.terrain_brightness, self.terrain_shading,
                self.terrain_wireframe)
            self.render()
        if notify:
            self.state.event_queue.put(
                ('render_settings', self.terrain_brightness,
                 self.terrain_shading, self.terrain_wireframe, self.fpv_fov))

    def on_settings(self, event):
        original = self.render_settings()
        dialog = RenderSettingsDialog(
            self, original,
            lambda values: self.apply_render_settings(values, notify=False))
        result = dialog.ShowModal()
        if result == wx.ID_OK:
            self.apply_render_settings(dialog.values(), notify=True)
        else:
            self.apply_render_settings(original, notify=False)
        dialog.Destroy()

    def set_fpv_enabled(self, enable):
        enable = bool(enable)
        if enable == self.fpv_enabled:
            return
        self.fpv_enabled = enable
        self.fpv_button.SetValue(enable)
        self.follow_button.Enable(not enable)
        if self.elements is not None:
            self.elements.set_vehicle_visible(not enable)
        if self.tc is None:
            return

        camera = self.ren.GetActiveCamera()
        if enable:
            self.saved_map_view = (list(self.tc.focal), self.tc.dist,
                                   self.tc.yaw, self.tc.pitch,
                                   camera.GetViewAngle())
            self.style.interaction_enabled = False
            self.style.cancel_drag()
            camera.SetViewAngle(self.fpv_fov)
            self.update_fpv_camera()
        else:
            self.style.interaction_enabled = True
            if self.saved_map_view is not None:
                focal, dist, yaw, pitch, fov = self.saved_map_view
                self.tc.look_at(focal, dist=dist, yaw=yaw, pitch=pitch)
                camera.SetViewAngle(fov)
                self.saved_map_view = None
            if self.follow and self.elements is not None:
                self.follow_vehicle(self.elements.refresh_vehicle())
            self.on_camera_change()

    def set_follow_enabled(self, enable, notify=False):
        self.follow = bool(enable)
        self.follow_button.SetValue(self.follow)
        if self.follow and not self.fpv_enabled and self.elements is not None:
            if self.follow_vehicle(self.elements.refresh_vehicle()):
                self.on_camera_change()
        if notify:
            self.state.event_queue.put(('follow', self.follow))

    def vehicle_in_follow_region(self, vehicle_enu):
        '''Match the 2D map follow dead zone: the middle half of the view.'''
        if vehicle_enu is None:
            return False
        width, height = self.ren.GetSize()
        if width <= 0 or height <= 0:
            return False
        self.ren.SetWorldPoint(*vehicle_enu, 1.0)
        self.ren.WorldToDisplay()
        px, py, depth = self.ren.GetDisplayPoint()
        ratio = 0.25
        return (0.0 <= depth <= 1.0 and
                ratio * width < px < (1.0 - ratio) * width and
                ratio * height < py < (1.0 - ratio) * height)

    def follow_vehicle(self, vehicle_enu):
        '''Recenter only after the vehicle leaves the central follow region.'''
        if (not self.follow or self.fpv_enabled or vehicle_enu is None or
                self.vehicle_in_follow_region(vehicle_enu)):
            return False
        self.tc.look_at(vehicle_enu)
        return True

    def set_fpv_fov(self, fov):
        self.fpv_fov = min(150.0, max(20.0, float(fov)))
        if self.fpv_enabled and self.tc is not None:
            self.ren.GetActiveCamera().SetViewAngle(self.fpv_fov)
            self.render()

    def update_fpv_camera(self, vehicle_enu=None):
        if not self.fpv_enabled or self.tc is None or self.last_vehicle_pose is None:
            return
        if vehicle_enu is None:
            vehicle_enu = self.elements.refresh_vehicle()
        if vehicle_enu is None:
            return
        (_, _, _, _roll, pitch, yaw) = self.last_vehicle_pose
        self.tc.set_fpv(vehicle_enu, yaw, pitch)
        self.ren.GetActiveCamera().SetViewAngle(self.fpv_fov)
        self.terrain.update(self.tc)
        self.render()

    def on_camera_change(self):
        if self.terrain:
            self.terrain.update(self.tc)
        self.render()

    def render(self):
        self.widget.GetRenderWindow().Render()

    def look_at_latlon(self, lat, lon, amsl, dist=None):
        e = (math.radians(wrap_longitude(lon - self.terrain.lon0)) * R *
             math.cos(math.radians(self.terrain.lat0)))
        n = math.radians(lat - self.terrain.lat0) * R
        u = amsl * self.state.zexag
        self.tc.look_at((e, n, u), dist=dist)
        self.on_camera_change()

    # --------------------------------------------------------------- messages
    def handle(self, msg):
        kind = msg[0]
        if kind == 'fpvfov':
            self.set_fpv_fov(msg[1])
            return
        if kind == 'follow':
            self.set_follow_enabled(msg[1])
            return
        if kind == 'render_settings':
            (_, brightness, shading, wireframe) = msg
            self.apply_render_settings((brightness, shading, wireframe,
                                        self.fpv_fov))
            return
        if kind == 'vehicletype':
            # may arrive before the scene exists, so keep it for init_scene
            self.vehicle_type = msg[1]
            if self.elements is not None:
                self.elements.set_vehicle_type(self.vehicle_type)
                self.render()
            return
        # how the mission is drawn may arrive before there is a scene to
        # draw it in, so the frame keeps it for init_scene
        if kind == 'mission_arrows':
            self.set_mission_arrows(msg[1])
            return
        if kind == 'mission_labels':
            self.set_mission_labels(msg[1])
            return
        if kind == 'mission_label_size':
            self.set_mission_label_size(msg[1])
            return
        if kind == 'mission_style':
            self.set_mission_style(msg[1])
            return
        if kind == 'trail_length':
            self.trail_length = msg[1]
            if self.elements is not None:
                self.elements.set_trail_length(self.trail_length)
                self.render()
            return
        if kind == 'trail_ribbon':
            self.trail_ribbon, self.ribbon_width = msg[1:]
            if self.elements is not None:
                self.elements.set_trail_ribbon(self.trail_ribbon,
                                              self.ribbon_width)
                self.render()
            return
        if kind == 'volumes':
            self.set_volumes(msg[1], msg[2], msg[3])
            return
        if kind == 'kml':
            self.kml_features = list(msg[1])
            if self.elements is not None:
                self.elements.set_kml(self.kml_features,
                                      self.terrain.height_at, refresh=False)
                self.schedule_kml_refresh()
            return
        if kind == 'origin':
            if self.terrain is None:
                self.init_scene(msg[1], msg[2], msg[3])
        if self.terrain is None:
            return
        if kind == 'home':
            self.elements.set_home(msg[1])
        elif kind == 'vehicle':
            (_, lat, lon, amsl, roll, pitch, yaw) = msg
            enu = self.elements.set_vehicle(lat, lon, amsl, roll, pitch, yaw)
            self.elements.add_trail_point(lat, lon, amsl,
                                          attitude=(roll, pitch, yaw))
            self.last_vehicle = (lat, lon, amsl)
            self.last_vehicle_pose = (lat, lon, amsl, roll, pitch, yaw)
            if self.fpv_enabled:
                self.update_fpv_camera(enu)
            elif self.follow_vehicle(enu):
                self.terrain.update(self.tc)
        elif kind == 'path':
            self.elements.set_path(msg[1])
        elif kind == 'time_range':
            self.elements.set_time_range(msg[1])
        elif kind == 'mission':
            self.elements.set_mission(msg[1], msg[2] if len(msg) > 2 else None)
        elif kind == 'fence':
            self.elements.set_fence(msg[1], self.terrain.height_at)
        elif kind == 'rally':
            self.elements.set_rally(msg[1])
        elif kind == 'lookat':
            (_, lat, lon, amsl, dist) = msg
            if not self.fpv_enabled:
                self.look_at_latlon(lat, lon, amsl, dist)
        elif kind == 'center':
            if self.last_vehicle:
                self.look_at_latlon(*self.last_vehicle)

    def on_timer(self, event):
        # drain parent messages
        drained = self.initial_render
        self.initial_render = False
        for _ in range(200):
            try:
                msg = self.state.object_queue.get_nowait()
            except queue.Empty:
                break
            self.handle(msg)
            drained = True
        # drain terrain worker results
        if self.terrain is not None:
            # tile builds held the main thread for ~100ms a tick, and macOS
            # delivers the scroll saved up meanwhile as one large jump
            interacting = (
                time.monotonic() - self.last_wheel_time < INTERACTION_HOLD or
                self.style.active_button is not None)
            terrain_changed = self.terrain.process(
                self.tc, budget=INTERACTION_BUDGET if interacting else None)
            if self.terrain.mesh_revision != self.overlay_mesh_revision:
                self.overlay_mesh_revision = self.terrain.mesh_revision
                self.elements.refresh_fence(self.terrain.height_at)
                # the lines' heights are of the terrain as it was
                self.elements.forget_kml_heights()
                self.schedule_kml_refresh()
                self.schedule_volume_refresh()
                drained = True
            if terrain_changed:
                vehicle_enu = self.elements.refresh_vehicle()
                if self.fpv_enabled:
                    self.update_fpv_camera(vehicle_enu)
                if self.status_actor is not None and self.terrain.tiles:
                    self.ren.RemoveViewProp(self.status_actor)
                    self.status_actor = None
                drained = True
            if refresh_ready(self.kml_refresh_due, interacting):
                self.kml_refresh_due = None
                self.elements.refresh_kml(self.terrain.height_at)
                drained = True
            if refresh_ready(self.volume_refresh_due, interacting):
                self.volume_refresh_due = None
                self.elements.refresh_volumes(self.terrain.height_at)
                drained = True
        if drained:
            self.render()
        # close request from parent
        if self.state.close_window.acquire(False):
            self.timer.Stop()
            self.Close()

    def on_close(self, event):
        if self.terrain is not None:
            self.terrain.shutdown()
        self.Destroy()
