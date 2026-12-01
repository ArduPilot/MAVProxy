# MAVLink camera module

The `camera` module controls Camera Protocol v2 components and associated
Gimbal Protocol v2 devices. Load it with `module load camera`; `camera` prints
the command summary. Discovery is automatic from camera and gimbal heartbeats.

The module supports discovery and selection of multiple camera components,
camera information, settings, storage and capture status, still sequences,
recording, zoom, focus, photo/video mode, RGB/thermal source selection, RTSP
stream discovery and viewing, stream state, gimbal information and attitude,
and body- or earth-frame angle/rate control through an ArduPilot gimbal
manager. All mount control goes to the flight controller; there is no direct
gimbal control mode or fallback when target transmission is disabled.

`manager_gimbal_id` defaults to zero (the primary mount). Current ArduPilot
maps nonzero gimbal IDs as `instance = id - 1` rather than accepting a MAVLink
gimbal component ID, so setting it to the discovered component ID (for example
154) fails. The setting makes this workaround explicit and can be changed when
the ArduPilot mapping is corrected.

`camera view ID`, `camera view rgb`, `camera view thermal`, or `camera view all`
opens discovered RTSP streams when wxPython and an RTSP-capable OpenCV backend
are installed. Each camera menu has a **Video** submenu with one entry per
`VIDEO_STREAM_INFORMATION` stream, labelled by stream name and resolution (for
example "Thermal 1920x1080"); the submenu is rebuilt as streams are discovered.
The viewer uses the same GStreamer pipeline as `mavproxy_SIYI` when available,
and otherwise falls back to OpenCV's FFmpeg backend. Wildcard RTSP hosts are replaced by
`camera set rtsp_host ADDRESS`; conforming cameras should advertise an address
that the GCS can reach.

When the map module is loaded, the module automatically draws footprints for
all discovered cameras with available position and attitude telemetry. Each
camera has its own color and map layer (`Camera`, `Camera2`, etc.); thermal
streams use a darker shade of that camera's color. Polygon names include the
camera menu name, MAVLink system/component address and stream ID, for example
`Camera2FOV_1_101_1`. Updating one camera never removes another's polygons. The
projection uses each `VIDEO_STREAM_INFORMATION` resolution and horizontal FOV,
its associated gimbal's `GIMBAL_DEVICE_ATTITUDE_STATUS`, its vehicle's heading and the
terrain module's elevation model.  Without the terrain module it falls back to
a flat surface derived from that vehicle's `GLOBAL_POSITION_INT.relative_alt`.

Choose **Toggle Projection** in a camera's console or map menu to hide or restore
only that camera's footprints. Hiding is immediate; restoring uses cached
position telemetry when available. The command-line equivalents are
`camera for 1:101 projection toggle` and
`camera for 1:101 set show_fov false`. `camera projection` shows and refreshes the
selected camera's projection status. `camera set show_fov false` changes the
default for cameras without their own visibility override. `mount_roll`,
`mount_pitch`, `mount_yaw` and `mount_alt` provide installation offsets, and
`fov_update_interval` controls each camera's map update period (0.2 seconds by
default). Per-camera overrides apply to these settings as well as `fov_max_range`.
Partial-sky views are clipped against the maximum range in the earth frame,
then ordered as a convex ground envelope. This avoids crossed footprints and
keeps narrower streams nested inside wider streams with the same boresight.
`fov_max_range` rejects unreliable terrain intersections beyond 10 km by
default; set it to zero to disable this range limit.

## Lossless raw thermal (MT11)

AP_CameraGimbal MT11 firmware advertises an additional **Raw Thermal (16-bit)**
stream. Select it in **Camera → Video**, or run `camera view rawthermal`
(`camera view 3` also works). It needs PyAV with packet side-data support
(`python3 -m pip install 'av>=18.1'`; 18.1 tested), wxPython, NumPy and OpenCV.
The two ordinary RTSP streams and `camera view thermal` keep their display behaviour.

This stream uses FFV1/Matroska over HTTP, with experimental MAVLink stream type
200 and encoding UNKNOWN. Type 200 is a private firmware/MAVProxy agreement,
not an allocated upstream enum. Matroska identifies FFV1 and maps per-frame
JSON BlockAdditional ID 2 to experimental FourCC APCG (`0x41504347`). The reader
requires the `apcg.thermal.v1` schema and native 640x512 gray16le pixels.

The viewer defaults to white-hot greyscale, scaled to each frame's minimum and
maximum samples. The popup **Palette** menu offers Greyscale, Inferno and Turbo;
it also works while paused. This display setting is independent of the camera's
RTSP thermal palette and does not change the raw samples.

A large text panel below the image shows labelled minimum and maximum
temperatures. Hover over a pixel for its temperature on the second line; the
reading follows that pixel as new frames arrive. The popup menu offers **Pause/resume** and
**Save raw frame and metadata**. Saves go to `raw_thermal/` in the MAVProxy log
directory: a 655360-byte native little-endian `.bin` plus the matching `.json`.
All 16 bits are retained; the palette and 180-degree display rotation affect
only a display copy. Kelvin = raw / 64; Celsius = raw / 64 - 273.15.

While paused, left-click prints approximate terrain coordinates using that
frame's embedded position and vehicle/gimbal attitude. Load `terrain` first.
Required telemetry older than 250 ms is rejected; position and known yaw rates
are extrapolated over their source ages. This uses nominal thermal FOV and
receive-time timestamps, not calibrated exposure timing or lens distortion.
The ordinary map footprint still follows live MAVLink telemetry; the saved
frame metadata and paused pixel projection follow the captured frame.

SITL-MT11 currently sends a labelled full-depth sensor test pattern, not terrain
temperatures. The default raw stream rate is 5 Hz and port is RTSP port + 2
(normally 8556). Hardware throughput has to be measured before increasing it.
Use a direct network connection to the camera; support-proxy tunnelling of the
raw stream is not implemented. Reader errors are shown in the window and the
connection is retried automatically. Closing the window stops the receiver.

## Multiple cameras

Each discovered camera has its own console and map menu: **Camera**, **Camera2**,
**Camera3**, and so on, ordered by MAVLink system ID and then component ID.
On one vehicle, component 100 precedes 101 regardless of heartbeat arrival order.
The Info item identifies its MAVLink
system/component address. Matching ArduPilot proxy reports are folded into the
real camera's menu. Cameras of the same model still get separate menus.

Menu actions, settings dialogs, video-window buttons and graphs stay bound to
their camera regardless of `camera select` or `camera_component`. All cameras
are polled for updated settings and recording state. The command-line equivalent
is `camera for SYSID:COMPID COMMAND`, for example:

```
camera for 1:101 photo
camera for 1:101 custom
camera for 1:101 graph attitude
camera for 1:101 graph close
```

The last command closes only that camera's graphs. A bare `camera graph close`
closes all camera graphs. Addressed commands do not change the command-line
selection. Map footprints are independent of the command-line camera selection.

Use `camera all COMMAND [ARGS]` to run any camera command for every discovered
camera without changing the selection, for example:

```
camera all mount angle 0 -90
camera all photo
camera all record start
camera all set show_fov false
```

Each command uses that camera's settings and gimbal mapping. Duplicate
autopilot camera proxies are skipped when the physical camera is discovered.
The targeting commands `select`, `for`, and `all` cannot be nested under `all`.

Use `camera for SYSID:COMPID set NAME VALUE` to override module settings for
that camera's menus and addressed commands, such as its `rtsp_host`,
`gimbal_component` or `manager_gimbal_id`. Other settings
inherit the module defaults. Gimbal association and graphs use the camera's
advertised `gimbal_device_id`, or its explicit `gimbal_component` override.

For an ArduPilot manager (identified by its heartbeat), the module follows
`AP_Mount_MAVLink`'s mapping: gimbal component 154 belongs to MNT1, 171 to MNT2,
and 172–175 to MNT3–MNT6. This also selects the correct forwarded attitude report
when direct gimbal status is consumed by the autopilot. Discovery order does not
affect this mapping. An explicit per-camera setting overrides it:

```
camera for 1:100 set manager_gimbal_id 1
camera for 1:101 set manager_gimbal_id 2
```

Other managers still require explicit mapping when multiple cameras have distinct
gimbals and their association is ambiguous. A camera advertising a non-MAVLink
gimbal ID (1–6) already supplies its manager ID. Cameras sharing one advertised
gimbal can use the default manager setting.

Each projection needs fresh attitude telemetry for its own mount. For example,
if ArduPilot has `MNT2_TYPE=0`, discovering a second camera and its streams does
not provide mount-2 attitude. Configure the corresponding MAVLink mount backend
(`MNT2_TYPE=6`) or provide direct gimbal telemetry. `camera for SYSID:COMPID
projection` reports which mount status is missing.

## Map ROI

With more than one discovered camera, right-clicking the map opens **Set ROI →
ROI Camera1 / ROI Camera2 / … / ROI All**. The numbering matches the camera
menus and uses MAVLink address order. Each choice targets that camera's gimbal;
**ROI All** applies the clicked location to every camera. Terrain elevation
supplies the target's AMSL altitude. If terrain data or a required mount mapping
is unavailable, the command reports the problem before sending any ROI commands.
With zero or one camera, the map retains its existing **Set ROI** action.

ROI always sends a geographic location to the flight controller, with the
selected mount ID in `MAV_CMD_DO_SET_ROI_LOCATION.param1`. Clearing ROI uses
`MAV_CMD_DO_SET_ROI_NONE.param1`; angle/rate, centre and retract commands use
`MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW.param7`. These fields match the updated
MAVLink XML. The flight controller replaces its previous target and forwards
geographic ROI to gimbals that support it. MAVProxy does not stream tracking
angles. This requires FC firmware that honours the ROI mount selector.

ROI requests to the same FC are serialized because its `COMMAND_ACK` does not
identify the mount. The next queued mount starts after the current request
completes; different FCs progress independently. Clearing or replacing a pending
request retains its ACK association until completion or timeout. After retries,
cancellation or timeout, queued requests wait for a one-second quiet interval
to drain delayed replies before reusing that manager's ACK association.

MAVProxy never changes `MNTn_TARG_RATE`. Leave it nonzero so ArduPilot can
forward ROI and angle targets. If an older MAVProxy left it at zero, restore
it manually (normally 10 Hz). Disabling it does not switch to direct control.
The obsolete `camera set mount_control manager` command is accepted for startup
script compatibility; `mount_control device` reports an error.

`camera for 1:101 roi` uses the current map click, and `camera roi all` targets
all cameras. `camera for 1:101 roi clear` stops that camera's tracking. Manual
angle/rate, center, neutral and retract commands also cancel its ROI. Camera
ROI choices do not change the map's shared ROI used by other modules.
Camera components using the same mount endpoint share one tracking target:
setting another ROI replaces the previous target, and clearing or manually
controlling the mount through either camera stops that tracking.

## Clicking on video

A left click on a video window projects the clicked pixel onto the ground, using
the same pose, stream FOV and terrain as the map footprints. What happens next
depends on the click mode, chosen in the image's right-click **Click mode** menu
or with `camera set click_mode MODE`. The window title shows the current mode.

- **Flag** (`flag`, the default) places a green flag on the map at the clicked
  ground location. The next click moves the same flag.
- **Point gimbal (ROI)** (`roi`) also moves the flag, and points this camera's
  gimbal at the location as with **Set ROI** on the map, at the projected AMSL
  altitude.
- **Camera track** (`track`) asks the camera to track the image point with
  `MAV_CMD_CAMERA_TRACK_POINT`, radius `track_radius` (a fraction of image width,
  0.05 by default). Dragging out a rectangle sends
  `MAV_CMD_CAMERA_TRACK_RECTANGLE` instead. **Stop tracking** in the right-click
  menu sends `MAV_CMD_CAMERA_STOP_TRACKING`. These commands always go to the
  flight controller, with the camera's slot as their selector when it is known
  and 0 (the primary camera) otherwise.
- **Marker** (`marker`) places a blue flag that stays, and logs it like the map's
  **Marker → Flag** menu (a `marker_*.json` file). This needs the map module.

Each click also sets the shared click location used by other commands. A click
that cannot be projected, for example above the horizon or without position or
gimbal attitude, does nothing.

## Live graphs

Choose **Camera → Graphs** in the console or map menu. Graphs use MAVProxy's
usual live graph windows and require wxPython and matplotlib. The available
graphs are gimbal attitude, angular rates (all axes, pitch only, or yaw only),
gimbal flags, failure flags, sample time, camera zoom, focus, capture mode, TMax,
vehicle height above terrain, and vehicle battery voltage. `camera graph`
lists the command names; for example, `camera graph attitude` or
`camera graph rates`. `camera graph close` closes all camera graph windows.

Each window stays bound to the camera/gimbal selected by its menu or command,
identified in its title. Open another window to graph another camera. Gimbal
graphs use direct `GIMBAL_DEVICE_ATTITUDE_STATUS` when available, otherwise
ArduPilot's reports for `manager_gimbal_id` (zero selects primary mount 1).
Attitude is in degrees and rates in degrees/second; yaw uses the frame reported
by that source, without the SIYI protocol's sign inversion. The flags graph
helps identify frame/mode changes. Sample time is the sender's boot time in
seconds. Capture mode is the camera photo/video enum, not SIYI's gimbal mode.
Camera zoom/focus/mode update at the camera state polling interval.

**TMax** (`camera graph tmax`) plots the thermal stream's maximum temperature
in degrees Celsius from `CAMERA_THERMAL_RANGE.max`. Each graph is bound to its
camera and thermal stream. Cameras advertising `CAMERA_CAP_FLAGS_HAS_THERMAL_RANGE`
are requested to stream thermal telemetry at 5 Hz, including when no graph is
open so that it is available in the telemetry log. Set `camera set temperature_rate N`
to change the rate (zero disables requests for streaming). Opening TMax also
probes cameras that do not advertise the capability, but firmware must implement
the thermal-range message; an RTSP thermal image alone does not provide temperatures.

Graphs need their corresponding MAVLink messages to arrive; unsupported or
unknown values are not plotted. In particular, angular rates may be unavailable
in an autopilot's forwarded status even when attitude is available. Terrain
height and battery voltage come from the selected vehicle's autopilot. Voltage
is the total pack voltage, without `siyi.scr`'s aircraft-specific six-cell divisor.
SIYI's controller demand/error, encoder, motor-voltage and threshold
graphs have no equivalent telemetry in AP_CameraGimbal and are not included.

## Hotspot map markers

`camera hotspot 60` enables flame markers for the selected camera whenever a
`CAMERA_THERMAL_RANGE` report has a maximum temperature strictly above 60 °C.
The threshold defaults to zero (disabled); `camera hotspot 0` stops new markers
without removing existing ones. `camera hotspot` shows the current threshold.
Use `camera for SYSID:COMPID hotspot 60` to set another camera's threshold, or
`camera all hotspot 60` to enable all discovered cameras.

The hottest point is projected using its report's stream ID, normalized image
coordinates, and the same live vehicle/gimbal pose and terrain model as a video
click. The coordinates are fractions of the sensor, so when the camera has one
raw thermal stream its size and FOV are used in place of the reported stream's,
which may be scaled to another shape. No video viewer needs to be open. Missing
coordinates, stream geometry or ground intersections, or a vehicle position or
attitude more than five seconds old, produce no marker. Reports for
non-MAVLink cameras attached to autopilots (`camera_device_id` other than zero)
are ignored because their stream/mount mapping is not available.

Detections from one camera within 50 m of an existing marker are grouped with
it. The flame sits at the centroid of the group, and its label gives the
hottest temperature seen and the number of detections, for example
`79 C (32)`. A yellow circle around a group reaches its furthest detection,
showing the scatter of its newest 10,000 projected positions. Markers are
redrawn at most once a second and are drawn above the survey coverage overlay.

The 4,000 most recently updated markers are retained on all loaded maps and
return when a map is reopened.

`camera hotspot clear` clears all flames. **Clear Hotspots** in a camera's menu
clears that camera's flames; the command equivalent is
`camera for SYSID:COMPID hotspot clear`. Clearing leaves thresholds enabled,
so new hot frames can add markers again. Unloading the camera module removes
its hotspot markers. Enabling detection requests thermal-range telemetry,
including a probe for cameras that do not advertise the capability; the camera
firmware must implement the message.

## Camera detection markers

A camera that detects objects itself, such as AP_CameraGimbal's thermal hotspot
detector, reports each object with the position the camera worked out for it.
`camera detect on` shows these for the selected camera, `camera detect off`
stops adding or updating markers from reports, and `camera detect` shows the
current setting. It is off by default. `camera for SYSID:COMPID detect on` and
`camera all detect on` select other cameras. The setting belongs to the camera
it was given to: if MAVProxy later selects a camera component in place of the
autopilot's proxy, run the command again.

Reports arrive in `DATA96` messages of type 68 from the camera's own component,
with a payload that follows the `CAMERA_DETECTION` message. Each object is
drawn as a red camera icon at the reported position on the `Thermal objects`
layer, labelled with its object ID and, for a heat source, its peak
temperature, for example `D3 182C`. The marker follows the object's updates,
which the camera sends at most once a second. When the camera reports the
object lost, the marker stays where it was with its label in brackets,
`(D3 182C)`. A marker is also bracketed when nothing has been heard about its
object for 30 seconds, for example through a telemetry dropout; the object's
next update brings the same marker back. So does a later report of an object
the camera had reported lost. The newest report to arrive always updates its
object's marker; report times are not compared. A camera that restarts counts
its object IDs from 1 again, so its new objects take over the markers with
those IDs; `camera detect clear` starts afresh.

The position is the camera's; MAVProxy does not project it again. A report
with an unknown payload version, or without a usable position, is ignored, as
are reports from a camera that has not been discovered yet.

This is separate from `camera hotspot`, which marks the hottest point of each
`CAMERA_THERMAL_RANGE` report with a flame using MAVProxy's own projection.
Both can be on at once.

`camera detect clear` removes all detection markers, and **Clear Detections**
in a camera's menu removes that camera's. The 4,000 most recent markers are
kept on all loaded maps and return when a map is reopened. Unloading the
camera module removes them.

## Custom camera settings

Choose **Camera → Custom Settings** in the console or map menu, or run
`camera custom`. Each menu opens its own camera's dialog. The command uses the
selected camera; use
`camera select SYSID:COMPID` when more than one camera is discovered.
Automatic selection prefers a matching camera component over ArduPilot's
duplicate camera information from component 1. The autopilot proxy does not
serve the camera's extended parameters. Autopilot definitions are loaded only
when explicitly selected or requested, avoiding duplicate downloads and
parameter requests. Explicit selections are preserved.

`CAMERA_INFORMATION.cam_definition_uri` supplies the camera's XML definition.
HTTP, HTTPS and MAVFTP downloads and XZ-compressed definitions are supported.
Camera settings require pymavlink 2.4.38 or later and defusedxml (installed by
MAVProxy). Definitions are limited to 4 MiB before and after XZ decompression;
MAVFTP enforces the transfer limit before buffering data. DTDs and XML entities
are rejected. HTTP redirects must remain HTTP/HTTPS. Camera-advertised URLs
may refer to local or private networks, so only connect trusted MAVLink peers.
Load `module load ftp` for MAVFTP URLs. Downloads run without blocking camera
telemetry. A changed URI or definition version reloads the metadata and values.
Use `camera definition` to retry a download, or `camera definition FILE|URL` to
load an explicit definition, such as a vendor-supplied local XML file.

The dialog preserves XML order across tabs, with checkboxes for booleans,
dropdowns for named options, sliders for bounded stepped values, and numeric
fields for other settings. Checkboxes, dropdowns and released sliders apply
immediately; numeric fields apply on Enter or their Apply button. Values are
validated against the type, bounds, steps and currently allowed options.
Read-only settings cannot be changed, and settings that have not replied to
parameter requests remain disabled. XML defaults are metadata, not assumed
current camera values. Vendor-specific `custom` binary types have no editor.

Changes use binary `PARAM_EXT_SET` values and wait for `PARAM_EXT_ACK`.
Pending writes, rejections and timeouts are shown in the dialog. Exclusion
rules, conditional option ranges and dependent parameter refreshes follow the
camera definition, including self-refreshing actions such as Workswell's NUC.
Incoming camera values update open dialogs, and periodic reads pick up changes
made by another controller. **Refresh** requests the full parameter list with
`PARAM_EXT_REQUEST_LIST`, then retries missing parameters individually. Closing a
dialog does not undo changes already applied to the camera.

`camera params` lists the received values, and `camera param NAME VALUE`
provides the same validated, acknowledged writes from the command line.

## ArduPilot and MT11 configuration

For the MT11, use one `CAM1_TYPE=6` MAVLink Camera v2 backend and one
`MNT1_TYPE=6` MAVLink mount backend on the same `NET_P1` MAVLink connection.
The MT11 is one camera component (100) with visible and thermal streams, not
two camera components. `CAM2_TYPE=6` searches for camera component 101 and does
not help select or view the MT11's second stream. A second camera backend will
be useful only if a future device exposes a second `MAV_TYPE_CAMERA` component.

Camera commands are addressed to the selected camera component and routed by
ArduPilot. Mount commands use `MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW` addressed to
the autopilot, which then drives its configured mount backend. This preserves
ArduPilot mount arbitration and frame handling.

## Current limitations

- Standard MAVLink has no stable messages for the MT11 LiDAR, thermal palette,
  thermal gain/environment corrections, radiometric raw frames, temperature
  extrema (the current thermal-range message is work in progress), or the
  vendor-specific face-down and gimbal modes. These remain unavailable here.
- The current MT11 camera service supports vehicle-frame gimbal commands. It
  does not yet consume vehicle attitude well enough to advertise direct
  earth-frame control; earth-frame commands must pass through ArduPilot.
- `VIDEO_STREAM_INFORMATION` describes compressed video. It does not transport
  video inside MAVLink, so the GCS still needs IP reachability to each RTSP URL.
- Viewing requires wxPython and an OpenCV backend with appropriate RTSP and
  H.264/H.265 decoder support. MAVProxy's usual OpenCV/FFmpeg packages provide
  this even when OpenCV was not compiled with GStreamer.
- Camera definition parameters (`PARAM_EXT_*`) are not yet implemented by the
  MT11 camera app. Basic controls are discovered from `CAMERA_INFORMATION` and
  stream configuration from `VIDEO_STREAM_INFORMATION`.
- MAVLink signing and encryption are properties of the surrounding link. The
  MT11 currently emits unsigned MAVLink and its RTSP transport is unencrypted.

## Camera command routing

All MAVLink operations use the existing MAVProxy master link. On ArduPilot,
photo start/stop, recording start/stop, zoom and focus are
addressed to the FC when its cached `CAMn_TYPE=6` and `CAMn_COMPID` parameters
identify exactly one backend for the selected camera. `CAMn_COMPID=0` uses the
usual component `100 + n - 1`. The command carries the one-based camera slot
in its selector: param1 for capture/recording and stop tracking, param3 for
zoom/focus, param4 for track point and param5 for track rectangle.
Mappings use only the selected vehicle's FC parameters; discovery order is
irrelevant. Missing or ambiguous mappings keep the camera component address
so FC routing delivers the command to that camera without guessing a slot.

Source selection is not implemented by ArduPilot's MAVLink camera backend;
mode changes and stream start/stop have no corresponding ArduPilot camera
handler either, so their destination stays the camera component. Discovery, status,
thermal telemetry requests, XML extended parameters and MAVFTP also retain
their component addresses and are routed over the FC link. RTSP/HTTP video and
HTTP definition downloads use the advertised URLs; the FC does not proxy them.
