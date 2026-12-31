'''
Async terrain manager for the 3D map.

Fetches ArduPilot quantized-mesh terrain tiles, decodes them, and drapes
satellite imagery (via mp_tile) over them with view-dependent texture LOD.
Network + decode + imagery happen on a background worker thread; VTK object
creation happens on the main GUI thread (drained via process()).
'''

import math
import os
import queue
import itertools
import threading
import time
import urllib.request
import warnings

import numpy as np
import vtk
# import via vtkmodules, not the vtk.* aliases: vtk is a plain module that fakes
# a package with __path__, which pyinstaller cannot follow into a frozen build
from vtkmodules.util import numpy_support

from quantized_mesh_tile import decode as qmt_decode
from quantized_mesh_tile.global_geodetic import GlobalGeodetic

from MAVProxy.modules.mavproxy_map import mp_tile

R = 6378137.0
QUANTIZED_BASE = "https://plot.ardupilot.org/quantized"
CACHE_DIR = os.path.join(mp_tile.default_cache_path(), "quantized")

# a 3D view drapes hundreds of imagery tiles before it looks like anything, and
# the fetches are latency bound rather than bandwidth bound, so run them in
# parallel. One at a time takes minutes on a high latency link such as WSL2.
TILE_DOWNLOAD_THREADS = 8
# how long imagery which failed is left before a drape is built again for
# it, and how often that is looked at
RETRY_DELAY = 20.0
RETRY_CHECK = 1.0

# ArduPilot tiles include the optional lighting extension. This decoder warns
# when it skips that extension, but map3d computes its own VTK normals anyway.
warnings.filterwarnings(
    "ignore",
    message=r"Skipping unsupported terrain tile extension \(id=1, length=\d+ bytes\).*",
    category=UserWarning,
    module=r"quantized_mesh_tile\.terrain")


def wrap_longitude(lon):
    '''a longitude, or a difference of two, as the one from -180 up to 180
    it is.  Differences wrapped take the short way round, so that either side
    of the antimeridian is next to the other rather than the world apart'''
    return (lon + 180.0) % 360.0 - 180.0


def enu(lat, lon, h, lat0, lon0):
    e = math.radians(wrap_longitude(lon - lon0)) * R * math.cos(math.radians(lat0))
    n = math.radians(lat - lat0) * R
    return e, n, h


def np_rgb_to_texture(img):
    h, w = img.shape[:2]
    flat = np.ascontiguousarray(img[::-1])    # vtkImageData origin is bottom-left
    vimg = vtk.vtkImageData()
    vimg.SetDimensions(w, h, 1)
    arr = numpy_support.numpy_to_vtk(flat.reshape(-1, 3), deep=1,
                                     array_type=vtk.VTK_UNSIGNED_CHAR)
    arr.SetNumberOfComponents(3)
    vimg.GetPointData().SetScalars(arr)
    tex = vtk.vtkTexture()
    tex.SetInputData(vimg)
    tex.InterpolateOn()
    tex.EdgeClampOn()
    return tex


def fetch_terrain_tile(z, x, y, timeout=30):
    path = os.path.join(CACHE_DIR, str(z), str(x), "%d.terrain" % y)
    if not os.path.exists(path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        url = "%s/%d/%d/%d.terrain" % (QUANTIZED_BASE, z, x, y)
        req = urllib.request.Request(url, headers={"Accept": "application/octet-stream"})
        # a socket timeout is per read, so a tile dripping in a few bytes at
        # a time would hold the caller for as long as it liked: give the
        # whole fetch the deadline the caller asked for
        deadline = time.time() + timeout
        response = urllib.request.urlopen(req, timeout=timeout)
        # read() waits to fill its buffer, however long the bytes take to
        # come; read1() hands back what has arrived
        read = getattr(response, 'read1', response.read)
        chunks = []
        while True:
            chunk = read(64 * 1024)
            if not chunk:
                break
            chunks.append(chunk)
            if time.time() > deadline:
                raise TimeoutError("terrain tile took longer than %gs"
                                   % timeout)
        data = b"".join(chunks)
        # publish atomically under a unique name: the viewer child process and
        # the module share this cache, so a reader must never see a partial tile
        tmppath = "%s.tmp.%u.%u" % (path, os.getpid(), threading.get_ident())
        with open(tmppath, "wb") as f:
            f.write(data)
        os.replace(tmppath, path)
    with open(path, "rb") as f:
        gz = f.read(2) == b"\x1f\x8b"
    return path, gz


def decode_terrain(z, x, y, timeout=30):
    '''worker-safe: return dict(bbox, verts, idx) using numpy only'''
    g = GlobalGeodetic(True)
    bbox = g.TileBounds(x, y, z)
    path, gz = fetch_terrain_tile(z, x, y, timeout)
    tile = qmt_decode(path, bbox, gzipped=gz)
    verts = np.array(tile.getVerticesCoordinates())
    nv = len(verts)
    mask = 0xFFFF if nv <= 0x10000 else 0xFFFFFFFF
    idx = (np.array(tile.indices) & mask).astype(np.int64).reshape(-1, 3)
    return {"bbox": bbox, "verts": verts, "idx": idx}


_sample_cache = {}


def sample_terrain(lat, lon, zoom=12, cache_only=False, timeout=30):
    '''return terrain elevation (m AMSL) at lat/lon from the quantized mesh
    (same source we render), or None. Decoded tiles are cached. Assumes the
    regular grid mesh ArduPilot publishes; falls back to the tile mean for a
    non-grid tile.

    cache_only returns None rather than fetching/decoding a missing tile, so
    callers on a latency-sensitive thread can defer the work; timeout is how
    long a caller which does fetch waits for the whole tile.'''
    g = GlobalGeodetic(True)
    lon = wrap_longitude(lon)
    x, y = g.LonLatToTile(lon, lat, zoom)
    key = (zoom, x, y)
    dec = _sample_cache.get(key)
    if dec is None:
        if cache_only:
            return None
        try:
            dec = decode_terrain(zoom, x, y, timeout)
        except Exception:
            return None
        _sample_cache[key] = dec
    (W, S, E, N) = dec["bbox"]
    verts = dec["verts"]
    n = int(round(len(verts) ** 0.5))
    if n * n != len(verts) or E == W or N == S:
        return float(np.mean(verts[:, 2]))
    # vertex grid is row-major, row 0 = north edge, col 0 = west edge
    fx = min(n - 1, max(0.0, (lon - W) / (E - W) * (n - 1)))
    fy = min(n - 1, max(0.0, (N - lat) / (N - S) * (n - 1)))
    x0, y0 = int(fx), int(fy)
    x1, y1 = min(n - 1, x0 + 1), min(n - 1, y0 + 1)
    tx, ty = fx - x0, fy - y0
    h = verts[:, 2]
    top = h[y0 * n + x0] * (1 - tx) + h[y0 * n + x1] * tx
    bot = h[y1 * n + x0] * (1 - tx) + h[y1 * n + x1] * tx
    return float(top * (1 - ty) + bot * ty)


def overlay_actor(geometry, colour, opacity, lift):
    '''a see-through surface over geometry, raised lift (world units)'''
    mapper = vtk.vtkPolyDataMapper()
    mapper.SetInputData(geometry)
    mapper.ScalarVisibilityOff()
    actor = vtk.vtkActor()
    actor.SetMapper(mapper)
    style_overlay(actor, colour, opacity, lift)
    prop = actor.GetProperty()
    # mostly ambient, so it reads as a tint, with enough diffuse for the
    # slopes under it to show
    prop.SetAmbient(0.55)
    prop.SetDiffuse(0.45)
    prop.SetSpecular(0.0)
    prop.BackfaceCullingOff()
    return actor


def style_overlay(actor, colour, opacity, lift):
    actor.SetPosition(0.0, 0.0, lift)
    prop = actor.GetProperty()
    prop.SetColor(*colour)
    prop.SetOpacity(opacity)


# seconds the new tops of volumes wait for the rest being cut before they
# are shown anyway.  Shown together, a finer tile's top and the coarser one
# cut back to make room for it arrive at once, with no doubled or missing
# piece between
ROOF_SETTLE = 1.0

# metres by which a finer tile's box is grown when it is left out of the
# top drawn over a coarser one: far too little to see
COVER_MARGIN = 0.01


def plane_clip(geometry, origin, normal, both=False):
    '''the part of a surface on the side of an upright plane through an
    east/north point which normal points to, and with both, the part on the
    other side as well.  A plane clips exactly: where it crosses a triangle
    the new points are interpolated along the triangle's edges, so they lie
    on the surface'''
    plane = vtk.vtkPlane()
    plane.SetOrigin(origin[0], origin[1], 0.0)
    plane.SetNormal(normal[0], normal[1], 0.0)
    clipper = vtk.vtkClipPolyData()
    clipper.SetInputData(geometry)
    clipper.SetClipFunction(plane)
    clipper.SetGenerateClippedOutput(both)
    clipper.Update()
    if both:
        return (clipper.GetOutput(), clipper.GetClippedOutput())
    return clipper.GetOutput()


def append(pieces):
    '''surfaces made one'''
    pieces = [p for p in pieces if p.GetNumberOfCells()]
    if not pieces:
        return vtk.vtkPolyData()
    if len(pieces) == 1:
        return pieces[0]
    appender = vtk.vtkAppendPolyData()
    for piece in pieces:
        appender.AddInputData(piece)
    appender.Update()
    return appender.GetOutput()


def loop_triangles(loop):
    '''an east/north loop split into triangles, each anticlockwise.  VTK can
    leave part of a concave loop out without a word, as of a ring-shaped
    sector with closely spaced points along its arcs, or with corners
    written twice a centimetre apart: so points closer than LOOP_MERGE to
    the one before are left out, the triangles' area is checked against
    the loop's, and where some is lost, the loop is split again other ways,
    keeping the closest'''
    loop = merged_points(loop)
    if len(loop) < 3:
        return []
    want = loop_area(loop)
    best = None
    for (origin, tolerance) in (((0.0, 0.0), 1e-9), (loop[0], 1e-9),
                                ((0.0, 0.0), None), (loop[0], None)):
        triangles = _split_loop(loop, origin, tolerance)
        error = abs(triangles_area(triangles) - want)
        if best is None or error < best[0]:
            best = (error, triangles)
        if error <= LOOP_AREA_SLACK * want:
            break
    (error, triangles) = best
    # a loop crossing itself, whose area is no guide, may have none, and
    # be split into no triangles at all
    if not triangles or error > LOOP_AREA_WARN * want:
        # its hash, not its points, which may be many
        key = hash(tuple(loop))
        if key not in _warned_loops:
            _warned_loops.add(key)
            print("map3d: a volume's top of %u points could not be split "
                  "whole; it may cross itself" % len(loop))
    return triangles


# points of a loop closer than this, in metres, to the one before are one
LOOP_MERGE = 0.05
# a top short of more than this share of its loop's area is reported, once
LOOP_AREA_WARN = 0.01
_warned_loops = set()


def merged_points(loop):
    '''a loop without the points closer than LOOP_MERGE to the one kept
    before them, nor a last one that close to the first'''
    kept = []
    for p in loop:
        if not kept or math.hypot(p[0] - kept[-1][0],
                                  p[1] - kept[-1][1]) >= LOOP_MERGE:
            kept.append(p)
    while (len(kept) > 1 and math.hypot(kept[-1][0] - kept[0][0],
                                        kept[-1][1] - kept[0][1]) < LOOP_MERGE):
        kept.pop()
    return kept


# the share of a loop's area its triangles may differ by, as sliver
# triangles along a straight run are dropped
LOOP_AREA_SLACK = 1e-4


def loop_area(loop):
    '''the area inside an east/north loop'''
    return 0.5 * abs(sum(loop[i - 1][0] * loop[i][1] - loop[i][0] * loop[i - 1][1]
                         for i in range(len(loop))))


def triangles_area(triangles):
    return 0.5 * sum(abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
                     for (a, b, c) in triangles)


class CutNotWanted(Exception):
    '''a cut being made is wanted no more'''


def _split_loop(loop, origin, tolerance):
    '''loop_triangles(), with the loop's points taken about origin, and the
    triangle filter given tolerance, or its own where that is None'''
    (oe, on) = origin
    points = vtk.vtkPoints()
    for (e, n) in loop:
        points.InsertNextPoint(e - oe, n - on, 0.0)
    cells = vtk.vtkCellArray()
    cells.InsertNextCell(len(loop), list(range(len(loop))))
    polygon = vtk.vtkPolyData()
    polygon.SetPoints(points)
    polygon.SetPolys(cells)
    splitter = vtk.vtkTriangleFilter()
    splitter.SetInputData(polygon)
    if tolerance is not None and hasattr(splitter, 'SetTolerance'):
        # VTK before 9.2 has only its own
        splitter.SetTolerance(tolerance)
    splitter.Update()
    out = splitter.GetOutput()
    triangles = []
    for i in range(out.GetNumberOfCells()):
        ids = out.GetCell(i).GetPointIds()
        if ids.GetNumberOfIds() != 3:
            continue
        (a, b, c) = [(p[0] + oe, p[1] + on) for p in
                     (out.GetPoint(ids.GetId(j)) for j in range(3))]
        cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        if cross != 0.0:
            triangles.append((a, b, c) if cross > 0 else (a, c, b))
    return triangles


def cut_to_loop(geometry, loop, alive=None):
    '''the part of a surface inside an east/north loop, cut exactly along
    it, whichever way it winds: the loop is split into triangles, and the
    surface clipped to each by the planes through its sides.  Raises
    CutNotWanted where alive is given, and says between triangles that the
    cut is not wanted now'''
    es = [e for (e, _) in loop]
    ns = [n for (_, n) in loop]
    # the box round the loop first, so each triangle has less to clip
    for (origin, normal) in (((min(es), 0.0), (1.0, 0.0)),
                             ((max(es), 0.0), (-1.0, 0.0)),
                             ((0.0, min(ns)), (0.0, 1.0)),
                             ((0.0, max(ns)), (0.0, -1.0))):
        geometry = plane_clip(geometry, origin, normal)
        if geometry.GetNumberOfCells() == 0:
            return geometry
    (x0, x1, y0, y1, _, _) = geometry.GetBounds()
    pieces = []
    for (a, b, c) in loop_triangles(loop):
        if alive is not None and not alive():
            raise CutNotWanted()
        # a triangle of a loop spread over many tiles may miss this one
        if (max(a[0], b[0], c[0]) < x0 or min(a[0], b[0], c[0]) > x1 or
                max(a[1], b[1], c[1]) < y0 or min(a[1], b[1], c[1]) > y1):
            continue
        piece = geometry
        for (p, q) in ((a, b), (b, c), (c, a)):
            # the side of p->q the triangle is on: to its left
            piece = plane_clip(piece, p, (p[1] - q[1], q[0] - p[0]))
            if piece.GetNumberOfCells() == 0:
                break
        pieces.append(piece)
    return append(pieces)


def outside_box(geometry, box):
    '''the part of a surface outside a (west, east, south, north) box,
    clipped exactly: what is west of it, then what is left east of it, and
    so on round'''
    (w, e, s, n) = box
    pieces = []
    rest = geometry
    for (origin, normal) in (((w, 0.0), (-1.0, 0.0)), ((e, 0.0), (1.0, 0.0)),
                             ((0.0, s), (0.0, -1.0)), ((0.0, n), (0.0, 1.0))):
        (outside, rest) = plane_clip(rest, origin, normal, both=True)
        pieces.append(outside)
        if rest.GetNumberOfCells() == 0:
            break
    return append(pieces)


def loop_box(loop):
    '''(west, east, south, north) of an east/north loop'''
    es = [e for (e, _) in loop]
    ns = [n for (_, n) in loop]
    return (min(es), max(es), min(ns), max(ns))


def boxes_meet(a, b):
    return a[0] <= b[1] and a[1] >= b[0] and a[2] <= b[3] and a[3] >= b[2]


def uncovered(geometry, covers):
    '''a surface less the (west, east, south, north) boxes covers.  Each box
    is grown by COVER_MARGIN, so where two meet no zero-width sliver is left
    along the line between them'''
    (x0, x1, y0, y1, _, _) = geometry.GetBounds()
    for (cw, ce, cs, cn) in covers:
        (cw, ce) = (cw - COVER_MARGIN, ce + COVER_MARGIN)
        (cs, cn) = (cs - COVER_MARGIN, cn + COVER_MARGIN)
        if cw <= x0 and ce >= x1 and cs <= y0 and cn >= y1:
            return vtk.vtkPolyData()
        if cw < x1 and ce > x0 and cs < y1 and cn > y0:
            geometry = outside_box(geometry, (cw, ce, cs, cn))
            if geometry.GetNumberOfCells() == 0:
                break
    return geometry


def cut_roofs(geometry, wanted, alive=None):
    '''({loop: (covers, surface, or None)}, loops whose cut failed) for the
    top of each (loop, covers) of wanted over a surface, which is left
    alone: the part of it inside the loop, less covers.  Uses only the VTK
    objects it is given and makes, so it can run on a worker thread.  Where
    alive is given and says the cuts are wanted no more, gives up, with
    ({}, set())'''
    bases = {}
    cuts = {}
    failed = set()
    for (loop, covers) in wanted:
        # asked here too, as where finer tiles cover the loop no cut is
        # begun to ask it
        if alive is not None and not alive():
            return ({}, set())
        cuts[loop] = (covers, None)
        try:
            if covers not in bases:
                bases[covers] = uncovered(geometry, covers)
            base = bases[covers]
            if base.GetNumberOfCells() == 0:
                continue
            surface = cut_to_loop(base, loop, alive)
            if surface.GetNumberOfCells():
                # cut loose from the filters which made it
                roof = vtk.vtkPolyData()
                roof.DeepCopy(surface)
                cuts[loop] = (covers, roof)
        except CutNotWanted:
            return ({}, set())
        except Exception:
            # the rest are cut still
            failed.add(loop)
    return (cuts, failed)


def lod_tile_set(g, z_fine, fx0, fx1, fy0, fy1, z_min, ring):
    '''nested quadtree LOD: fine tiles, then coarser rings. Returns set of (z,x,y)'''
    out = set((z_fine, x, y)
              for x in range(fx0, fx1 + 1) for y in range(fy0, fy1 + 1))
    hx0, hx1, hy0, hy1 = fx0, fx1, fy0, fy1
    z = z_fine
    while z - 1 >= z_min:
        z -= 1
        skx0, skx1 = (hx0 + 1) // 2, (hx1 - 1) // 2
        sky0, sky1 = (hy0 + 1) // 2, (hy1 - 1) // 2
        ox0, ox1 = hx0 // 2 - ring, hx1 // 2 + ring
        oy0, oy1 = hy0 // 2 - ring, hy1 // 2 + ring
        for x in range(ox0, ox1 + 1):
            for y in range(oy0, oy1 + 1):
                if skx0 <= x <= skx1 and sky0 <= y <= sky1:
                    continue
                out.add((z, x, y))
        hx0, hx1, hy0, hy1 = ox0, ox1, oy0, oy1
    return out


class Tile:
    '''one terrain tile (main-thread VTK objects + view-dependent drape)'''
    def __init__(self, decoded, lat0, lon0, zexag, z_offset,
                 brightness=1.25, shading=True, wireframe=False):
        self.bbox = decoded["bbox"]                 # (W,S,E,N)
        self.verts = decoded["verts"]
        idx = decoded["idx"]
        self.zoff = z_offset
        nv = len(self.verts)

        pts = vtk.vtkPoints()
        pts.SetNumberOfPoints(nv)
        for i in range(nv):
            lon, lat, h = self.verts[i]
            e, n, u = enu(lat, lon, h, lat0, lon0)
            pts.SetPoint(i, e, n, u * zexag + z_offset)
        cells = vtk.vtkCellArray()
        for tri in idx:
            cells.InsertNextCell(3, [int(tri[0]), int(tri[1]), int(tri[2])])
        clat = 0.5 * (self.bbox[1] + self.bbox[3])
        clon = 0.5 * (self.bbox[0] + self.bbox[2])
        ce, cn, cu = enu(clat, clon, float(np.mean(self.verts[:, 2])), lat0, lon0)
        self.center = (ce, cn, cu * zexag + z_offset)

        poly = vtk.vtkPolyData()
        poly.SetPoints(pts)
        poly.SetPolys(cells)
        normals = vtk.vtkPolyDataNormals()
        normals.SetInputData(poly)
        normals.SplittingOff()
        normals.Update()
        self.geo = normals.GetOutput()
        self.locator = None
        bounds = self.geo.GetBounds()
        # (west, east, south, north), east/north
        self.extent = tuple(bounds[:4])
        self.z_min = bounds[4]
        self.z_max = bounds[5]
        self.tcoords = vtk.vtkFloatArray()
        self.tcoords.SetNumberOfComponents(2)
        self.tcoords.SetNumberOfTuples(nv)
        self.geo.GetPointData().SetTCoords(self.tcoords)
        mapper = vtk.vtkPolyDataMapper()
        mapper.SetInputData(self.geo)
        self.actor = vtk.vtkActor()
        self.actor.SetMapper(mapper)
        self.apply_render_settings(brightness, shading, wireframe)
        self.tex_key = None     # currently applied drape key
        # and the mean zoom of the imagery it draws
        self.tex_zoom = None
        self.want_key = None    # most recently requested drape key
        # whether the applied drape shows all its imagery, or imagery of a
        # lower zoom where its own failed; the imagery tiles it shows
        # placeholders for, each with the zoom of the imagery drawn there, or
        # -1 for none; those of them it shows no imagery for, and those it
        # shows the loading icon for
        self.tex_complete = False
        self.tex_missing = set()
        self.tex_gaps = {}
        self.tex_uncovered = set()
        self.tex_loading = set()
        # when it was last built again, or held, for imagery which failed:
        # imagery tile key -> time.monotonic()
        self.tex_retried = {}
        # a drape that wants imagery still downloading: its key, the imagery
        # tiles it waits for, whether it is worth showing should they fail,
        # and its gaps, as tex_gaps
        self.wait_key = None
        self.wait_missing = set()
        self.wait_fills = False
        self.wait_gaps = {}
        # see-through surfaces raised over this tile, as TerrainManager
        # set_overlays() describes them, and the overlay each draws
        self.overlay_actors = []
        self.overlays_shown = []
        # this tile's surface inside each loop, less covers: loop ->
        # (covers, surface, or None): what a top is drawn from, however it
        # is coloured or raised
        self.cuts = {}
        # the job cutting more, if one is, and a copy of the surface for it
        # to cut; and the loops whose cut failed, so the coarser tile is left
        # to draw their tops here
        self.roof_job = None
        self.cut_geo = None
        self.failed_loops = set()

    def clear_wait(self):
        self.wait_key = None
        self.wait_missing = set()
        self.wait_fills = False
        self.wait_gaps = {}

    def retried(self, keys, now):
        '''those of the imagery tiles keys a drape was built again, or held,
        for within RETRY_DELAY'''
        return set(k for k in keys
                   if now - self.tex_retried.get(k, -RETRY_DELAY) < RETRY_DELAY)

    def apply_render_settings(self, brightness, shading, wireframe):
        prop = self.actor.GetProperty()
        brightness = min(2.0, max(0.25, float(brightness)))
        prop.SetAmbient(min(1.0, 0.35 * brightness))
        prop.SetDiffuse(min(1.0, 0.8 * brightness))
        prop.SetColor(*(min(1.0, c * brightness)
                        for c in (0.55, 0.6, 0.5)))
        prop.SetLighting(bool(shading))
        if shading:
            prop.SetInterpolationToPhong()
        if wireframe:
            prop.SetRepresentationToWireframe()
        else:
            prop.SetRepresentationToSurface()

    def overlays_over(self, boxed):
        '''of boxed, (overlay, box of its loop) pairs, the overlays over
        this tile'''
        return [o for (o, box) in boxed if boxes_meet(box, self.extent)]

    def cuts_wanted(self, overlays, covers_for):
        '''(loop, covers) for each loop of overlays not yet cut for the
        covers covers_for(loop) gives'''
        (wanted, seen) = ([], set())
        for (_, _, loop, _, _) in overlays:
            if loop in seen:
                continue
            seen.add(loop)
            covers = covers_for(loop)
            done = self.cuts.get(loop)
            if done is None or done[0] != covers:
                wanted.append((loop, covers))
        return tuple(wanted)

    def take_cuts(self, overlays, cuts):
        '''keep cuts, with those still wanted by overlays'''
        loops = set(o[2] for o in overlays)
        self.cuts = dict((loop, cut) for (loop, cut) in self.cuts.items()
                         if loop in loops)
        self.cuts.update(cuts)

    def show_overlays(self, ren, overlays, zexag):
        '''put up a top for each of overlays whose loop is cut, in place of
        those on show.  Cheap: it cuts nothing'''
        self.remove_overlays(ren)
        for overlay in overlays:
            (_, agl, loop, colour, opacity) = overlay
            surface = self.cuts.get(loop, (None, None))[1]
            if surface is None:
                continue
            actor = overlay_actor(surface, colour, opacity, agl * zexag)
            ren.AddActor(actor)
            self.overlay_actors.append(actor)
            self.overlays_shown.append(overlay)

    def set_overlays(self, ren, overlays, zexag, covers=()):
        '''raise a see-through copy of this tile for each overlay, cut to
        the overlay's loop, here and now.  covers are the (west, east, south,
        north) east/north boxes of the finer tiles over this one, which are
        left out: there they draw the surface, and two see-through layers
        would show as a darker band at each change of detail'''
        covers = tuple(covers)
        overlays = self.overlays_over([(o, loop_box(o[2])) for o in overlays])
        wanted = self.cuts_wanted(overlays, lambda loop: covers)
        self.take_cuts(overlays, cut_roofs(self.geo, wanted)[0])
        self.show_overlays(ren, overlays, zexag)

    def take_roofs(self):
        '''the (overlay, actor) of each top on show, which this tile no
        longer has'''
        roofs = list(zip(self.overlays_shown, self.overlay_actors))
        (self.overlay_actors, self.overlays_shown) = ([], [])
        return roofs

    def cut_geometry(self):
        '''a copy of this tile's surface, made once, for a worker to cut
        tops from while the renderer draws the tile.  Only one worker has it
        at a time'''
        if self.cut_geo is None:
            points = vtk.vtkPoints()
            points.DeepCopy(self.geo.GetPoints())
            polys = vtk.vtkCellArray()
            polys.DeepCopy(self.geo.GetPolys())
            self.cut_geo = vtk.vtkPolyData()
            self.cut_geo.SetPoints(points)
            self.cut_geo.SetPolys(polys)
        return self.cut_geo

    def remove_overlays(self, ren):
        for actor in self.overlay_actors:
            ren.RemoveActor(actor)
        (self.overlay_actors, self.overlays_shown) = ([], [])

    def remove(self, ren):
        ren.RemoveActor(self.actor)
        self.remove_overlays(ren)

    def height_at(self, e, n):
        '''Return the rendered world Z at an east/north point, or None.'''
        if self.locator is None:
            self.locator = vtk.vtkStaticCellLocator()
            self.locator.SetDataSet(self.geo)
            self.locator.BuildLocator()
            self.geo_bounds = self.geo.GetBounds()
        # a point on the tile's edge, as its bounds give it, can fall just
        # outside the mesh, whose points are rounded to single precision
        (x0, x1, y0, y1) = self.geo_bounds[:4]
        e = min(max(e, x0), x1)
        n = min(max(n, y0), y1)
        intersections = vtk.vtkPoints()
        cell_ids = vtk.vtkIdList()
        margin = max(1000.0, self.z_max - self.z_min)
        found = self.locator.IntersectWithLine(
            (e, n, self.z_max + margin),
            (e, n, self.z_min - margin),
            1.0e-6, intersections, cell_ids)
        if not found or intersections.GetNumberOfPoints() == 0:
            return None
        return max(intersections.GetPoint(i)[2]
                   for i in range(intersections.GetNumberOfPoints()))

    def texture_request(self, campos, screen_h, mt, fov_deg=30.0):
        '''Compute the desired full-tile drape (cheap, main thread).

        A texture must cover the complete mesh tile. Applying imagery for only
        the camera-visible subsection makes VTK clamp the texture coordinates
        of the remaining vertices to an edge pixel, producing long stretched
        streaks in low-angle and FPV views.
        '''
        W, S, E, N = self.bbox
        mid = 0.5 * (N + S)
        dist = math.sqrt(sum((campos[i] - self.center[i]) ** 2 for i in range(3)))
        gsd = max(0.3, dist * 2.0 * math.tan(math.radians(fov_deg) / 2.0) / screen_h)
        img_zoom = int(round(math.log2(
            2 * math.pi * R * math.cos(math.radians(mid)) / (gsd * 256))))
        img_zoom = max(mt.min_zoom, min(mt.max_zoom, img_zoom))
        tile_w_m = math.radians(E - W) * R * math.cos(math.radians(mid))
        tex_w = min(1024, max(256, int(tile_w_m / gsd)))
        key = (img_zoom, tex_w)
        if self.wait_key is not None and key != self.wait_key:
            # the camera has moved off the drape waiting for its imagery, or
            # whose imagery failed: coming back to it asks again
            self.clear_wait()
        if key == self.tex_key or key == self.wait_key:
            return None
        return key, (W, S, E, N, img_zoom, tex_w)

    def apply_texture(self, img, vw, vs, ve, vn, tex_w, key):
        '''main thread: attach the draped image and recompute UVs'''
        dlon = math.radians(ve - vw)
        C = tex_w / dlon
        tex_h = img.shape[0]
        myn = mp_tile.mercator_y(vn)
        for i in range(len(self.verts)):
            lon, lat, _ = self.verts[i]
            x = C * math.radians(lon - vw)
            y = C * (myn - mp_tile.mercator_y(lat))
            u = min(1.0, max(0.0, x / tex_w))
            v = min(1.0, max(0.0, 1.0 - y / tex_h))
            self.tcoords.SetTuple2(i, u, v)
        self.tcoords.Modified()
        self.actor.SetTexture(np_rgb_to_texture(img))
        self.tex_key = key


def build_texture_image(mt, lock, vw, vs, ve, vn, img_zoom, tex_w, priority=0.0,
                        built=None):
    '''worker thread: assemble the draped Mercator image for a tile. Does NOT
    block on downloads (mp_tile fetches imagery on its own thread); missing
    imagery comes back as placeholders. Returns the image, the keys of the
    imagery tiles it shows placeholders for, those of them drawn from
    imagery of a lower zoom, each with that zoom, those of them it shows
    the loading icon for, and the mean zoom of the imagery it draws, or
    None for none.  built is the download revision from before it was begun,
    if known.

    priority is the tile's rank from the camera, so the imagery queue drains
    from the middle of the view outwards however the workers interleave.'''
    dlon = math.radians(ve - vw)
    C = tex_w / dlon
    tex_h = max(1, int(round(C * (mp_tile.mercator_y(vn) - mp_tile.mercator_y(vs)))))
    gw = R * math.cos(math.radians(vn)) * dlon
    missing = set()
    covered = {}
    with lock:   # mp_tile's in-memory cache is not thread-safe
        img = mt.area_to_image(vn, vw, tex_w, tex_h, gw, zoom=img_zoom,
                               priority=priority, missing=missing,
                               covered=covered)
    # drawn with a placeholder while they download: those queued, or whose
    # download finished since it was begun, as against those which had
    # failed already.  "loading", though a lower zoom may draw some
    loading = mt.still_pending(missing)
    if built is not None:
        (_, finished) = mt.finished_since(built)
        loading |= missing if finished is None else missing & finished
    count = len(mt.area_to_tile_list(vn, vw, tex_w, tex_h, gw, zoom=img_zoom))
    return img, missing, covered, loading, mean_zoom(count, img_zoom,
                                                     missing, covered)


def mean_zoom(count, img_zoom, missing, covered):
    '''the mean zoom of the imagery a drape of count imagery tiles draws:
    img_zoom where its own is drawn, that of those drawn from a lower zoom
    as covered gives it; or None where it draws none'''
    own = max(0, count - len(missing))
    drawn = own + len(covered)
    if drawn == 0:
        return None
    return (own * img_zoom + sum(covered.values())) / float(drawn)


# the most zoom levels below a tile mp_tile draws it from, as it halves the
# 256 pixel tile each level down until nothing is left
LOWRES_DEPTH = 8


def lower_zoom_arrived(arrived, gaps):
    '''whether, of the set of imagery tiles arrived, one covers one of the
    imagery tiles of the dict gaps, and is of a lower zoom than it, but a
    higher one than that gaps gives it: the zoom of the imagery drawn there,
    or -1 for none'''
    for (((x, y), zoom, service), drawn) in gaps.items():
        # load_tile_lowres() looks no further down than LOWRES_DEPTH
        for shift in range(1, min(zoom - drawn, LOWRES_DEPTH + 1)):
            if ((x >> shift, y >> shift), zoom - shift, service) in arrived:
                return True
    return False


class TerrainManager:
    def __init__(self, renderer, mt, lat0, lon0, zexag=1.0,
                 zoom_fine=12, lod_min=8, ring=1, fine_radius=2, screen_h=800,
                 brightness=1.25, shading=True, wireframe=False):
        self.ren = renderer
        self.mt = mt
        self.lat0 = lat0
        self.lon0 = lon0
        self.zexag = zexag
        self.zoom_fine = zoom_fine
        self.lod_min = lod_min
        self.ring = ring
        self.fine_radius = fine_radius
        self.screen_h = screen_h
        self.brightness = brightness
        self.shading = shading
        self.wireframe = wireframe
        self.mesh_revision = 0
        # the tiles finest first, as height_at() looks through them, and the
        # mesh_revision they are for: sorting them for each of the many
        # heights a draped line asks for was most of its time
        self.tiles_by_detail = ([], None)
        self.g = GlobalGeodetic(True)
        self.tiles = {}                 # (z,x,y) -> Tile
        self.inflight = set()           # jobs queued/running
        self.jobs = queue.Queue()
        self.results = queue.Queue()
        self.tex_lock = threading.Lock()
        self.download_revision = mt.download_revision()
        self.retry_at = 0.0
        self.last_tc = None
        self._init_roofs()
        self.stop = False
        self.workers = [threading.Thread(target=self._worker, daemon=True)
                        for _ in range(6)]
        for w in self.workers:
            w.start()

    def set_render_settings(self, brightness, shading, wireframe):
        self.brightness = min(2.0, max(0.25, float(brightness)))
        self.shading = bool(shading)
        self.wireframe = bool(wireframe)
        for tile in self.tiles.values():
            tile.apply_render_settings(self.brightness, self.shading,
                                       self.wireframe)

    def _init_roofs(self):
        # see-through surfaces over the terrain, as set_overlays() takes
        # them, each with the box round its loop
        self.overlays = []
        self.overlay_boxes = []
        # tiles whose tops may need cutting again
        self.overlay_due = set()
        # cuts made and waiting to go up with the rest: tile key -> {loop:
        # (covers, surface, or None)}, and since when any change has waited
        self.roofs_ready = {}
        self.roofs_since = None
        # the (tile, overlay, actor) tops of tiles paged out, which stay up
        # until the tops which take their place do; tile numbers each tile
        # paged out
        self.retiring = []
        # a number for each job, and those whose results are still wanted
        self.roof_jobs = itertools.count()
        self.roof_jobs_live = set()
        # the loops each job wanted is cutting
        self.roof_job_loops = {}

    def set_overlays(self, overlays):
        '''overlays: (key, agl, loop, rgb, opacity) for each see-through
        surface to draw agl metres above the terrain, inside loop, a list of
        (east, north) points: the top of a volume whose ceiling is above the
        terrain.  Returns whether anything changed'''
        overlays = [(key, float(agl), tuple(tuple(p) for p in loop),
                     tuple(colour), float(opacity))
                    for (key, agl, loop, colour, opacity) in overlays]
        if overlays == self.overlays:
            return False
        self.overlays = overlays
        self.overlay_boxes = [(o, loop_box(o[2])) for o in overlays]
        # at once, from what is cut already: the tops of overlays gone, such
        # as volumes hidden, go, as the walls do, and those coloured or
        # raised differently change.  Only new loops need cutting, on the
        # workers
        for tile in self.tiles.values():
            tile.show_overlays(self.ren, tile.overlays_over(self.overlay_boxes),
                               self.zexag)
        self.retiring = self._match_retiring(overlays)
        if not overlays:
            # what is being cut, or was, is wanted no more.  A worker may
            # have a tile's copy of its surface still: the next job has a
            # copy of its own.  Those not yet begun let theirs go now
            self.roof_jobs_live = set()
            self.roof_job_loops = {}
            self._drop_queued_cuts()
            for tile in self.tiles.values():
                tile.roof_job = None
                tile.cut_geo = None
                tile.cuts = {}
                tile.failed_loops = set()
            self.roofs_ready = {}
            self._settled()
        else:
            # cuts not yet begun of loops gone, as of a volume hidden, are
            # not made: their tiles are cut again for what is wanted now,
            # rather than a new top there waiting for them
            loops = set(o[2] for o in overlays)
            for (key, number) in self._drop_queued_cuts(
                    unwanted=lambda loop: loop not in loops):
                self.roof_jobs_live.discard(number)
                tile = self.tiles.get(key)
                if tile is not None and tile.roof_job == number:
                    tile.roof_job = None
            # one a worker is making stops between triangles.  The worker
            # may have the tile's copy of its surface a while yet: the next
            # cut has a copy of its own
            for tile in self.tiles.values():
                number = tile.roof_job
                if (number is not None and
                        self.roof_job_loops.get(number, set()) - loops):
                    self.roof_jobs_live.discard(number)
                    tile.roof_job = None
                    tile.cut_geo = None
        self.overlay_due.update(self.tiles)
        return True

    def _match_retiring(self, overlays):
        '''the tops of tiles paged out, each given to an overlay of its own
        with its loop and height, or failing that its loop, and styled for
        it; those with none of their own are taken down'''
        tiles = {}
        for (number, overlay, actor) in self.retiring:
            tiles.setdefault(number, []).append((overlay, actor))
        retiring = []
        for (number, tops) in tiles.items():
            free = list(overlays)
            unmatched = []
            for same_height in (True, False):
                for (overlay, actor) in tops:
                    match = None
                    for candidate in free:
                        if candidate[2] == overlay[2] and (
                                candidate[1] == overlay[1] or
                                not same_height):
                            match = candidate
                            break
                    if match is None:
                        unmatched.append((overlay, actor))
                        continue
                    free.remove(match)
                    (_, agl, _, colour, opacity) = match
                    style_overlay(actor, colour, opacity, agl * self.zexag)
                    retiring.append((number, match, actor))
                (tops, unmatched) = (unmatched, [])
            for (_, actor) in tops:
                self.ren.RemoveActor(actor)
        return retiring

    def _overlay_all(self):
        '''after tiles come or go: what each covers of another changes'''
        if self.overlays or self.retiring:
            self.overlay_due.update(self.tiles)

    def _page_out(self, key):
        tile = self.tiles.pop(key)
        # its tops stay up until those taking their place are cut
        number = next(self.roof_jobs)
        self.retiring.extend((number, overlay, actor)
                             for (overlay, actor) in tile.take_roofs())
        tile.remove(self.ren)
        self.overlay_due.discard(key)
        self.roofs_ready.pop(key, None)
        self._settled()
        # a job for it is not wanted, nor taken for one for a tile loaded
        # in its place
        if tile.roof_job is not None:
            self.roof_jobs_live.discard(tile.roof_job)
            self._drop_queued_cuts({tile.roof_job})

    def _settled(self):
        '''with nothing waiting, the next change waits its full time'''
        if not self.roofs_ready and not self.retiring:
            self.roofs_since = None

    def _cut_roofs(self):
        '''have the workers cut the tops of the tiles due them, one job a
        tile at a time, and put the tops up once all of them are back.
        Returns whether any went up or down'''
        for key in list(self.overlay_due):
            tile = self.tiles.get(key)
            if tile is None:
                self.overlay_due.discard(key)
                continue
            if tile.roof_job is not None:
                continue        # looked at again when it is back
            self.overlay_due.discard(key)
            overlays = tile.overlays_over(self.overlay_boxes)
            if not overlays:
                self._drop_ready(key, tile)
                continue
            covers_for = self._covers_for(key, tile)
            wanted = tile.cuts_wanted(overlays, covers_for)
            ready = self.roofs_ready.get(key)
            if ready is not None:
                if (all(cut[0] == covers_for(loop)
                        for (loop, cut) in ready.items()) and
                        all(loop in ready for (loop, _) in wanted)):
                    continue
                # cut for finer tiles which have since come or gone
                self._drop_ready(key, tile)
                wanted = tile.cuts_wanted(overlays, covers_for)
            if not wanted:
                continue
            job = next(self.roof_jobs)
            tile.roof_job = job
            self.roof_jobs_live.add(job)
            self.roof_job_loops[job] = set(loop for (loop, _) in wanted)
            jid = ("O",) + key
            self.inflight.add(jid)
            self.jobs.put(("overlay", jid, (key, job, wanted,
                                            tile.cut_geometry())))
        self._settled()
        if not self.roofs_ready and not self.retiring:
            return False
        now = time.monotonic()
        if self.roofs_since is None:
            self.roofs_since = now
        waiting = any(t.roof_job is not None for t in self.tiles.values())
        if waiting and now - self.roofs_since < ROOF_SETTLE:
            return False
        for (key, cuts) in self.roofs_ready.items():
            tile = self.tiles[key]
            overlays = tile.overlays_over(self.overlay_boxes)
            tile.take_cuts(overlays, cuts)
            tile.show_overlays(self.ren, overlays, self.zexag)
        for (_, _, actor) in self.retiring:
            self.ren.RemoveActor(actor)
        self.roofs_ready = {}
        self.retiring = []
        self.roofs_since = None
        return True

    def _drop_queued_cuts(self, numbers=None, unwanted=None):
        '''take the cuts no worker has begun off the queue, with their copies
        of a tile's surface: all of them, those of the job numbers given, or
        those cutting a loop unwanted says is wanted no more.  Returns the
        (key, job number) of each'''
        def dropped(job):
            if job[0] != "overlay":
                return False
            (_, number, wanted, _) = job[2]
            if numbers is not None:
                return number in numbers
            if unwanted is not None:
                return any(unwanted(loop) for (loop, _) in wanted)
            return True
        with self.jobs.mutex:
            queued = list(self.jobs.queue)
            self.jobs.queue.clear()
            self.jobs.queue.extend(job for job in queued if not dropped(job))
        gone = []
        for job in queued:
            if dropped(job):
                self.inflight.discard(job[1])
                self.roof_job_loops.pop(job[2][1], None)
                gone.append(job[2][:2])
        return gone

    def _drop_ready(self, key, tile):
        '''a tile's waiting cut is wanted no more.  Whether its loops' cuts
        failed went with it: where it, or the cut the tile holds for a loop,
        failed, the held one is made again.  Its surface is kept meanwhile,
        as the top on show is drawn from it'''
        ready = self.roofs_ready.pop(key, None)
        for loop in ready or ():
            held = tile.cuts.get(loop)
            if held is not None and (loop in tile.failed_loops or
                                     held[1] is None):
                # covers of None suit no tiles, so it is cut again
                tile.cuts[loop] = (None, held[1])

    def _roofs_back(self, key, job, wanted, cuts, failed):
        '''a worker has done job, cutting the (loop, covers) of wanted from a
        tile, but for the loops failed; cuts is None where all of it
        failed'''
        tile = self.tiles.get(key)
        self.roof_jobs_live.discard(job)
        self.roof_job_loops.pop(job, None)
        if tile is None or tile.roof_job != job:
            return
        tile.roof_job = None
        loops = set(loop for (loop, _) in wanted)
        if cuts is None:
            cuts = dict((loop, (covers, None)) for (loop, covers) in wanted)
            failed = loops
        # a failed cut is not made again, only to fail again; and the
        # coarser tile under it is left to draw its top there
        before = tile.failed_loops
        tile.failed_loops = (before - loops) | set(failed)
        if tile.failed_loops != before:
            self._overlay_all()
        self.roofs_ready[key] = cuts
        # the tops wanted may have changed while it was cut
        self.overlay_due.add(key)

    def _covers_for(self, key, tile):
        '''a function giving, for a loop, the east/north boxes of the loaded
        tiles finer than a tile which lie over it.  Only loaded ones: where a
        finer tile is still on its way, or failed, or failed to have the
        loop's top cut, the coarse one still draws the top'''
        (x0, x1, y0, y1) = tile.extent
        finer = []
        for (other_key, other) in self.tiles.items():
            if other_key[0] <= key[0]:
                continue
            (w, e, s, n) = other.extent
            if w < x1 and e > x0 and s < y1 and n > y0:
                finer.append((other.extent, other.failed_loops))
        every = tuple(sorted(extent for (extent, _) in finer))
        if not any(failed for (_, failed) in finer):
            return lambda loop: every
        return lambda loop: tuple(sorted(
            extent for (extent, failed) in finer if loop not in failed))

    def _covers(self, key, tile, loop=None):
        return self._covers_for(key, tile)(loop)

    def lowest_height(self, south, west, north, east):
        '''the lowest rendered world Z of the tiles over a lat/lon box, or
        None where none of them is loaded'''
        lowest = None
        for tile in self.tiles.values():
            (w, s, e, n) = tile.bbox
            if w > east or e < west or s > north or n < south:
                continue
            if lowest is None or tile.z_min < lowest:
                lowest = tile.z_min
        return lowest

    def _worker(self):
        while not self.stop:
            try:
                kind, jid, payload = self.jobs.get(timeout=0.2)
            except queue.Empty:
                continue
            self._do_job(kind, jid, payload)
            # not kept while idle: it may be a copy of a tile's surface
            payload = None

    def _do_job(self, kind, jid, payload):
        try:
            if kind == "decode":
                (z, x, y) = payload
                self.results.put(("decode", jid, decode_terrain(z, x, y)))
            elif kind == "texture":
                (_tilekey, _tkey, params, priority) = payload
                (vw, vs, ve, vn, img_zoom, tex_w) = params
                # imagery arriving from now on may not be in it
                built = self.mt.download_revision()
                (img, missing, covered, loading,
                 drawn) = build_texture_image(
                    self.mt, self.tex_lock, vw, vs, ve, vn, img_zoom,
                    tex_w, priority, built)
                self.results.put(("texture", jid,
                                  (img, missing, covered, loading, drawn,
                                   built, payload)))
            elif kind == "overlay":
                # VTK lets go of Python's lock while it cuts, so this does not
                # hold up the main thread
                (key, job, wanted, geometry) = payload
                if job in self.roof_jobs_live:
                    # given up on between triangles once not wanted, as
                    # for a volume hidden or a tile paged out
                    (cuts, failed) = cut_roofs(
                        geometry, wanted,
                        lambda: job in self.roof_jobs_live and not self.stop)
                else:
                    (cuts, failed) = ({}, set())    # not wanted now
                self.results.put(("overlay", jid,
                                  (key, job, wanted, cuts, failed)))
        except Exception as e:
            if kind == "overlay":
                # no tops, rather than wait on them for ever
                (key, job, wanted, _) = payload
                self.results.put(("overlay", jid,
                                  (key, job, wanted, None, None)))
            else:
                self.results.put(("error", jid, e))

    def focal_latlon(self, tc):
        foclat = self.lat0 + math.degrees(tc.focal[1] / R)
        foclon = wrap_longitude(self.lon0 + math.degrees(
            tc.focal[0] / (R * math.cos(math.radians(self.lat0)))))
        return foclat, foclon

    def desired_set(self, foclat, foclon):
        fx, fy = self.g.LonLatToTile(foclon, foclat, self.zoom_fine)
        r = self.fine_radius
        z_min = self.lod_min if self.ring > 0 else self.zoom_fine
        raw = lod_tile_set(self.g, self.zoom_fine, fx - r, fx + r, fy - r, fy + r,
                           z_min, self.ring)
        # clamp/wrap to the valid EPSG:4326 TMS tile range (y bounded, x wraps)
        out = set()
        for (z, x, y) in raw:
            ny = self.g.GetNumberOfYTilesAtZoom(z)
            nx = self.g.GetNumberOfXTilesAtZoom(z)
            if y < 0 or y >= ny:
                continue
            out.add((z, x % nx, y))
        return out

    def height_at(self, lat, lon):
        '''Return rendered terrain world Z at lat/lon, preferring fine tiles.'''
        e, n, _ = enu(lat, lon, 0.0, self.lat0, self.lon0)
        lon = wrap_longitude(lon)
        # the antimeridian is the edge of tiles either side, whichever way
        # their bounds give it
        seam = abs(lon) == 180.0
        (tiles, revision) = self.tiles_by_detail
        if revision != self.mesh_revision:
            tiles = [tile for (_, tile) in
                     sorted(self.tiles.items(), reverse=True)]
            self.tiles_by_detail = (tiles, self.mesh_revision)
        for tile in tiles:
            west, south, east, north = tile.bbox
            if not south <= lat <= north:
                continue
            if not (west <= lon <= east or
                    (seam and (west <= -180.0 or east >= 180.0))):
                continue
            height = tile.height_at(e, n)
            if height is not None:
                return height
        return None

    def update(self, tc):
        '''called on camera settle: page in/out terrain + request textures'''
        foclat, foclon = self.focal_latlon(tc)
        want = self.desired_set(foclat, foclon)
        # page in missing terrain

        def tile_priority(key):
            z, x, y = key
            west, south, east, north = self.g.TileBounds(x, y, z)
            clat = 0.5 * (south + north)
            clon = 0.5 * (west + east)
            dlat = clat - foclat
            dlon = wrap_longitude(clon - foclon) * math.cos(math.radians(foclat))
            return (-z, dlat * dlat + dlon * dlon)

        for (z, x, y) in sorted(want, key=tile_priority):
            jid = ("D", z, x, y)
            if (z, x, y) not in self.tiles and jid not in self.inflight:
                self.inflight.add(jid)
                self.jobs.put(("decode", jid, (z, x, y)))
        # page out far tiles
        removed_tile = False
        for key in list(self.tiles.keys()):
            if key not in want:
                self._page_out(key)
                removed_tile = True
        if removed_tile:
            self.mesh_revision += 1
            self._overlay_all()
        # request textures for present tiles (at most one outstanding per tile),
        # nearest the camera first. The rank goes down to mp_tile so the imagery
        # queue is ordered too: several workers fetch tiles concurrently, so the
        # order jobs are queued in does not by itself decide the download order
        fov_deg = tc.cam.GetViewAngle()
        for rank, key in enumerate(sorted(self.tiles.keys(), key=tile_priority)):
            tile = self.tiles[key]
            req = tile.texture_request(tc.pos, self.screen_h, self.mt, fov_deg)
            if req is None:
                continue
            tkey, params = req
            jid = ("T", key)
            if jid in self.inflight:
                continue
            # a newer drape supersedes one waiting for its imagery
            tile.clear_wait()
            if tile.want_key is None or tkey[0] != tile.want_key[0]:
                # a new zoom: its imagery is other imagery
                tile.tex_retried = {}
            tile.want_key = tkey
            self.inflight.add(jid)
            self.jobs.put(("texture", jid, (key, tkey, params, rank)))

    def process(self, tc, budget=None):
        '''main thread: drain worker results, build/update VTK. Returns True if
        anything changed (caller should render). budget, in seconds, stops
        draining early so the main thread stays free while the camera moves'''
        start = time.monotonic()
        self.last_tc = tc
        changed = False
        redrape = False
        added_tile = False
        revision = self.mt.download_revision()
        if revision != self.download_revision and budget is None:
            # not while the camera moves: it looks at the disk
            (revision, arrived) = self.mt.arrived_since(self.download_revision)
            self.download_revision = revision
            redrape = self.downloads_finished(arrived)
        now = time.monotonic()
        if budget is None and now >= self.retry_at:
            self.retry_at = now + RETRY_CHECK
            redrape = self.retry_failed(now) or redrape
        want = self.desired_set(*self.focal_latlon(tc)) if tc is not None else None
        for _ in range(64):
            if budget is not None and time.monotonic() - start > budget:
                break
            try:
                kind, jid, payload = self.results.get_nowait()
            except queue.Empty:
                break
            self.inflight.discard(jid)
            if kind == "decode":
                (z, x, y) = jid[1:]
                if want is not None and (z, x, y) not in want:
                    continue   # camera moved on; don't build a tile we'll drop
                zoff = -(self.zoom_fine - z) * 3.0
                try:
                    tile = Tile(payload, self.lat0, self.lon0, self.zexag, zoff,
                                self.brightness, self.shading, self.wireframe)
                except Exception:
                    continue
                self.tiles[(z, x, y)] = tile
                self.ren.AddActor(tile.actor)
                self.mesh_revision += 1
                changed = True
                added_tile = True
            elif kind == "texture":
                (img, missing, drawn_from, loading, drawn, built,
                 (tilekey, tkey, params, _priority)) = payload
                (vw, vs, ve, vn, img_zoom, tex_w) = params
                tile = self.tiles.get(tilekey)
                if tile is None:
                    continue
                if tkey != tile.want_key:
                    # asked for before the tile was paged out and back in:
                    # the tile there now asked for nothing while this ran,
                    # so ask for what it wants
                    redrape = True
                    continue
                pending = self.mt.still_pending(missing)
                (_, since) = self.mt.arrived_since(built)
                if since is None:
                    arrived = self.mt.downloaded(missing - pending)
                else:
                    arrived = missing & since
                covered = set(drawn_from)
                gaps = dict((k, drawn_from.get(k, -1)) for k in missing)
                # what it lacks drawn from a lower zoom, and its imagery no
                # coarser, on the whole, than that on show: should what it
                # lacks fail, it is no worse
                fills = missing <= covered and (
                    tile.tex_zoom is None or
                    (drawn is not None and drawn >= tile.tex_zoom))
                # imagery the drape was rebuilt for, or held for, lately,
                # which is being fetched again: not held for again
                held = pending - tile.retried(pending, time.monotonic())
                # better imagery of a lower zoom for a gap arrived while it
                # was built
                better = bool(gaps) and (since is None or
                                         lower_zoom_arrived(since, gaps))
                if arrived and not (pending and tile.tex_complete):
                    # some imagery arrived while this was built: build again,
                    # showing this meanwhile unless the tile shows better.
                    # A tile which does, with more imagery still to come, is
                    # held as below, or shown, and built once that is in.
                    # Where it is, what failed meanwhile is not held for
                    # again, should the drape built now fetch it again.  A
                    # tile with nothing complete holds nothing back, and
                    # has what failed retried at once
                    if tile.tex_complete:
                        now = time.monotonic()
                        for key in missing - pending - arrived:
                            tile.tex_retried[key] = now
                    if not tile.tex_complete:
                        tile.apply_texture(img, vw, vs, ve, vn, tex_w, tkey)
                        tile.tex_zoom = drawn
                        tile.tex_missing = set()
                        tile.tex_gaps = {}
                        tile.tex_uncovered = set()
                        tile.tex_loading = set()
                        tile.tex_key = None
                        changed = True
                    redrape = True
                elif tile.tex_complete and (held or not fills) and better:
                    # held back, but built from less than there is now:
                    # built again rather than held
                    redrape = True
                elif held and tile.tex_complete:
                    # keep the imagery on show rather than replace it with
                    # placeholders; draw this once its imagery arrives.  If it
                    # fills what it lacks, built again should the imagery
                    # fail.  Meanwhile the camera may have moved on
                    tile.wait_key = tkey
                    tile.wait_missing = missing
                    tile.wait_fills = fills
                    tile.wait_gaps = gaps
                    redrape = True
                elif missing and tile.tex_complete and not fills:
                    # the imagery it lacks failed to download, and would be
                    # drawn as placeholders: keep what is on show, and do not
                    # ask for this again until the camera wants something
                    # else, the imagery arrives, fetched for another tile, or
                    # _retry_held() tries it again while the camera is still.
                    # Meanwhile the camera may have moved on
                    tile.wait_key = tkey
                    tile.wait_missing = missing
                    tile.wait_fills = False
                    tile.wait_gaps = gaps
                    redrape = True
                else:
                    # complete; or what failed to download is drawn from a
                    # lower zoom, as it is when zooming in to imagery on show;
                    # or nothing better on show: placeholders for imagery
                    # still on its way, or that failed to come
                    tile.apply_texture(img, vw, vs, ve, vn, tex_w, tkey)
                    tile.tex_zoom = drawn
                    failed = missing - pending
                    # or no worse than a complete drape it takes the place
                    # of, as when imagery lost is asked for again
                    tile.tex_complete = ((not pending and failed <= covered) or
                                         (tile.tex_complete and fills))
                    # what failed may yet arrive, fetched for another tile
                    tile.tex_missing = missing
                    tile.tex_gaps = gaps
                    tile.tex_uncovered = missing - covered
                    tile.tex_loading = loading
                    changed = True
                    if better:
                        # better imagery of a lower zoom for a gap arrived
                        # while it was built: built again, it draws that
                        # there
                        tile.tex_key = None
                        redrape = True
            elif kind == "overlay":
                self._roofs_back(*payload)
        if added_tile:
            # a new tile draws its tops, and leaves out of a coarser one's
            # what it covers
            self._overlay_all()
        overlaid = self._cut_roofs()
        # after building new tiles, or once imagery a drape waits for has
        # arrived, request their textures
        if (changed or redrape) and tc is not None:
            self.update(tc)
        return changed or overlaid

    def downloads_finished(self, arrived):
        '''after downloads: forget the drapes whose imagery has arrived, so
        the next update asks for them again, and built again they show it.
        arrived is the keys of the imagery tiles downloaded since last time,
        or None if that is not known.  Returns whether any drape is to be
        asked for again'''
        redrape = False
        now = time.monotonic()
        for tile in self.tiles.values():
            # where none of it arrived, the tile keeps waiting, so is not
            # asked for again, but keeps what it lacks: another tile's drape
            # may yet fetch it
            if tile.wait_missing and not self.mt.still_pending(tile.wait_missing):
                got = self.mt.downloaded(tile.wait_missing)
                if got:
                    # what did not come is not held for again, should the
                    # drape built now fetch it again
                    for key in tile.wait_missing - got:
                        tile.tex_retried[key] = now
                    tile.clear_wait()
                    redrape = True
                elif tile.wait_fills:
                    # none of it came, but the drape draws what it lacks
                    # from a lower zoom: built again, from what is in the
                    # cache now, as that may have improved.  Not held again
                    # for the same imagery, should it be fetched again
                    for key in tile.wait_missing:
                        tile.tex_retried[key] = now
                    tile.clear_wait()
                    redrape = True
            if tile.wait_gaps and (arrived is None or lower_zoom_arrived(
                    arrived, tile.wait_gaps)):
                # better imagery of a lower zoom arrived for a gap in the
                # drape waiting: built again, it draws that there
                tile.clear_wait()
                redrape = True
            if tile.tex_missing and not self.mt.still_pending(tile.tex_missing):
                if self.mt.downloaded(tile.tex_missing):
                    tile.tex_key = None
                    tile.tex_missing = set()
                    tile.tex_gaps = {}
                    tile.tex_uncovered = set()
                    tile.tex_loading = set()
                    redrape = True
                    continue
                # what is still missing failed: complete if a lower zoom
                # draws it all
                tile.tex_complete = not tile.tex_uncovered
                if self._retry(tile, now):
                    redrape = True
                    continue
            if tile.tex_gaps and (arrived is None or lower_zoom_arrived(
                    arrived, tile.tex_gaps)):
                # better imagery of a lower zoom arrived for a gap in the
                # drape: built again, it draws that there.  What it lacks is
                # left as it is until the drape built is shown; and any
                # drape held is built again too, so is asked for
                tile.tex_key = None
                tile.clear_wait()
                redrape = True
        return redrape

    def _retry(self, tile, now):
        '''where a drape shows the loading icon for imagery which failed,
        build it again, to draw a lower zoom there, or the unavailable icon;
        but for the same imagery only every RETRY_DELAY, as imagery which
        failed without being marked unavailable is fetched again each time.
        Returns whether it is to be built again'''
        if (tile.tex_key is None or not tile.tex_loading or
                self.mt.still_pending(tile.tex_loading)):
            return False
        retry = tile.tex_loading - tile.retried(tile.tex_loading, now)
        if not retry:
            return False
        for key in retry:
            tile.tex_retried[key] = now
        tile.tex_key = None
        return True

    def retry_failed(self, now):
        '''every RETRY_CHECK, while the camera is still: drapes whose failed
        imagery is due another try.  Returns whether any is to be built
        again'''
        redrape = False
        for tile in self.tiles.values():
            redrape = self._retry(tile, now) or redrape
            redrape = self._retry_held(tile, now) or redrape
        return redrape

    def _retry_held(self, tile, now):
        '''where a drape is held for imagery which failed, build it again,
        so the imagery is asked for again: one dropped read should not keep
        the tile at the old zoom until the camera moves.  For the same
        imagery only every RETRY_DELAY.  Returns whether it is to be built
        again'''
        if (tile.wait_key is None or not tile.wait_missing or
                self.mt.still_pending(tile.wait_missing)):
            return False
        retry = tile.wait_missing - tile.retried(tile.wait_missing, now)
        if not retry:
            return False
        for key in retry:
            tile.tex_retried[key] = now
        tile.clear_wait()
        return True

    def shutdown(self):
        self.stop = True
