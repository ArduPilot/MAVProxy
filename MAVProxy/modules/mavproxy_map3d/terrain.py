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

    def height_at(self, e, n):
        '''Return the rendered world Z at an east/north point, or None.'''
        if self.locator is None:
            self.locator = vtk.vtkStaticCellLocator()
            self.locator.SetDataSet(self.geo)
            self.locator.BuildLocator()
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

    def _worker(self):
        while not self.stop:
            try:
                kind, jid, payload = self.jobs.get(timeout=0.2)
            except queue.Empty:
                continue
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
            except Exception as e:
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
        if lon == -180.0:
            # the antimeridian is either tile's edge; 180 is the one tiles have
            lon = 180.0
        (tiles, revision) = self.tiles_by_detail
        if revision != self.mesh_revision:
            tiles = [tile for (_, tile) in
                     sorted(self.tiles.items(), reverse=True)]
            self.tiles_by_detail = (tiles, self.mesh_revision)
        for tile in tiles:
            west, south, east, north = tile.bbox
            if not (west <= lon <= east and south <= lat <= north):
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
                self.ren.RemoveActor(self.tiles[key].actor)
                del self.tiles[key]
                removed_tile = True
        if removed_tile:
            self.mesh_revision += 1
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
        # after building new tiles, or once imagery a drape waits for has
        # arrived, request their textures
        if (changed or redrape) and tc is not None:
            self.update(tc)
        return changed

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
