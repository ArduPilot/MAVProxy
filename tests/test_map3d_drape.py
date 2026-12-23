'''
Terrain drapes and imagery that is still downloading.

A tile showing imagery keeps it until the imagery for its new drape has
downloaded, instead of showing placeholders meanwhile; and a finished download
re-drapes only the tiles that were waiting for it.
'''

import math
import os
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("vtk")
cv2 = pytest.importorskip("cv2")

import vtk  # noqa: E402

from MAVProxy.modules.mavproxy_map import mp_tile  # noqa: E402
from MAVProxy.modules.mavproxy_map3d import terrain  # noqa: E402

KEY_A = ((1, 2), 15, 'svc')
KEY_B = ((1, 3), 15, 'svc')
PARAMS = (149.0, -35.1, 149.1, -35.0, 15, 512)
TC = SimpleNamespace(focal=[0.0, 0.0, 0.0])


class FakeTiles:
    '''the bits of MPTile the terrain manager uses'''
    min_zoom = 1
    max_zoom = 19

    def __init__(self):
        self.revision = 0
        self.pending = set()
        self.on_disk = set()
        self.log = []

    def download_revision(self):
        return self.revision

    def still_pending(self, keys):
        return set(keys) & self.pending

    def downloaded(self, keys):
        return set(keys) & self.on_disk

    def tiles_pending(self):
        return len(self.pending)

    def arrived_since(self, revision):
        return (self.revision,
                set(key for (r, key) in self.log if r > revision))

    def arrive(self, *keys):
        self.pending -= set(keys)
        self.on_disk |= set(keys)
        self.revision += 1
        self.log.extend((self.revision, key) for key in keys)

    def fail(self, *keys):
        '''finished downloading, and nothing came'''
        self.pending -= set(keys)
        self.revision += 1


class FakeTile:
    def __init__(self, tex_key=None):
        # a tile given a key shows complete imagery for it
        self.tex_key = tex_key
        self.tex_zoom = None if tex_key is None else tex_key[0]
        self.tex_complete = tex_key is not None
        self.want_key = None
        self.tex_missing = set()
        self.tex_gaps = {}
        self.tex_uncovered = set()
        self.tex_loading = set()
        self.tex_retried = {}
        self.wait_key = None
        self.wait_missing = set()
        self.wait_fills = False
        self.wait_gaps = {}
        self.applied = []

    def clear_wait(self):
        self.wait_key = None
        self.wait_missing = set()
        self.wait_fills = False
        self.wait_gaps = {}

    retried = terrain.Tile.retried

    def apply_texture(self, img, vw, vs, ve, vn, tex_w, key):
        self.applied.append(key)
        self.tex_key = key
        self.tex_zoom = key[0]


@pytest.fixture
def manager():
    mt = FakeTiles()
    tm = terrain.TerrainManager(vtk.vtkRenderer(), mt, -35.0, 149.0)
    tm.updates = 0

    def update(tc):
        tm.updates += 1
    tm.update = update
    yield tm
    tm.shutdown()


def drape_arrives(tm, tilekey, tkey, missing=(), want_key=None, covered=(),
                  built=None, drawn=None, loading=None, mean=None):
    '''a texture job for tilekey, asked for as tkey, finishes. want_key is
    what the tile wants by then, if not tkey; covered, those missing drawn
    from a lower zoom, drawn, if not the next zoom down; built, the download
    revision it was built at, if not now; loading, those missing drawn with
    the loading icon, if not those pending now; mean, the mean zoom it
    draws, if not drawn where it covers any, else tkey's'''
    tm.tiles[tilekey].want_key = tkey if want_key is None else want_key
    if built is None:
        built = tm.mt.revision
    if drawn is None:
        drawn = tkey[0] - 1
    if loading is None:
        loading = (set(missing) & tm.mt.pending) - set(covered)
    if mean is None:
        mean = drawn if covered else tkey[0]
    tm.results.put(("texture", ("T", tilekey),
                    (None, set(missing), dict((k, drawn) for k in covered),
                     set(loading), mean, built,
                     (tilekey, tkey, (PARAMS[:4] + tkey), 0))))
    return tm.process(tc=TC)


def test_complete_drape_is_applied(manager):
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    assert drape_arrives(manager, (12, 1, 1), (15, 512))
    assert tile.applied == [(15, 512)]
    assert tile.tex_complete
    assert tile.tex_missing == set()


def test_first_drape_shows_placeholders_until_imagery_arrives(manager):
    manager.mt.pending = {KEY_A}
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    # nothing better to show: placeholders now, and wait for the imagery
    assert tile.applied == [(15, 512)]
    assert tile.tex_missing == {KEY_A}
    manager.updates = 0
    manager.mt.arrive(KEY_A)
    manager.process(tc=TC)
    # forgotten, so the next update asks for it again
    assert tile.tex_key is None
    assert manager.updates == 1


def test_imagery_on_show_is_kept_while_new_imagery_downloads(manager):
    manager.mt.pending = {KEY_A, KEY_B}
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(16, 1024))
    assert not drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A, KEY_B])
    assert tile.applied == []
    assert tile.tex_key == (16, 1024)
    assert tile.wait_key == (15, 512)
    # the camera may have moved on while it was built: look again
    assert manager.updates == 1
    # not asked for again while it waits
    manager.updates = 0
    manager.mt.arrive(KEY_A)
    manager.process(tc=TC)
    assert tile.wait_key == (15, 512)
    assert manager.updates == 0
    manager.mt.arrive(KEY_B)
    manager.process(tc=TC)
    assert tile.wait_key is None
    assert tile.tex_key == (16, 1024)
    assert manager.updates == 1


def test_drape_built_before_its_imagery_arrived_is_built_again(manager):
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(16, 1024))
    # KEY_A was missing when the image was made, and has arrived since
    built = manager.mt.revision
    manager.mt.arrive(KEY_A)
    manager.updates = 0
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], built=built)
    assert tile.applied == []
    assert tile.wait_key is None
    assert manager.updates == 1


def test_first_drape_built_before_its_imagery_arrived_is_shown_meanwhile(manager):
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    built = manager.mt.revision
    manager.mt.arrive(KEY_A)
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], built=built)
    assert tile.applied == [(15, 512)]
    # and asked for again
    assert tile.tex_key is None


def test_first_drape_whose_imagery_failed_is_shown(manager):
    '''imagery which fails to download before the drape is drawn leaves the
    placeholders: there is nothing better to wait for'''
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    assert tile.applied == [(15, 512)]
    assert tile.tex_key == (15, 512)
    assert not tile.tex_complete
    # kept, in case another tile's drape fetches it
    assert tile.tex_missing == {KEY_A}


def test_placeholders_stay_when_their_imagery_fails(manager):
    '''loading icons whose imagery fails are drawn again once, as a lower
    zoom or the unavailable icon; and then not, only to fail again'''
    manager.mt.pending = {KEY_A}
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    manager.updates = 0
    manager.mt.fail(KEY_A)
    manager.process(tc=TC)
    assert tile.tex_key is None
    assert manager.updates == 1
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    manager.updates = 0
    manager.mt.fail(KEY_B)
    manager.process(tc=TC)
    assert tile.tex_key == (15, 512)
    assert manager.updates == 0


def test_imagery_on_show_is_kept_when_new_imagery_fails(manager):
    manager.mt.pending = {KEY_A}
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(16, 1024))
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    manager.updates = 0
    manager.mt.fail(KEY_A)
    manager.process(tc=TC)
    assert tile.applied == []
    # and not asked for again until the camera wants something else, or
    # a while has passed
    assert tile.wait_key == (15, 512)
    assert manager.updates == 0


def test_imagery_on_show_is_kept_when_new_imagery_failed_already(manager):
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(16, 1024))
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    assert tile.applied == []
    assert tile.wait_key == (15, 512)
    # the camera may have moved on while it was built: what it wants now
    # is asked for
    assert manager.updates == 1


def test_failed_imagery_drawn_from_a_lower_zoom_is_shown(manager):
    '''zooming in, imagery which failed to download is drawn from the
    lower zoom on show, so the new drape is no worse there and better
    everywhere else'''
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(14, 256))
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], covered=[KEY_A])
    assert tile.applied == [(15, 512)]
    assert tile.tex_complete
    assert tile.tex_missing == {KEY_A}


def test_lower_zoom_cover_is_found_under_the_lock():
    '''mp_tile's in-memory cache is not thread-safe: which missing imagery
    is drawn from a lower zoom is found as the worker draws it, under the
    lock it builds the image under, not by the main thread'''
    import threading
    lock = threading.Lock()

    class Tiles:
        def area_to_image(self, *args, **kwargs):
            assert lock.locked()
            kwargs['missing'].update({KEY_A, KEY_B})
            kwargs['covered'][KEY_A] = 14
            return 'image'

        def still_pending(self, keys):
            return set(keys)

        def area_to_tile_list(self, *args, **kwargs):
            return [None]
    # those still downloading were drawn with a placeholder, whether the
    # loading icon or imagery of a lower zoom
    assert terrain.build_texture_image(Tiles(), lock, *PARAMS) == (
        'image', {KEY_A, KEY_B}, {KEY_A: 14}, {KEY_A, KEY_B}, 14.0)


def test_loading_icons_whose_imagery_failed_while_built():
    '''imagery which failed while the drape was built was drawn with the
    loading icon too'''
    import threading

    class Tiles:
        def area_to_image(self, *args, **kwargs):
            kwargs['missing'].update({KEY_A, KEY_B})
            return 'image'

        def still_pending(self, keys):
            return set()

        def finished_since(self, revision):
            assert revision == 7
            return (8, {KEY_B})

        def area_to_tile_list(self, *args, **kwargs):
            return [None]
    (_, _, _, loading, _) = terrain.build_texture_image(
        Tiles(), threading.Lock(), *PARAMS, built=7)
    assert loading == {KEY_B}


def test_mean_zoom():
    '''one imagery tile of 88 drawn from zoom 11, the rest at 15'''
    mean = terrain.mean_zoom(88, 15, {KEY_A}, {KEY_A: 11})
    assert mean == pytest.approx((87 * 15 + 11) / 88.0)
    assert terrain.mean_zoom(88, 15, set(range(88)), {}) is None


def test_mean_zoom_counts_the_tiles_drawn():
    '''the tiles a drape draws are counted as mp_tile lays them out'''
    import threading
    mt = mp_tile.MPTile(service="OpenStreetMap")
    (vw, vs, ve, vn) = (148.95, -35.42, 148.97, -35.40)
    img_zoom = 16
    tiles = mt.area_to_tile_list(
        vn, vw, 512, 512, terrain.R * math.cos(math.radians(vn)) *
        math.radians(ve - vw), zoom=img_zoom)

    class Tiles:
        def area_to_image(self, *args, **kwargs):
            kwargs['missing'].add(KEY_A)
            kwargs['covered'][KEY_A] = 11
            return 'image'

        def still_pending(self, keys):
            return set()

        def area_to_tile_list(self, *args, **kwargs):
            return mt.area_to_tile_list(*args, **kwargs)
    (_, _, _, _, mean) = terrain.build_texture_image(
        Tiles(), threading.Lock(), vw, vs, ve, vn, img_zoom, 512)
    count = len(mt.area_to_tile_list(
        vn, vw, 512, int(round(512 * (mp_tile.mercator_y(vn) -
                                      mp_tile.mercator_y(vs)) /
                               math.radians(ve - vw))),
        terrain.R * math.cos(math.radians(vn)) * math.radians(ve - vw),
        zoom=img_zoom))
    assert tiles
    assert mean == pytest.approx(((count - 1) * 16 + 11) / float(count))


@pytest.mark.parametrize('on_show', [None, (16, 1024)])
def test_failed_imagery_fetched_for_another_tile(manager, on_show):
    '''imagery which failed for one tile, and which another tile's drape
    then fetches, re-drapes the first'''
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=on_show)
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    manager.updates = 0
    manager.mt.pending = {KEY_B}
    manager.mt.fail(KEY_B)
    manager.process(tc=TC)
    assert manager.updates == 0
    manager.mt.pending = {KEY_A}
    manager.mt.arrive(KEY_A)
    manager.process(tc=TC)
    assert manager.updates == 1
    assert tile.tex_key == on_show if on_show else tile.tex_key is None
    assert tile.wait_key is None


def test_failed_wait_shows_the_drape_built(manager):
    '''a drape kept back for imagery still downloading, whose gaps a lower
    zoom fills, is built again if that imagery fails, from the imagery
    there is by then, and shown: no worse there, and better everywhere
    else'''
    manager.mt.pending = {KEY_A}
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(14, 256))
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], covered=[KEY_A])
    assert tile.applied == []
    manager.updates = 0
    manager.mt.fail(KEY_A)
    manager.process(tc=TC)
    assert tile.wait_key is None
    assert manager.updates == 1
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], covered=[KEY_A])
    assert tile.applied == [(15, 512)]
    assert tile.tex_complete


def test_failed_wait_with_no_imagery_keeps_what_is_shown(manager):
    manager.mt.pending = {KEY_A}
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(14, 256))
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    manager.mt.fail(KEY_A)
    manager.process(tc=TC)
    assert tile.applied == []
    assert tile.wait_key == (15, 512)


def test_failed_imagery_kept_while_other_imagery_downloads(manager):
    '''imagery which failed, beside some still downloading, is waited for
    too: fetched for another tile, it re-drapes this one'''
    manager.mt.pending = {KEY_B}
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(16, 1024))
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A, KEY_B])
    assert tile.wait_missing == {KEY_A, KEY_B}
    manager.mt.fail(KEY_B)
    manager.process(tc=TC)
    assert tile.wait_key == (15, 512)
    manager.updates = 0
    manager.mt.pending = {KEY_A}
    manager.mt.arrive(KEY_A)
    manager.process(tc=TC)
    assert tile.wait_key is None
    assert manager.updates == 1


def test_lower_zoom_arriving_for_a_gap(manager):
    '''a drape showing placeholders where imagery failed is built again
    when imagery of a lower zoom arrives for there, fetched for another
    tile'''
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    assert tile.tex_uncovered == {KEY_A}
    manager.updates = 0
    elsewhere = ((7, 7), 14, 'svc')
    manager.mt.arrive(elsewhere)
    manager.process(tc=TC)
    assert tile.tex_key == (15, 512)
    assert manager.updates == 0
    manager.mt.arrive(((0, 1), 14, 'svc'))
    manager.process(tc=TC)
    assert tile.tex_key is None
    assert manager.updates == 1


def test_complete_once_its_last_gap_fails_under_a_lower_zoom(manager):
    '''a first drape whose gap is drawn from a lower zoom, and whose
    imagery then fails, shows all it can: it is kept while the next
    downloads'''
    manager.mt.pending = {KEY_A}
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], covered=[KEY_A])
    assert not tile.tex_complete
    manager.mt.fail(KEY_A)
    manager.process(tc=TC)
    assert tile.tex_complete


def test_downloads_not_looked_at_while_the_camera_moves(manager):
    manager.mt.pending = {KEY_A}
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    manager.mt.arrive(KEY_A)
    manager.process(tc=TC, budget=10.0)
    assert tile.tex_key == (15, 512)
    manager.process(tc=TC)
    assert tile.tex_key is None


def test_stale_drape_asks_again(manager):
    '''a drape asked for before its tile was paged out and back in is
    dropped, and what the tile there now wants asked for: it asked for
    nothing while this one was built'''
    manager.tiles[(12, 1, 1)] = FakeTile()
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    manager.updates = 0
    manager.results.put(("texture", ("T", (12, 1, 1)),
                         (None, set(), {}, set(), 15, 0,
                          ((12, 1, 1), (15, 512), PARAMS, 0))))
    manager.process(tc=TC)
    assert tile.applied == []
    assert manager.updates == 1


def test_download_redrapes_only_the_tiles_waiting_for_it(manager):
    manager.mt.pending = {KEY_A}
    waiting = manager.tiles[(12, 1, 1)] = FakeTile()
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    other = manager.tiles[(12, 1, 2)] = FakeTile()
    drape_arrives(manager, (12, 1, 2), (15, 512))
    manager.mt.pending.add(KEY_B)
    manager.mt.arrive(KEY_A)
    manager.process(tc=TC)
    assert waiting.tex_key is None
    assert other.tex_key == (15, 512)


def test_a_waiting_drape_is_not_asked_for_again(manager):
    tile = terrain.Tile.__new__(terrain.Tile)
    tile.bbox = (149.0, -35.1, 149.1, -35.0)
    tile.center = (0.0, 0.0, 0.0)
    tile.tex_key = None
    tile.wait_key = None
    (key, _params) = tile.texture_request((0.0, 0.0, 5000.0), 800, FakeTiles())
    tile.wait_key = key
    assert tile.texture_request((0.0, 0.0, 5000.0), 800, FakeTiles()) is None


def test_a_drape_whose_imagery_failed_is_asked_for_on_coming_back():
    '''the camera moving off a drape whose imagery failed, here back to
    the one on show, and then back to it, asks for it again'''
    tile = terrain.Tile.__new__(terrain.Tile)
    tile.bbox = (149.0, -35.1, 149.1, -35.0)
    tile.center = (0.0, 0.0, 0.0)
    (tile.tex_key, tile.wait_key) = (None, None)
    (far, near) = ((0.0, 0.0, 20000.0), (0.0, 0.0, 5000.0))
    (shown, _) = tile.texture_request(far, 800, FakeTiles())
    tile.tex_key = shown
    (failed, _) = tile.texture_request(near, 800, FakeTiles())
    assert failed != shown
    (tile.wait_key, tile.wait_missing) = (failed, {KEY_A})
    assert tile.texture_request(near, 800, FakeTiles()) is None
    assert tile.texture_request(far, 800, FakeTiles()) is None
    assert tile.wait_key is None
    assert tile.texture_request(near, 800, FakeTiles())[0] == failed


def test_coarser_drape_is_not_shown_for_imagery_that_failed(manager):
    '''zooming out, imagery which failed is drawn from a still lower zoom:
    the finer imagery on show is kept'''
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(16, 1024))
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], covered=[KEY_A])
    assert tile.applied == []
    assert tile.wait_key == (15, 512)


def test_coarser_drape_is_not_kept_for_imagery_that_fails(manager):
    manager.mt.pending = {KEY_A}
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(16, 1024))
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], covered=[KEY_A])
    assert not tile.wait_fills
    manager.mt.fail(KEY_A)
    manager.process(tc=TC)
    assert tile.applied == []


def test_lower_zoom_arriving_while_the_drape_is_built(manager):
    '''imagery of a lower zoom for a gap, arriving after the drape was
    begun but before it is shown, has it built again'''
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    built = manager.mt.revision
    manager.mt.arrive(((0, 1), 14, 'svc'))
    manager.updates = 0
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], built=built)
    assert tile.applied == [(15, 512)]
    assert tile.tex_key is None
    assert manager.updates == 1


def test_gaps_kept_until_the_drape_built_again_is_shown(manager):
    '''a drape built again for a lower zoom which arrived is not complete
    before it is shown, though its own imagery fails meanwhile'''
    manager.mt.pending = {KEY_A}
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    manager.mt.arrive(((0, 1), 14, 'svc'))
    manager.process(tc=TC)
    assert tile.tex_key is None
    manager.mt.fail(KEY_A)
    manager.process(tc=TC)
    assert not tile.tex_complete
    assert tile.tex_uncovered == {KEY_A}


def test_a_drape_held_for_failed_imagery_is_tried_again(manager):
    '''a drape held for imagery which failed is built again while the
    camera is still, so the imagery is asked for again; for the same
    imagery, only every RETRY_DELAY'''
    manager.mt.pending = {KEY_A}
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(14, 256))
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    manager.mt.fail(KEY_A)
    manager.process(tc=TC)
    assert tile.wait_key == (15, 512)
    manager.updates = 0
    manager.retry_at = 0.0
    manager.process(tc=TC)
    assert tile.wait_key is None
    assert manager.updates == 1
    # it fails again: held again, and left a while
    manager.mt.pending = {KEY_A}
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    manager.mt.fail(KEY_A)
    manager.process(tc=TC)
    assert tile.wait_key == (15, 512)
    manager.updates = 0
    manager.retry_at = 0.0
    manager.process(tc=TC)
    assert tile.wait_key == (15, 512)
    assert manager.updates == 0
    assert tile.applied == []


def test_lower_zoom_arrived():
    gap = ((5, 6), 15, 'svc')
    none = {gap: -1}
    assert terrain.lower_zoom_arrived({((1, 1), 13, 'svc')}, none)
    # no further down than mp_tile draws a tile from: eight levels
    assert terrain.lower_zoom_arrived({((0, 0), 7, 'svc')}, none)
    assert not terrain.lower_zoom_arrived({((0, 0), 6, 'svc')}, none)
    assert not terrain.lower_zoom_arrived({((1, 1), 13, 'other')}, none)
    assert not terrain.lower_zoom_arrived({((2, 1), 13, 'svc')}, none)
    assert not terrain.lower_zoom_arrived({gap}, none)
    # only imagery better than that drawn there
    assert terrain.lower_zoom_arrived({((1, 1), 13, 'svc')}, {gap: 12})
    assert not terrain.lower_zoom_arrived({((1, 1), 13, 'svc')}, {gap: 13})
    assert not terrain.lower_zoom_arrived({((0, 0), 11, 'svc')}, {gap: 13})


def test_better_imagery_for_a_gap_drawn_from_a_lower_zoom(manager):
    '''a gap drawn from a coarse zoom is drawn again when imagery of a
    less coarse one arrives for it, not a coarser one'''
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], covered=[KEY_A],
                  drawn=11)
    assert tile.tex_complete
    manager.updates = 0
    manager.mt.arrive(((0, 0), 10, 'svc'))
    manager.process(tc=TC)
    assert tile.tex_key == (15, 512)
    assert manager.updates == 0
    manager.mt.arrive(((0, 1), 14, 'svc'))
    manager.process(tc=TC)
    assert tile.tex_key is None
    assert manager.updates == 1


def test_the_zoom_drawn_decides(manager):
    '''a drape drawn from a coarse zoom where its own imagery failed gives
    way to one asked for at a lower zoom but drawn finer'''
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    drape_arrives(manager, (12, 1, 1), (17, 1024), [KEY_A], covered=[KEY_A],
                  drawn=14)
    assert tile.tex_complete
    drape_arrives(manager, (12, 1, 1), (16, 1024), [KEY_B], covered=[KEY_B],
                  drawn=15)
    assert tile.applied == [(17, 1024), (16, 1024)]
    # and not to one drawn coarser
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], covered=[KEY_A],
                  drawn=11)
    assert tile.applied == [(17, 1024), (16, 1024)]


def test_loading_icons_whose_imagery_failed_before_the_drape_is_shown(manager):
    '''imagery drawn as the loading icon which fails before the drape is
    shown is drawn again once'''
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], loading=[KEY_A])
    assert tile.tex_key == (15, 512)
    manager.updates = 0
    manager.mt.fail(KEY_B)
    manager.process(tc=TC)
    assert tile.tex_key is None
    assert manager.updates == 1


def test_loading_icons_are_drawn_again_once(manager):
    '''imagery which fails without being marked unavailable, and is
    fetched again, is not drawn again for as long as it fails'''
    manager.mt.pending = {KEY_A}
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    manager.mt.fail(KEY_A)
    manager.process(tc=TC)
    assert tile.tex_key is None
    manager.mt.pending = {KEY_A}
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    manager.updates = 0
    manager.mt.fail(KEY_A)
    manager.process(tc=TC)
    assert tile.tex_key == (15, 512)
    assert manager.updates == 0
    # until it has been left a while: the server may be back
    for key in tile.tex_retried:
        tile.tex_retried[key] -= terrain.RETRY_DELAY
    manager.retry_at = 0.0
    manager.process(tc=TC)
    assert tile.tex_key is None
    assert manager.updates == 1


def test_a_drape_held_for_imagery_fetched_again(manager):
    '''a drape held for imagery which then fails, and is built again,
    is not held again for that imagery fetched again: it is shown'''
    manager.mt.pending = {KEY_A}
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(14, 256))
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], covered=[KEY_A])
    manager.mt.fail(KEY_A)
    manager.process(tc=TC)
    assert tile.wait_key is None
    # built again, it fetches the imagery again
    manager.mt.pending = {KEY_A}
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], covered=[KEY_A])
    assert tile.applied == [(15, 512)]


def test_better_imagery_for_a_gap_of_a_waiting_drape(manager):
    '''a drape held for imagery downloading, and too coarse to show
    should it fail, is built again when better imagery of a lower zoom
    arrives for its gap'''
    manager.mt.pending = {KEY_A}
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(16, 1024))
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A])
    assert tile.wait_key == (15, 512)
    manager.updates = 0
    manager.mt.arrive(((0, 1), 14, 'svc'))
    manager.process(tc=TC)
    assert tile.wait_key is None
    assert manager.updates == 1


def test_one_coarse_tile_does_not_throw_away_a_sharp_drape(manager):
    '''a drape at 16 with one tile of 88 drawn from 11, then a 15 whose
    imagery failed, all drawn from 11: the sharper drape on show is kept,
    though the coarsest zoom of each is the same'''
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    drape_arrives(manager, (12, 1, 1), (16, 1024), [KEY_B], covered=[KEY_B],
                  drawn=11, mean=(87 * 16 + 11) / 88.0)
    assert tile.tex_complete
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], covered=[KEY_A],
                  drawn=11)
    assert tile.applied == [(16, 1024)]


def test_a_drape_result_does_not_look_at_the_disk(manager, monkeypatch):
    '''what arrived while a drape was built comes from the download log,
    as results are taken while the camera moves'''
    def downloaded(keys):
        raise AssertionError("looked at the disk")
    monkeypatch.setattr(manager.mt, 'downloaded', downloaded)
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    built = manager.mt.revision
    manager.mt.arrive(KEY_A)
    manager.mt.on_disk = {KEY_A}
    manager.results.put(("texture", ("T", (12, 1, 1)),
                         (None, {KEY_A, KEY_B}, {}, set(), 15, built,
                          ((12, 1, 1), (15, 512), PARAMS, 0))))
    tile.want_key = (15, 512)
    manager.process(tc=TC, budget=10.0)
    # KEY_A arrived while it was built: shown meanwhile, and built again
    assert tile.applied == [(15, 512)]
    assert tile.tex_key is None


def test_imagery_lost_under_a_lower_zoom_is_asked_for_again(manager):
    '''imagery which failed, say with the connection down, drawn from a
    lower zoom meanwhile, is asked for again in a while'''
    manager.mt.pending = {KEY_A}
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], covered=[KEY_A],
                  loading=[KEY_A])
    manager.mt.fail(KEY_A)
    manager.process(tc=TC)
    assert tile.tex_complete
    assert tile.tex_key is None


def test_better_imagery_while_a_drape_to_be_held_is_built(manager):
    '''a drape which would be held, but better imagery of a lower zoom
    arrived for its gap while it was built: built again rather than
    held'''
    manager.mt.pending = {KEY_A}
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(16, 1024))
    built = manager.mt.revision
    manager.mt.arrive(((0, 1), 14, 'svc'))
    manager.updates = 0
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], built=built)
    assert tile.wait_key is None
    assert tile.applied == []
    assert manager.updates == 1


def test_better_imagery_for_the_drape_on_show_while_another_is_held(manager):
    '''imagery for a gap in the drape on show, arriving while another
    drape is held, has the tile asked for again'''
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], covered=[KEY_A],
                  drawn=11)
    # a gap of its own, under other imagery of a lower zoom
    elsewhere = ((9, 9), 16, 'svc')
    manager.mt.pending = {elsewhere}
    drape_arrives(manager, (12, 1, 1), (16, 1024), [elsewhere])
    assert tile.wait_key == (16, 1024)
    manager.mt.arrive(((0, 1), 14, 'svc'))
    manager.process(tc=TC)
    assert tile.wait_key is None
    assert tile.tex_key is None


def test_complete_while_lost_imagery_is_asked_for_again(manager):
    '''a complete drape built again to ask for imagery lost under a lower
    zoom stays complete meanwhile: zooming out then keeps it'''
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(15, 512))
    tile.tex_zoom = 14.5
    tile.tex_retried[KEY_A] = terrain.time.monotonic()
    manager.mt.pending = {KEY_A}
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A], covered=[KEY_A],
                  drawn=14, mean=14.5)
    assert tile.applied == [(15, 512)]
    assert tile.tex_complete


def test_imagery_arriving_bit_by_bit_is_waited_for(manager):
    '''a drape for a complete tile, some of whose imagery arrived while
    it was built and some is still to come, is held until the rest is in,
    not built again as each arrives'''
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(16, 1024))
    manager.mt.pending = {KEY_A, KEY_B}
    built = manager.mt.revision
    manager.mt.arrive(KEY_A)
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A, KEY_B],
                  built=built)
    assert tile.wait_key == (15, 512)
    manager.updates = 0
    manager.mt.arrive(KEY_B)
    manager.process(tc=TC)
    assert tile.wait_key is None
    assert manager.updates == 1


def test_a_tile_failing_after_the_rest_arrived_is_not_held_for_again(manager):
    '''of the imagery a drape was held for, some arrived and the rest
    failed: built again, the drape is shown, drawing that from a lower zoom,
    rather than held again for another try at it'''
    # zooming in
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(14, 256))
    manager.mt.pending = {KEY_A, KEY_B}
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A, KEY_B],
                  covered=[KEY_A, KEY_B])
    assert tile.wait_key == (15, 512)
    manager.mt.arrive(KEY_A)
    manager.mt.fail(KEY_B)
    manager.process(tc=TC)
    assert tile.wait_key is None
    # built again, it asks for what failed again
    manager.mt.pending = {KEY_B}
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_B], covered=[KEY_B])
    assert tile.applied == [(15, 512)]


def test_a_tile_failing_while_the_drape_is_built_is_not_held_for(manager):
    '''the rest of a drape's imagery arrived, and one tile failed, while
    it was built: built again, the drape is not held for another try at
    that tile'''
    # zooming in
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(14, 256))
    manager.mt.pending = {KEY_A, KEY_B}
    built = manager.mt.revision
    manager.mt.arrive(KEY_A)
    manager.mt.fail(KEY_B)
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A, KEY_B],
                  covered=[KEY_A, KEY_B], built=built)
    assert tile.wait_key is None
    # built again, it asks for what failed again
    manager.mt.pending = {KEY_B}
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_B], covered=[KEY_B])
    assert tile.applied == [(15, 512)]


def test_a_first_drape_has_what_failed_while_it_was_built_retried(manager):
    '''on a first view, a tile with nothing complete to show has imagery
    which failed while its drape was built asked for again at once, not
    after RETRY_DELAY'''
    tile = manager.tiles[(12, 1, 1)] = FakeTile()
    manager.mt.pending = {KEY_A, KEY_B}
    built = manager.mt.revision
    manager.mt.arrive(KEY_A)
    manager.mt.fail(KEY_B)
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A, KEY_B],
                  built=built)
    assert tile.applied == [(15, 512)]
    assert KEY_B not in tile.tex_retried


def test_imagery_arriving_while_lost_imagery_is_asked_for_again(manager):
    '''imagery arriving while a drape asking again for lost imagery was
    built does not have it built again on every poll: it is shown, and built
    again once the rest is in'''
    tile = manager.tiles[(12, 1, 1)] = FakeTile(tex_key=(15, 512))
    tile.tex_zoom = 14.5
    tile.tex_retried[KEY_A] = terrain.time.monotonic()
    manager.mt.pending = {KEY_A, KEY_B}
    built = manager.mt.revision
    manager.mt.arrive(KEY_B)
    drape_arrives(manager, (12, 1, 1), (15, 512), [KEY_A, KEY_B],
                  covered=[KEY_A, KEY_B], built=built, drawn=14, mean=14.5)
    assert tile.applied == [(15, 512)]


class TestMissing:
    '''mp_tile says which tiles it drew with a placeholder'''

    @pytest.fixture
    def mt(self, tmp_path, monkeypatch):
        mt = mp_tile.MPTile(cache_path=str(tmp_path), service="OpenStreetMap")
        monkeypatch.setattr(mt, "start_download_thread", lambda: None)
        return mt

    def test_uncached_tile_is_missing(self, mt):
        tile = mt.coord_to_tile(-35.0, 149.0, 15)
        missing = set()
        mt.load_tile(tile, download_queue=[], missing=missing)
        assert missing == {tile.key()}

    def test_cached_tile_is_not_missing(self, mt):
        tile = mt.coord_to_tile(-35.0, 149.0, 15)
        path = mt.tile_to_path(tile)
        os.makedirs(os.path.dirname(path))
        with open(path, 'wb') as f:
            f.write(cv2.imencode('.png', np.zeros((256, 256, 3), np.uint8))[1].tobytes())
        missing = set()
        mt.load_tile(tile, download_queue=[], missing=missing)
        assert missing == set()

    def test_downloaded_by_the_key_s_service(self, mt):
        tile = mt.coord_to_tile(-35.0, 149.0, 15)
        key = (tile.tile, tile.zoom, 'Other')
        path = os.path.join(mt.cache_path, 'Other', tile.path())
        os.makedirs(os.path.dirname(path))
        with open(path, 'wb') as f:
            f.write(b'imagery')
        assert mt.downloaded({key}) == {key}
        assert mt.downloaded({tile.key()}) == set()

    def test_downloaded(self, mt):
        tile = mt.coord_to_tile(-35.0, 149.0, 15)
        assert mt.downloaded({tile.key()}) == set()
        path = mt.tile_to_path(tile)
        os.makedirs(os.path.dirname(path))
        with open(path, 'wb') as f:
            f.write(b'imagery')
        assert mt.downloaded({tile.key()}) == {tile.key()}

    def test_unreadable_cached_tile(self, mt):
        '''is fetched again, and until it is not taken for imagery'''
        tile = mt.coord_to_tile(-35.0, 149.0, 15)
        path = mt.tile_to_path(tile)
        os.makedirs(os.path.dirname(path))
        with open(path, 'wb') as f:
            f.write(b'not imagery')
        missing = set()
        mt.load_tile(tile, download_queue=[], missing=missing)
        assert missing == {tile.key()}
        assert mt.downloaded(missing) == set()

    def test_covered(self, mt):
        '''a tile drawn from a lower zoom while it downloads is covered'''
        tile = mt.coord_to_tile(-35.0, 149.0, 15)
        (missing, covered) = (set(), {})
        mt.load_tile(tile, download_queue=[], missing=missing, covered=covered)
        assert (missing, covered) == ({tile.key()}, {})
        coarse = mt.coord_to_tile(-35.0, 149.0, 13)
        path = mt.tile_to_path(coarse)
        os.makedirs(os.path.dirname(path))
        with open(path, 'wb') as f:
            f.write(cv2.imencode('.png', np.zeros((256, 256, 3), np.uint8))[1].tobytes())
        mt.load_tile(tile, download_queue=[], missing=missing, covered=covered)
        assert (missing, covered) == ({tile.key()}, {tile.key(): 13})

    def test_arrived_since(self, mt):
        (revision, arrived) = mt.arrived_since(0)
        assert (revision, arrived) == (0, set())
        mt._release_download(KEY_A, arrived=True)
        mt._release_download(KEY_B)
        assert mt.arrived_since(0) == (2, {KEY_A})
        assert mt.arrived_since(1) == (2, set())
        assert mt.finished_since(0) == (2, {KEY_A, KEY_B})
        for _ in range(mt._finished.maxlen):
            mt._release_download(KEY_B, arrived=True)
        assert mt.arrived_since(0)[1] is None

    def test_blank_tile_is_not_fetched_again(self, mt, monkeypatch):
        '''a blank tile is cached as unavailable, debug or not'''
        blank = b'blank tile'
        monkeypatch.setattr(mp_tile, 'BLANK_TILES',
                            {mp_tile.hashlib.md5(blank).hexdigest()})

        class Response:
            def info(self):
                return {'content-type': 'image/png'}

            def read(self):
                return blank
        monkeypatch.setattr(mp_tile, 'url_open', lambda req: Response())
        monkeypatch.setattr(mt, 'tile_delay', 0)
        mt.debug = False
        tile = mt.coord_to_tile(-35.0, 149.0, 15)
        mt.download_tile(tile)
        (missing, queue) = (set(), [])
        mt.load_tile(tile, download_queue=queue, missing=missing)
        assert queue == []
        assert mt.still_pending(missing) == set()

    def test_not_modified_tile_has_arrived(self, mt, monkeypatch):
        '''a 304 for a tile in the cache, as one another MAVProxy sharing
        it has just fetched, counts as arrived'''
        import urllib.error
        tile = mt.coord_to_tile(-35.0, 149.0, 15)
        path = mt.tile_to_path(tile)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'wb') as f:
            f.write(b'imagery')

        def url_open(req):
            raise urllib.error.HTTPError(req.full_url, 304, 'Not Modified',
                                         {}, None)
        monkeypatch.setattr(mp_tile, 'url_open', url_open)
        monkeypatch.setattr(mt, 'tile_delay', 0)
        mt.debug = False
        assert mt.download_tile(tile)

    def test_unreadable_tile_kept_with_downloads_off(self, mt):
        '''a cached tile that cannot be read is left alone with downloads
        off, as nothing would take its place; with them on, it is removed
        and fetched again'''
        tile = mt.coord_to_tile(-35.0, 149.0, 15)
        path = mt.tile_to_path(tile)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'wb') as f:
            f.write(b'not an image')
        mt.download = False
        mt.load_tile(tile, download_queue=[], missing=set())
        assert os.path.exists(path)
        mt.download = True
        mt._tile_cache.clear()
        mt.load_tile(tile, download_queue=[], missing=set())
        assert not os.path.exists(path)

    def test_undecodable_tile_has_not_arrived(self, mt, monkeypatch):
        '''a reply that says it is an image but is not one is neither
        cached nor taken to have arrived, nor marked unavailable'''
        class Response:
            def info(self):
                return {'content-type': 'image/png'}

            def read(self):
                return b'<html>busy</html>'
        monkeypatch.setattr(mp_tile, 'url_open', lambda req: Response())
        monkeypatch.setattr(mt, 'tile_delay', 0)
        mt.debug = False
        tile = mt.coord_to_tile(-35.0, 149.0, 15)
        assert not mt.download_tile(tile)
        assert mt.downloaded({tile.key()}) == set()
        queue = []
        mt.load_tile(tile, download_queue=queue, missing=set())
        assert [key for (key, _, _) in queue] == [tile.key()]

    def test_failed_tile_is_missing(self, mt):
        '''a tile which failed to download is missing, without being
        fetched again; covered where a lower zoom draws it'''
        tile = mt.coord_to_tile(-35.0, 149.0, 15)
        mt._tile_cache[tile.key()] = mt._unavailable
        (missing, covered, queue) = (set(), {}, [])
        img = mt.load_tile(tile, download_queue=queue, missing=missing,
                           covered=covered)
        assert img is mt._unavailable
        assert (missing, covered, queue) == ({tile.key()}, {}, [])
        coarse = mt.coord_to_tile(-35.0, 149.0, 13)
        path = mt.tile_to_path(coarse)
        os.makedirs(os.path.dirname(path))
        with open(path, 'wb') as f:
            f.write(cv2.imencode('.png', np.zeros((256, 256, 3), np.uint8))[1].tobytes())
        mt.load_tile(tile, download_queue=queue, missing=missing,
                     covered=covered)
        assert (missing, covered, queue) == ({tile.key()}, {tile.key(): 13}, [])

    def test_lower_zoom_fetched_since_it_failed(self, mt):
        '''a lower zoom tile which failed, but has been fetched since by
        another instance sharing the cache, is drawn from'''
        tile = mt.coord_to_tile(-35.0, 149.0, 15)
        coarse = mt.coord_to_tile(-35.0, 149.0, 13)
        mt._tile_cache[coarse.key()] = mt._unavailable
        path = mt.tile_to_path(coarse)
        os.makedirs(os.path.dirname(path))
        with open(path, 'wb') as f:
            f.write(cv2.imencode('.png', np.zeros((256, 256, 3), np.uint8))[1].tobytes())
        covered = {}
        mt.load_tile(tile, download_queue=[], missing=set(), covered=covered)
        assert covered == {tile.key(): 13}

    def test_parent_by_tile_number(self, mt):
        '''a lower zoom tile is found by the tile numbers, not through a
        latitude, which rounding can put a row out'''
        tile = None
        for y in range(19000, 21000):
            child = mp_tile.TileInfo((30000, y), 16, mt.service)
            (lat, lon) = child.coord()
            if mt.coord_to_tile(lat, lon, 14).tile != (30000 >> 2, y >> 2):
                tile = child
                break
        assert tile is not None
        parent = mp_tile.TileInfo((30000 >> 2, tile.y >> 2), 14, mt.service)
        img = np.zeros((256, 256, 3), np.uint8)
        # each 64 pixel block coloured by its row
        for row in range(4):
            img[row * 64:(row + 1) * 64] = 40 * (row + 1)
        path = mt.tile_to_path(parent)
        os.makedirs(os.path.dirname(path))
        with open(path, 'wb') as f:
            f.write(cv2.imencode('.png', img)[1].tobytes())
        covered = {}
        scaled = mt.load_tile_lowres(tile, covered)
        assert covered == {tile.key(): 14}
        assert scaled[128, 128, 0] == 40 * ((tile.y & 3) + 1)

    def test_missing_with_downloads_off(self, mt):
        mt.download = False
        tile = mt.coord_to_tile(-35.0, 149.0, 15)
        (missing, covered) = (set(), {})
        mt.load_tile(tile, missing=missing, covered=covered)
        assert (missing, covered) == ({tile.key()}, {})

    def test_failed_tile_fetched_since(self, mt):
        '''by another instance sharing the cache: it is read'''
        tile = mt.coord_to_tile(-35.0, 149.0, 15)
        mt._tile_cache[tile.key()] = mt._unavailable
        path = mt.tile_to_path(tile)
        os.makedirs(os.path.dirname(path))
        with open(path, 'wb') as f:
            f.write(cv2.imencode('.png', np.full((256, 256, 3), 7, np.uint8))[1].tobytes())
        missing = set()
        img = mt.load_tile(tile, download_queue=[], missing=missing)
        assert missing == set()
        assert img[0, 0, 0] == 7

    def test_area_image_reports_its_missing_tiles(self, mt):
        missing = set()
        mt.area_to_image(-35.0, 149.0, 300, 300, 2000, zoom=15, missing=missing)
        assert missing
        assert mt.still_pending(missing) == missing
        assert mt.still_pending(set()) == set()
