'''the 3D map's flight volumes: polygons loaded with "kml load" which say
how high they go, drawn up to there'''

import os
import zipfile

import pytest

HOME = (-35.40, 148.95, 700.0)

KML = '''<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2">
<Document><name>Operating Area</name>
 <Folder><name>Altitude Steps</name>
  <Placemark><name>Altitude Limit - 3900 ft AMSL</name>
   <Polygon><outerBoundaryIs><LinearRing><coordinates>
    148.94,-35.41,0 148.96,-35.41,0 148.96,-35.39,0 148.94,-35.39,0 148.94,-35.41,0
   </coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark>
  <Placemark><name>Altitude Limit - 4900 ft AMSL</name>
   <Polygon><outerBoundaryIs><LinearRing><coordinates>
    148.96,-35.41,0 148.98,-35.41,0 148.98,-35.39,0 148.96,-35.41,0
   </coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark>
  <Placemark><name>400ft AGL Altitude Limited Area</name>
   <Polygon><outerBoundaryIs><LinearRing><coordinates>
    148.945,-35.405 148.955,-35.405 148.955,-35.395 148.945,-35.395
   </coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark>
  <Placemark><name>400ft AGL a</name>
   <Point><coordinates>148.95,-35.40,0</coordinates></Point></Placemark>
 </Folder>
 <Folder><name>NFZs</name>
  <Placemark><name>Bull&amp;apos;s Head NFZ</name>
   <Polygon><extrude>1</extrude><altitudeMode>absolute</altitudeMode>
   <outerBoundaryIs><LinearRing><coordinates>
    148.95,-35.40,1798.32 148.951,-35.40,1798.32 148.951,-35.401,1798.32 148.95,-35.40,1798.32
   </coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark>
  <Placemark><name>Hut NFZ_grb_0</name>
   <Polygon><outerBoundaryIs><LinearRing><coordinates>
    148.95,-35.40,0 148.952,-35.40,0 148.952,-35.402,0 148.95,-35.40,0
   </coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark>
 </Folder>
 <Placemark><name>Flight Geography</name>
  <Polygon><outerBoundaryIs><LinearRing><coordinates>
   148.93,-35.42,0 148.99,-35.42,0 148.99,-35.38,0 148.93,-35.42,0
  </coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark>
 <Placemark><name>Mast</name>
  <Polygon><altitudeMode>relativeToGround</altitudeMode>
  <outerBoundaryIs><LinearRing><coordinates>
   148.95,-35.40,60 148.951,-35.40,60 148.951,-35.401,60
  </coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark>
 <Placemark><name>Route</name>
  <LineString><coordinates>148.94,-35.41 148.98,-35.39</coordinates></LineString>
 </Placemark>
</Document>
</kml>
'''


# polygons which bound no volume whatever they say, and one which does in a
# document whose own name would otherwise make everything in it a no-fly zone
ODD_KML = '''<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2">
<Document><name>Site NFZs and Altitude Limits</name>
 <Placemark><name>Corridor 400ft AGL</name>
  <MultiGeometry>
   <LineString><coordinates>148.94,-35.41 148.98,-35.39</coordinates></LineString>
   <Polygon><outerBoundaryIs><LinearRing><coordinates>
    148.94,-35.41 148.96,-35.41 148.96,-35.39 148.94,-35.41
   </coordinates></LinearRing></outerBoundaryIs></Polygon>
  </MultiGeometry></Placemark>
 <Placemark><name>Ring 3900 ft AMSL</name>
  <Polygon><outerBoundaryIs><LinearRing><coordinates>
   148.94,-35.41 148.98,-35.41 148.98,-35.37 148.94,-35.37 148.94,-35.41
  </coordinates></LinearRing></outerBoundaryIs>
  <innerBoundaryIs><LinearRing><coordinates>
   148.95,-35.40 148.97,-35.40 148.97,-35.38 148.95,-35.38 148.95,-35.40
  </coordinates></LinearRing></innerBoundaryIs></Polygon></Placemark>
 <Placemark><name>Step 4900 ft AMSL</name>
  <Polygon><outerBoundaryIs><LinearRing><coordinates>
   148.96,-35.41 148.98,-35.41 148.98,-35.39 148.96,-35.41
  </coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark>
</Document>
</kml>
'''


@pytest.fixture
def kml_file(tmp_path):
    path = tmp_path / 'area.kml'
    path.write_text(KML)
    return str(path)


def polygons(path):
    '''the polygons lib/kmlread reads from a file, by name'''
    pytest.importorskip("lxml")
    from MAVProxy.modules.lib import kmlread
    kml = kmlread.KMLRead(path)
    kml.parse()
    found = {}
    for node in kml.placemark_nodes():
        obj = kml.readObject(node)
        if isinstance(obj, kmlread.Polygon):
            found[obj.name] = obj
    return found


class TestReading(object):
    '''lib/kmlread reading how high a polygon goes'''
    def test_ceilings_from_names_and_geometry(self, kml_file):
        found = polygons(kml_file)
        (value, reference) = found['Altitude Limit - 3900 ft AMSL'].ceiling
        assert reference == 'amsl'
        assert value == pytest.approx(3900 * 0.3048)
        (value, reference) = found['400ft AGL Altitude Limited Area'].ceiling
        assert (reference, round(value, 2)) == ('agl', 121.92)
        # extruded, as Google Earth writes one
        assert found["Bull&apos;s Head NFZ"].ceiling == (1798.32, 'amsl')
        assert found['Mast'].ceiling == (60.0, 'agl')

    def test_no_ceiling(self, kml_file):
        found = polygons(kml_file)
        assert found['Flight Geography'].ceiling is None
        assert found['Hut NFZ_grb_0'].ceiling is None
        # a line, which bounds nothing
        assert found['Route'].ceiling is None

    def test_folders(self, kml_file):
        found = polygons(kml_file)
        # the document's own name names the file, not the placemark
        assert found['Hut NFZ_grb_0'].folders == ['NFZs']
        assert found['Flight Geography'].folders == []

    def test_only_a_polygon_without_holes_bounds_a_volume(self, tmp_path):
        path = tmp_path / 'odd.kml'
        path.write_text(ODD_KML)
        found = polygons(str(path))
        # the points come from the line: the polygon after it says nothing
        # about them
        assert found['Corridor 400ft AGL'].vertexes[0] == (-35.41, 148.94)
        assert found['Corridor 400ft AGL'].ceiling is None
        # only its outer boundary is kept, so a volume would fill the hole
        assert found['Ring 3900 ft AMSL'].ceiling is None
        assert found['Step 4900 ft AMSL'].ceiling[1] == 'amsl'

    def test_document_name_does_not_make_a_no_fly_zone(self, tmp_path):
        from MAVProxy.modules.mavproxy_map3d import volumes
        path = tmp_path / 'odd.kml'
        path.write_text(ODD_KML)
        step = polygons(str(path))['Step 4900 ft AMSL']
        [made] = volumes.make_volumes([
            (step.name, step.folders, step.vertexes, step.ceiling)])
        assert made.colour != volumes.NFZ_COLOUR

    def test_kmz(self, tmp_path):
        path = tmp_path / 'area.kmz'
        with zipfile.ZipFile(path, 'w') as kmz:
            kmz.writestr('doc.kml', KML)
        found = polygons(str(path))
        assert found['Mast'].ceiling == (60.0, 'agl')

    @pytest.mark.parametrize('name,ceiling', [
        ('Altitude Limit - 5900 ft AMSL', (5900 * 0.3048, 'amsl')),
        ('River crossing area - 2200 ft AMSL', (2200 * 0.3048, 'amsl')),
        ('120m AGL box', (120.0, 'agl')),
        ('FB810-Bullen', None),
        ('Flight Geography', None),
        # never the tail of a longer number
        ('Ceiling 1,200 ft AMSL', (1200 * 0.3048, 'amsl')),
        ('Gate 12,500ft AMSL', (12500 * 0.3048, 'amsl')),
        ('Limit -50 m AMSL', (-50.0, 'amsl')),
        ('(-50 m AMSL)', (-50.0, 'amsl')),
        ('Area-400ft AGL', (400 * 0.3048, 'agl')),
        ('Limit - 50 m AMSL', (50.0, 'amsl')),
        ('v2.5 m AGL', None),
        ('1,2000 ft AMSL', None),
        ('1.5.2 m AGL', None),
        # grouped with the spaces made for it, and the Unicode minus
        ('3\u00a0900 ft AMSL', (3900 * 0.3048, 'amsl')),
        ('1\u202f000 m AGL', (1000.0, 'agl')),
        ('\u221225 m AMSL', (-25.0, 'amsl')),
        # a plain space may as well separate two numbers: neither is read
        ('3 900 ft AMSL', None),
        ('Zone 3 900 ft AMSL', None),
        # below the ground is no limit; two different limits are not for
        # guessing between, though the same one twice is
        ('Altitude Limit -400 ft AGL', None),
        ('1500 ft AMSL to 4500 ft AMSL', None),
        ('400ft AGL (400 ft AGL)', (121.92, 'agl')),
        # one limit in both units, rounded
        ('1500 ft AMSL (457.2 m AMSL)', (457.2, 'amsl')),
        ('120 m AGL (400 ft AGL)', (120.0, 'agl')),
        # but two close limits in the same unit are two
        ('5000 ft AMSL to 5100 ft AMSL', None),
        ('5000 ft AMSL (1524 m AMSL) to 1550 m AMSL', None),
        ('1500 ft AMSL (457 m AMSL) (1500 ft AMSL)', (457.2, 'amsl')),
        ('3  900 ft AMSL', None),
        # any space between the number and its unit, or before the number
        ('400\u00a0ft AGL', (400 * 0.3048, 'agl')),
        ('120\u202fm AGL', (120.0, 'agl')),
        ('Limit\u00a0400 ft AGL', (400 * 0.3048, 'agl')),
        # a sign after a number and a space is still a sign
        ('Zone 3 -50 m AMSL', (-50.0, 'amsl')),
        ('Ceiling:\u221225 m AMSL', (-25.0, 'amsl')),
        # the Unicode minus is a sign even joined to a word; a hyphen there
        # only separates
        ('Limit\u221225 m AMSL', (-25.0, 'amsl')),
        ('Limit\u2212 25 m AMSL', (-25.0, 'amsl')),
        # grouped with an apostrophe, as in Switzerland
        ("1'200 ft AMSL", (365.76, 'amsl')),
        ('1\u2019000 m AGL', (1000.0, 'agl')),
        # escaped twice over
        ('1&apos;200 ft AMSL', (365.76, 'amsl')),
        ('1&#8217;000 m AGL', (1000.0, 'agl')),
        ('Limit-25 m AMSL', (25.0, 'amsl')),
    ])
    def test_name_ceiling(self, name, ceiling):
        pytest.importorskip("lxml")
        from MAVProxy.modules.lib import kmlread
        found = kmlread.name_ceiling(name)
        if ceiling is None:
            assert found is None
        else:
            assert found[0] == pytest.approx(ceiling[0])
            assert found[1] == ceiling[1]


SQUARE = [(HOME[0], HOME[1]), (HOME[0], HOME[1] + 0.01),
          (HOME[0] + 0.01, HOME[1] + 0.01), (HOME[0], HOME[1])]


class TestColours(object):
    '''the volumes the 3D map makes of polygons, coloured for it'''
    def test_each_amsl_step_has_its_own_colour(self):
        from MAVProxy.modules.mavproxy_map3d import volumes
        made = volumes.make_volumes([
            ('low', [], SQUARE, (1188.72, 'amsl')),
            ('high', [], SQUARE, (1493.52, 'amsl')),
            ('low again', [], SQUARE, (1188.72, 'amsl'))])
        colours = [v.colour for v in made]
        assert colours[0] != colours[1]
        assert colours[0] == colours[2]

    def test_coordinates_not_finite(self):
        '''a polygon with a coordinate or ceiling of nan or inf, which a
        KML file can hold, is no volume: drawn, it would break the 3D map'''
        from MAVProxy.modules.mavproxy_map3d import volumes
        nan = float('nan')
        made = volumes.make_volumes([
            ('nan', [], SQUARE[:1] + [(nan, SQUARE[1][1])] + SQUARE[2:],
             (100.0, 'agl')),
            ('inf', [], [(lat, float('inf')) for (lat, _) in SQUARE],
             (100.0, 'amsl')),
            ('nan ceiling', [], SQUARE, (nan, 'amsl')),
            ('far off', [], [(lat * 1e300, lon) for (lat, lon) in SQUARE],
             (100.0, 'amsl')),
            ('fine', [], SQUARE, (100.0, 'agl'))])
        assert [v.name for v in made] == ['fine']

    def test_no_fly_zones_take_no_place_in_the_steps(self):
        '''no-fly zones are always the one colour: the steps around them
        are told apart as if they were not there'''
        from MAVProxy.modules.mavproxy_map3d import volumes
        made = volumes.make_volumes(
            [('low', [], SQUARE, (100.0, 'amsl'))] +
            [('NFZ %u' % i, [], SQUARE, (200.0 + 100 * i, 'amsl'))
             for i in range(len(volumes.AMSL_COLOURS) - 1)] +
            [('high', [], SQUARE, (900.0, 'amsl'))])
        assert made[0].colour == volumes.AMSL_COLOURS[0]
        assert made[-1].colour == volumes.AMSL_COLOURS[1]

    def test_agl_and_nfz(self):
        from MAVProxy.modules.mavproxy_map3d import volumes
        made = volumes.make_volumes([
            ('400ft AGL', [], SQUARE, (121.92, 'agl')),
            ('Depot', ['Area', 'NFZs'], SQUARE, (1798.32, 'amsl')),
            ('Tower NFZ', [], SQUARE, (121.92, 'agl'))])
        assert [v.colour for v in made] == [
            volumes.AGL_COLOUR, volumes.NFZ_COLOUR, volumes.NFZ_COLOUR]

    def test_ring(self):
        from MAVProxy.modules.mavproxy_map3d import volumes
        [made] = volumes.make_volumes([
            ('Bull&apos;s Head', [], SQUARE, (1493.52, 'amsl')),
            ('no ceiling', [], SQUARE, None),
            ('too small', [], SQUARE[:2], (100.0, 'agl'))])
        # the first point is not repeated, and the name is unescaped
        assert made.ring == SQUARE[:-1]
        assert made.name == "Bull's Head"
        assert (made.ceiling, made.reference) == (1493.52, 'amsl')


def elements(terrain=None):
    vtk = pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d.elements import ElementManager
    em = ElementManager(vtk.vtkRenderer(), HOME[0], HOME[1], 1.0)
    em.set_home(HOME[2])
    if terrain is not None:
        em.set_terrain_height(terrain)
        em.set_terrain_floor(lambda s, w, n, e: 600.0)
    return em


def volume(name, reference, ceiling):
    from MAVProxy.modules.mavproxy_map3d.volumes import Volume
    return Volume(name, SQUARE[:-1], ceiling, reference, (1.0, 0.0, 0.0))


def z_range(actor):
    bounds = actor.GetMapper().GetInput().GetBounds()
    return (round(bounds[4], 3), round(bounds[5], 3))


class TestDrawing(object):
    def test_amsl_volume(self):
        vtk = pytest.importorskip("vtk")
        em = elements(terrain=lambda lat, lon: 650.0)
        em.set_volumes([volume('step', 'amsl', 1189.0)], opacity=0.4)
        actors = em.actors['volumes']
        surfaces = [a for a in actors if isinstance(a, vtk.vtkActor) and
                    a.GetProperty().GetOpacity() < 1.0]
        # its walls and its top
        assert len(surfaces) == 2
        (wall, lid) = surfaces
        # from below the lowest ground up to the ceiling
        assert z_range(wall) == (580.0, 1189.0)
        assert z_range(lid) == (1189.0, 1189.0)
        assert lid.GetProperty().GetOpacity() == pytest.approx(0.4)
        labels = [a.GetInput() for a in actors
                  if isinstance(a, vtk.vtkBillboardTextActor3D)]
        assert labels == ['step']
        # the terrain draws no top for it
        assert em.volume_overlays() == []

    def test_agl_volume_follows_the_ground(self):
        vtk = pytest.importorskip("vtk")
        em = elements(terrain=lambda lat, lon: 650.0 + (lon - HOME[1]) * 1e4)
        em.set_volumes([volume('low', 'agl', 120.0)], labels=False)
        actors = em.actors['volumes']
        surfaces = [a for a in actors if a.GetProperty().GetOpacity() < 1.0]
        # its walls only: the terrain draws its top
        assert len(surfaces) == 1
        (low, high) = z_range(surfaces[0])
        assert low == 580.0
        assert high == pytest.approx(650.0 + 100.0 + 120.0)
        assert not any(isinstance(a, vtk.vtkBillboardTextActor3D)
                       for a in actors)
        [(key, agl, loop, colour, opacity)] = em.volume_overlays()
        assert agl == 120.0
        assert len(loop) == 3
        # a tile can take them as they are
        hash(loop)

    def test_no_terrain_yet(self):
        '''walls start well below home until there is terrain under them'''
        em = elements()
        em.set_volumes([volume('step', 'amsl', 1189.0)])
        wall = em.actors['volumes'][0]
        assert z_range(wall) == (HOME[2] - 500.0, 1189.0)

    def test_label_across_the_antimeridian(self):
        vtk = pytest.importorskip("vtk")
        pytest.importorskip("quantized_mesh_tile")
        from MAVProxy.modules.mavproxy_map3d.elements import ElementManager
        from MAVProxy.modules.mavproxy_map3d.volumes import Volume
        em = ElementManager(vtk.vtkRenderer(), -16.5, 179.995, 1.0)
        em.set_home(0.0)
        ring = [(-16.5, 179.99), (-16.5, -179.99), (-16.49, -179.99),
                (-16.49, 179.99)]
        em.set_volumes([Volume('seam', ring, 100.0, 'amsl', (1.0, 0.0, 0.0))])
        [label] = [a for a in em.actors['volumes']
                   if isinstance(a, vtk.vtkBillboardTextActor3D)]
        # in the middle of it, about 530 m east, not half the world away
        (e, n, _) = label.GetPosition()
        assert e == pytest.approx(533.0, abs=10.0)

    def test_floor_across_the_antimeridian(self):
        '''the ground looked under is either side of the antimeridian,
        where the ring is, not the rest of the world between'''
        vtk = pytest.importorskip("vtk")
        pytest.importorskip("quantized_mesh_tile")
        from MAVProxy.modules.mavproxy_map3d.elements import ElementManager
        from MAVProxy.modules.mavproxy_map3d.volumes import Volume
        em = ElementManager(vtk.vtkRenderer(), -16.5, 179.995, 1.0)
        em.set_home(0.0)
        boxes = []

        def floor(south, west, north, east):
            boxes.append((west, east))
            return 50.0 if west < 0 else 30.0
        em.set_terrain_floor(floor)
        ring = [(-16.5, 179.99), (-16.5, -179.99), (-16.49, -179.99),
                (-16.49, 179.99)]
        em.set_volumes([Volume('seam', ring, 100.0, 'amsl', (1.0, 0.0, 0.0))])
        assert sorted(boxes) == [pytest.approx((-180.0, -179.99)),
                                 pytest.approx((179.99, 180.0))]
        wall = em.actors['volumes'][0]
        assert z_range(wall)[0] == 30.0 - 20.0

    def test_far_side_of_the_world(self):
        '''a volume across the meridian opposite the origin is not spread
        round the whole world: it is not drawn'''
        from MAVProxy.modules.mavproxy_map3d.volumes import Volume
        em = elements(terrain=lambda lat, lon: 650.0)
        lon = HOME[1] - 180.0
        ring = [(HOME[0], lon - 0.01), (HOME[0], lon + 0.01),
                (HOME[0] + 0.01, lon)]
        em.set_volumes([Volume('far', ring, 120.0, 'agl', (1.0, 0.0, 1.0)),
                        Volume('far', ring, 900.0, 'amsl', (1.0, 0.0, 1.0))])
        assert em.actors['volumes'] == []
        assert em.volume_overlays() == []

    def test_clear(self):
        em = elements(terrain=lambda lat, lon: 650.0)
        em.set_volumes([volume('step', 'amsl', 1189.0)])
        em.set_volumes([])
        assert em.actors['volumes'] == []

    def test_home_unchanged(self):
        '''home sent again at the same altitude does not build the volumes
        afresh; moved, it does'''
        em = elements(terrain=lambda lat, lon: 650.0)
        em.set_volumes([volume('step', 'amsl', 1189.0)])
        actors = list(em.actors['volumes'])
        em.set_home(HOME[2])
        assert em.actors['volumes'] == actors
        em.set_home(HOME[2] + 10.0)
        assert em.actors['volumes'] != actors

    def test_home_unchanged_leaves_the_lines(self):
        '''home sent again at the same altitude does not look the KML lines'
        heights up again: that is for the timer, as the terrain changes'''
        em = elements(terrain=lambda lat, lon: 650.0)
        em.set_kml([('k', SQUARE, (1.0, 0.0, 0.0), 2.0)])
        calls = []
        em.refresh_kml = lambda *args: calls.append(args)
        em.set_home(HOME[2])
        assert calls == []
        em.set_home(HOME[2] + 10.0)
        assert len(calls) == 1


def ring_sector(r0, r1, start, span, step=0.5):
    '''an east/north ring-shaped sector, with points every step degrees
    along its arcs, as VTK's own tolerance splits only in part'''
    import math
    count = int(round(span / step))
    arc = [math.radians(start + i * step) for i in range(count + 1)]
    return ([(r1 * math.sin(a), r1 * math.cos(a)) for a in arc] +
            [(r0 * math.sin(a), r0 * math.cos(a)) for a in reversed(arc)])


def surface_area(poly):
    '''the area of the triangles of a vtkPolyData'''
    total = 0.0
    for i in range(poly.GetNumberOfCells()):
        ids = poly.GetCell(i).GetPointIds()
        (a, b, c) = [poly.GetPoint(ids.GetId(j)) for j in range(3)]
        total += 0.5 * abs((b[0] - a[0]) * (c[1] - a[1]) -
                           (b[1] - a[1]) * (c[0] - a[0]))
    return total


@pytest.mark.parametrize("sector", [(50.0, 1000.0, 0.0, 270.0),
                                    (50.0, 1000.0, 0.0, 180.0),
                                    (100.0, 2000.0, 165.0, 270.0)])
def test_concave_loop_split_whole(sector):
    '''a ring-shaped sector is split into triangles covering all of it, for
    the AGL tops and the AMSL lids alike'''
    pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d import terrain, elements
    loop = ring_sector(*sector)
    want = terrain.loop_area(loop)
    got = terrain.triangles_area(terrain.loop_triangles(loop))
    assert got == pytest.approx(want, rel=1e-4)
    lid = elements._lid([(e, n, 500.0) for (e, n) in loop], (1.0, 0.0, 0.0),
                        0.3)
    surface = lid.GetMapper().GetInput()
    assert surface_area(surface) == pytest.approx(want, rel=1e-4)
    assert surface.GetBounds()[4:] == (500.0, 500.0)


def doubled_corner_sector(clat, clon, r0, r1, start, span, step):
    '''a ring-shaped sector as KML might give it, in degrees rounded to 7
    decimals, with each corner written twice a centimetre apart'''
    import math
    count = int(round(span / step))

    def point(r, bearing):
        a = math.radians(bearing)
        return (clat + r * math.cos(a) / 111320.0,
                clon + r * math.sin(a) / (111320.0 * math.cos(math.radians(clat))))
    ring = ([point(r1, start + i * step) for i in range(count + 1)] +
            [point(r0, start + i * step) for i in reversed(range(count + 1))])
    corners = (0, count, count + 1, len(ring) - 1)
    out = []
    for (i, (lat, lon)) in enumerate(ring):
        out.append((round(lat, 7), round(lon, 7)))
        if i in corners:
            out.append((round(lat + 1e-7, 7), round(lon + 1e-7, 7)))
    return out


@pytest.mark.parametrize("sector", [
    (-35.391, 149.141, 300, 2000, 233, 90, 2),
    (-35.36, 149.062, 100, 2000, 285, 90, 2),
    (-35.329, 149.182, 300, 1000, 138, 270, 2),
    (-35.231, 149.101, 300, 1000, 173, 270, 1)])
def test_corners_written_twice_split_whole(sector):
    '''a ring-shaped sector with each corner written twice, a centimetre
    apart, is split into triangles covering all of it, its top and lid
    alike: VTK split up to two thirds of these short'''
    pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d import terrain, elements
    from MAVProxy.modules.mavproxy_map3d.terrain import enu
    loop = [enu(lat, lon, 0.0, -35.3, 149.1)[:2]
            for (lat, lon) in doubled_corner_sector(*sector)]
    want = terrain.loop_area(loop)
    got = terrain.triangles_area(terrain.loop_triangles(loop))
    assert got == pytest.approx(want, rel=1e-4)
    lid = elements._lid([(e, n, 500.0) for (e, n) in loop], (1.0, 0.0, 0.0),
                        0.3)
    assert surface_area(lid.GetMapper().GetInput()) == pytest.approx(
        want, rel=1e-4)


def test_merged_points():
    pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d import terrain
    loop = [(0.0, 0.0), (0.01, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0),
            (0.0, 0.01)]
    assert terrain.merged_points(loop) == [(0.0, 0.0), (10.0, 0.0),
                                           (10.0, 10.0), (0.0, 10.0)]


def test_a_top_short_of_its_area_is_reported(monkeypatch, capsys):
    '''a loop VTK splits only in part, every way tried, is split as well
    as it can be, and that reported, once'''
    pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d import terrain
    real = terrain._split_loop
    tries = []

    def half(loop, origin, tolerance):
        tries.append((origin, tolerance))
        return real(loop, origin, tolerance)[::2]
    monkeypatch.setattr(terrain, '_split_loop', half)
    monkeypatch.setattr(terrain, '_warned_loops', set())
    loop = ring_sector(50.0, 1000.0, 0.0, 90.0, step=5.0)
    terrain.loop_triangles(loop)
    terrain.loop_triangles(loop)
    assert len(tries) == 8
    assert capsys.readouterr().out.count("could not be split") == 1


@pytest.mark.parametrize("loop", [
    # a rectangle with two corners swapped: its signed area is none
    [(0.0, 0.0), (10.0, 10.0), (10.0, 0.0), (0.0, 10.0)],
    [(0.0, 0.0), (10.0, 0.0), (0.0, 10.0), (10.0, 10.0)],
    # one folded flat, with no area and no triangles
    [(0.0, 0.0), (10.0, 0.0), (20.0, 0.0), (5.0, 0.0)]])
def test_a_loop_crossing_itself(loop, monkeypatch, capsys):
    '''a loop crossing itself, which may have no area, is split as well
    as it can be, without failing, and reported'''
    pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d import terrain, elements
    monkeypatch.setattr(terrain, '_warned_loops', set())
    terrain.loop_triangles(loop)
    elements._lid([(e, n, 500.0) for (e, n) in loop], (1.0, 0.0, 0.0), 0.3)
    out = capsys.readouterr().out
    assert "could not be split" in out
    assert "%" not in out


def test_split_without_a_tolerance(monkeypatch):
    '''VTK before 9.2, whose triangle filter takes no tolerance, splits
    with its own'''
    vtk = pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d import terrain
    real = vtk.vtkTriangleFilter
    monkeypatch.setattr(terrain.vtk, 'vtkTriangleFilter',
                        lambda: _without_tolerance(real()))
    square = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
    assert terrain.triangles_area(terrain.loop_triangles(square)) == \
        pytest.approx(100.0)


class _without_tolerance:
    '''a triangle filter as VTK before 9.2 has it'''
    def __init__(self, real):
        self.real = real

    def __getattr__(self, name):
        if name == 'SetTolerance':
            raise AttributeError(name)
        return getattr(self.real, name)


def test_the_lids_are_split_once():
    '''an AMSL top does not change as the terrain does, so is split into
    triangles once'''
    pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d import elements as em_module
    em = elements(terrain=lambda lat, lon: 650.0)
    em.set_volumes([volume('step', 'amsl', 1189.0)])
    misses = em_module._lid_triangles.cache_info().misses
    em.refresh_volumes()
    assert em_module._lid_triangles.cache_info().misses == misses


def test_cuts_stop_on_shutdown(monkeypatch):
    '''a cut under way stops once the terrain manager is shut down'''
    pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d import terrain
    manager = roof_manager({(12, 0, 0): tile()})
    manager.set_overlays([TestRoofJobs.OVERLAY])
    manager._cut_roofs()
    job = manager.jobs.get_nowait()
    seen = []

    def cut_roofs(geometry, wanted, alive):
        manager.stop = True
        seen.append(alive())
        return ({}, set())
    monkeypatch.setattr(terrain, 'cut_roofs', cut_roofs)
    manager._do_job(*job)
    assert seen == [False]


def test_a_cut_not_wanted_is_given_up():
    '''a cut a worker is making, wanted no more, stops between triangles,
    and gives nothing'''
    pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d import terrain
    surface = tile().cut_geometry()
    checks = []

    def alive():
        checks.append(1)
        return len(checks) < 2
    loop = tuple(ring_sector(50.0, 1000.0, 0.0, 270.0, step=10.0))
    assert terrain.cut_roofs(surface, [(loop, ())], alive) == ({}, set())
    assert len(checks) == 2


def test_covered_cuts_not_wanted_are_given_up():
    '''loops whose tile finer tiles cover, so that no cut is begun for
    them, are given up too once the cuts are wanted no more'''
    pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d import terrain
    surface = tile().cut_geometry()
    (x0, x1, y0, y1, _, _) = surface.GetBounds()
    covers = ((x0 - 1.0, x1 + 1.0, y0 - 1.0, y1 + 1.0),)
    loops = [tuple(ring_sector(50.0, 1000.0 + i, 0.0, 270.0, step=10.0))
             for i in range(5)]
    checks = []

    def alive():
        checks.append(1)
        return False
    assert terrain.cut_roofs(surface, [(loop, covers) for loop in loops],
                             alive) == ({}, set())
    assert len(checks) == 1


def footprint(surface):
    '''the area a surface covers, seen from above'''
    vtk = pytest.importorskip("vtk")
    flat = vtk.vtkPolyData()
    flat.DeepCopy(surface)
    points = flat.GetPoints()
    for i in range(points.GetNumberOfPoints()):
        (e, n, _) = points.GetPoint(i)
        points.SetPoint(i, e, n, 0.0)
    return area(flat)


def area(surface):
    vtk = pytest.importorskip("vtk")
    triangles = vtk.vtkTriangleFilter()
    triangles.SetInputData(surface)
    mass = vtk.vtkMassProperties()
    mass.SetInputConnection(triangles.GetOutputPort())
    mass.Update()
    return mass.GetSurfaceArea()


def tile(lat0=HOME[0], lon0=HOME[1], size=0.02, n=9, height=650.0,
         bumps=0.0):
    '''a terrain tile, as decode_terrain() gives one: flat ground, or with
    bumps metres of hills and hollows'''
    import math
    np = pytest.importorskip("numpy")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d.terrain import Tile
    (w, s) = (lon0 - size / 2, lat0 - size / 2)
    verts = []
    for row in range(n):
        lat = s + size - size * row / (n - 1)
        for col in range(n):
            lon = w + size * col / (n - 1)
            verts.append((lon, lat, height + bumps * math.sin(
                lon * 997.0) * math.cos(lat * 1009.0)))
    idx = []
    for row in range(n - 1):
        for col in range(n - 1):
            a = row * n + col
            idx.append((a, a + 1, a + n))
            idx.append((a + 1, a + n + 1, a + n))
    decoded = {'bbox': (w, s, w + size, s + size),
               'verts': np.array(verts), 'idx': np.array(idx)}
    return Tile(decoded, HOME[0], HOME[1], 1.0, 0.0)


# a loop well round the whole of tile()
AROUND = ((-5000.0, -5000.0), (5000.0, -5000.0), (5000.0, 5000.0),
          (-5000.0, 5000.0))


class TestOverlays(object):
    '''the top of a volume above the terrain, which the terrain draws'''
    def test_raised_over_the_tile(self):
        vtk = pytest.importorskip("vtk")
        ren = vtk.vtkRenderer()
        t = tile()
        t.set_overlays(ren, [('v', 120.0, AROUND, (1.0, 0.6, 0.15), 0.3)],
                       1.0)
        [actor] = t.overlay_actors
        assert actor.GetPosition()[2] == 120.0
        assert actor.GetProperty().GetOpacity() == pytest.approx(0.3)
        assert ren.GetActors().GetNumberOfItems() == 1
        t.remove(ren)
        assert ren.GetActors().GetNumberOfItems() == 0

    def test_surface_inside_a_loop(self):
        vtk = pytest.importorskip("vtk")
        ren = vtk.vtkRenderer()
        t = tile()
        loop = ((-200.0, -200.0), (200.0, -200.0), (200.0, 200.0),
                (-200.0, 200.0))
        t.set_overlays(ren, [('v', 120.0, loop, (1.0, 0.0, 1.0), 0.3)], 1.0)
        [actor] = t.overlay_actors
        surface = actor.GetMapper().GetInput()
        bounds = surface.GetBounds()
        # exactly to its corners, which lie part way across triangles
        for (got, want) in zip(bounds[:4], (-200.0, 200.0, -200.0, 200.0)):
            assert got == pytest.approx(want, abs=1e-6)
        assert area(surface) == pytest.approx(400.0 * 400.0)

    @pytest.mark.parametrize('n,bumps', [(9, 0.0), (41, 0.0), (41, 40.0)])
    @pytest.mark.parametrize('name,loop,want', [
        ('square', ((-500.0, -500.0), (500.0, -500.0), (500.0, 500.0),
                    (-500.0, 500.0)), 1.0e6),
        ('concave', ((-500.0, -500.0), (500.0, -500.0), (500.0, 0.0),
                     (0.0, 0.0), (0.0, 500.0), (-500.0, 500.0)), 7.5e5),
    ])
    @pytest.mark.parametrize('winding', ['anticlockwise', 'clockwise'])
    def test_exactly_the_loop(self, n, bumps, name, loop, want, winding):
        '''the top covers exactly the loop, whichever way it winds, on fine
        and coarse terrain, and lies on the ground'''
        vtk = pytest.importorskip("vtk")
        ren = vtk.vtkRenderer()
        t = tile(n=n, bumps=bumps)
        if winding == 'clockwise':
            loop = tuple(reversed(loop))
        t.set_overlays(ren, [('v', 120.0, loop, (1.0, 0.0, 1.0), 0.3)], 1.0)
        [actor] = t.overlay_actors
        surface = actor.GetMapper().GetInput()
        assert footprint(surface) == pytest.approx(want)
        for i in range(surface.GetNumberOfPoints()):
            (e, n, u) = surface.GetPoint(i)
            assert u == pytest.approx(t.height_at(e, n), abs=1e-3)

    def test_loop_along_the_tile_edge(self):
        '''a loop with a side on the edge of the tile still gets its top'''
        vtk = pytest.importorskip("vtk")
        ren = vtk.vtkRenderer()
        t = tile()
        (_, x1, _, _, _, _) = t.geo.GetBounds()
        loop = ((x1 - 20.0, 0.0), (x1, 0.0), (x1, 20.0), (x1 - 20.0, 20.0))
        t.set_overlays(ren, [('v', 120.0, loop, (1.0, 0.0, 1.0), 0.3)], 1.0)
        [actor] = t.overlay_actors
        assert footprint(actor.GetMapper().GetInput()) == pytest.approx(
            400.0, rel=1e-4)
        assert z_range(actor) == (650.0, 650.0)

    def test_loop_inside_one_triangle(self):
        '''a footprint smaller than the terrain's triangles still gets a top,
        at the ground's height'''
        vtk = pytest.importorskip("vtk")
        ren = vtk.vtkRenderer()
        t = tile()
        loop = ((100.0, 20.0), (110.0, 20.0), (110.0, 30.0), (100.0, 30.0))
        t.set_overlays(ren, [('v', 120.0, loop, (1.0, 0.0, 1.0), 0.3)], 1.0)
        [actor] = t.overlay_actors
        surface = actor.GetMapper().GetInput()
        assert area(surface) == pytest.approx(100.0)
        assert z_range(actor) == (650.0, 650.0)

    def test_follows_the_ground(self):
        '''every point of the top lies on the terrain under it, where the
        loop crosses the triangles as well as at their corners'''
        vtk = pytest.importorskip("vtk")
        ren = vtk.vtkRenderer()
        t = tile(bumps=40.0)
        loop = ((-333.0, -251.0), (412.0, -170.0), (95.0, 388.0),
                (-120.0, 140.0))
        t.set_overlays(ren, [('v', 120.0, loop, (1.0, 0.0, 1.0), 0.3)], 1.0)
        [actor] = t.overlay_actors
        surface = actor.GetMapper().GetInput()
        assert surface.GetNumberOfPoints() > len(loop)
        for i in range(surface.GetNumberOfPoints()):
            (e, n, u) = surface.GetPoint(i)
            # to the precision of the float32 points
            assert u == pytest.approx(t.height_at(e, n), abs=1e-3)

    def test_loop_elsewhere(self):
        vtk = pytest.importorskip("vtk")
        ren = vtk.vtkRenderer()
        t = tile()
        loop = ((1e5, 1e5), (1e5 + 10, 1e5), (1e5, 1e5 + 10))
        t.set_overlays(ren, [('v', 120.0, loop, (1.0, 0.0, 1.0), 0.3)], 1.0)
        assert t.overlay_actors == []

    def test_left_out_where_finer_tiles_are(self):
        '''a coarse tile under finer ones draws no top where they do, which
        would otherwise show as a darker band'''
        vtk = pytest.importorskip("vtk")
        ren = vtk.vtkRenderer()
        t = tile()
        (x0, x1, y0, y1, _, _) = t.geo.GetBounds()
        overlays = [('v', 120.0, AROUND, (1.0, 0.6, 0.15), 0.3)]
        # the west half covered
        t.set_overlays(ren, overlays, 1.0,
                       covers=[(x0 - 1, 0.0, y0 - 1, y1 + 1)])
        [actor] = t.overlay_actors
        bounds = actor.GetMapper().GetInput().GetBounds()
        assert bounds[0] == pytest.approx(0.0, abs=1.0)
        assert bounds[1] == pytest.approx(x1)
        # all of it covered, by two tiles
        t.set_overlays(ren, overlays, 1.0,
                       covers=[(x0 - 1, 0.0, y0 - 1, y1 + 1),
                               (0.0, x1 + 1, y0 - 1, y1 + 1)])
        assert t.overlay_actors == []
        assert ren.GetActors().GetNumberOfItems() == 0

    def test_left_out_exactly(self):
        '''finer tiles whose edges cross the coarse tile's triangles leave
        out exactly what they cover, corners included'''
        vtk = pytest.importorskip("vtk")
        ren = vtk.vtkRenderer()
        t = tile(bumps=40.0)
        (x0, x1, y0, y1, _, _) = t.geo.GetBounds()
        loop = ((-700.0, -650.0), (700.0, -650.0), (700.0, 650.0),
                (-700.0, 650.0))
        covers = [(-333.0, 0.0, -251.0, 412.0), (0.0, 377.0, -251.0, 412.0)]
        t.set_overlays(ren, [('v', 120.0, loop, (1.0, 0.0, 1.0), 0.3)], 1.0,
                       covers=covers)
        [actor] = t.overlay_actors
        surface = actor.GetMapper().GetInput()
        # less the covers, each grown a centimetre: together they make one
        # box, as they meet
        covered = (710.0 + 0.02) * (663.0 + 0.02)
        assert footprint(surface) == pytest.approx(1400.0 * 1300.0 - covered)
        for i in range(surface.GetNumberOfPoints()):
            (e, n, u) = surface.GetPoint(i)
            assert u == pytest.approx(t.height_at(e, n), abs=1e-3)

    def test_covered_only_by_finer_tiles_which_have_loaded(self):
        '''where a finer tile is on its way, or failed, the coarse one under
        it still draws the top'''
        pytest.importorskip("vtk")
        pytest.importorskip("quantized_mesh_tile")
        from MAVProxy.modules.mavproxy_map3d.terrain import TerrainManager
        coarse = tile(size=0.04)
        fine = tile(lon0=HOME[1] + 0.01)
        elsewhere = tile(lon0=HOME[1] + 0.1)
        manager = TerrainManager.__new__(TerrainManager)
        manager.tiles = {(11, 0, 0): coarse, (12, 5, 5): elsewhere}
        assert manager._covers((11, 0, 0), coarse) == ()
        manager.tiles[(12, 1, 1)] = fine
        (w, e, s, n, _, _) = fine.geo.GetBounds()
        assert manager._covers((11, 0, 0), coarse) == ((w, e, s, n),)
        # nothing covers the finest
        assert manager._covers((12, 1, 1), fine) == ()


def roof_manager(tiles):
    '''a terrain manager with tiles and no workers: jobs wait in its queue
    for run_jobs()'''
    vtk = pytest.importorskip("vtk")
    import queue
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d.terrain import TerrainManager
    manager = TerrainManager.__new__(TerrainManager)
    (manager.ren, manager.zexag) = (vtk.vtkRenderer(), 1.0)
    manager.tiles = dict(tiles)
    (manager.jobs, manager.results) = (queue.Queue(), queue.Queue())
    manager.inflight = set()
    manager.stop = False
    manager._init_roofs()
    return manager


def run_jobs(manager, keep=()):
    '''do the roof jobs queued, as a worker would, except those for tiles in
    keep, which are left queued; and hand the results back.  Returns the
    keys of the tiles done'''
    import queue
    left = []
    done = []
    while True:
        try:
            (kind, jid, payload) = manager.jobs.get_nowait()
        except queue.Empty:
            break
        if payload[0] in keep:
            left.append((kind, jid, payload))
            continue
        manager._do_job(kind, jid, payload)
        done.append(payload[0])
    for job in left:
        manager.jobs.put(job)
    while True:
        try:
            (kind, jid, payload) = manager.results.get_nowait()
        except queue.Empty:
            break
        manager.inflight.discard(jid)
        assert kind == "overlay"
        manager._roofs_back(*payload)
    return done


def on_show(manager):
    return manager.ren.GetActors().GetNumberOfItems()


class TestRoofJobs:
    '''the terrain manager cuts the tops of volumes on its workers, and puts
    them up together'''

    OVERLAY = ('v', 120.0, AROUND, (1.0, 0.0, 1.0), 0.3)

    @pytest.fixture(autouse=True)
    def needs(self):
        pytest.importorskip("vtk")
        pytest.importorskip("numpy")
        pytest.importorskip("quantized_mesh_tile")

    def test_cut_on_the_workers_and_shown_together(self):
        manager = roof_manager({(12, 0, 0): tile(),
                                (12, 0, 1): tile(lat0=HOME[0] + 0.02)})
        assert manager.set_overlays([self.OVERLAY])
        assert not manager._cut_roofs()
        assert manager.jobs.qsize() == 2
        assert on_show(manager) == 0
        # one back: it waits for the other
        assert len(run_jobs(manager, keep=[(12, 0, 1)])) == 1
        assert not manager._cut_roofs()
        assert on_show(manager) == 0
        run_jobs(manager)
        assert manager._cut_roofs()
        assert on_show(manager) == 2
        # nothing more to do
        assert not manager._cut_roofs()
        assert manager.jobs.qsize() == 0

    def test_not_waited_for_for_ever(self):
        pytest.importorskip("quantized_mesh_tile")
        from MAVProxy.modules.mavproxy_map3d import terrain
        manager = roof_manager({(12, 0, 0): tile(),
                                (12, 0, 1): tile(lat0=HOME[0] + 0.02)})
        manager.set_overlays([self.OVERLAY])
        manager._cut_roofs()
        run_jobs(manager, keep=[(12, 0, 1)])
        assert not manager._cut_roofs()
        manager.roofs_since -= terrain.ROOF_SETTLE
        assert manager._cut_roofs()
        assert on_show(manager) == 1

    def test_a_failed_cut_gives_no_top(self, monkeypatch):
        pytest.importorskip("quantized_mesh_tile")
        from MAVProxy.modules.mavproxy_map3d import terrain

        def fail(*args):
            raise RuntimeError("no")
        manager = roof_manager({(12, 0, 0): tile()})
        manager.set_overlays([self.OVERLAY])
        manager._cut_roofs()
        monkeypatch.setattr(terrain, 'cut_roofs', fail)
        run_jobs(manager)
        assert manager._cut_roofs()
        assert on_show(manager) == 0
        assert manager.jobs.qsize() == 0

    def test_hidden_at_once(self):
        '''a volume hidden loses its top straight away, as it does its
        walls, while the rest keep theirs'''
        other = ('w', 300.0, AROUND, (0.0, 1.0, 0.0), 0.3)
        manager = roof_manager({(12, 0, 0): tile()})
        manager.set_overlays([self.OVERLAY, other])
        manager._cut_roofs()
        run_jobs(manager)
        manager._cut_roofs()
        assert on_show(manager) == 2
        assert manager.set_overlays([other])
        assert on_show(manager) == 1
        # and nothing needs cutting again
        assert not manager._cut_roofs()
        assert manager.jobs.qsize() == 0
        manager.set_overlays([])
        assert on_show(manager) == 0

    def test_finer_tile_arriving(self):
        '''a finer tile's top goes up only with the coarse one's cut back
        to make room for it, so the two never both show'''
        coarse = tile(size=0.04)
        manager = roof_manager({(11, 0, 0): coarse})
        manager.set_overlays([self.OVERLAY])
        manager._cut_roofs()
        run_jobs(manager)
        manager._cut_roofs()
        [whole] = coarse.overlay_actors
        manager.tiles[(12, 1, 1)] = tile(lon0=HOME[1] + 0.01)
        manager._overlay_all()
        manager._cut_roofs()
        assert manager.jobs.qsize() == 2
        run_jobs(manager, keep=[(11, 0, 0)])
        assert not manager._cut_roofs()
        assert coarse.overlay_actors == [whole] and on_show(manager) == 1
        run_jobs(manager)
        assert manager._cut_roofs()
        assert on_show(manager) == 2
        assert coarse.overlay_actors != [whole]

    def test_paged_out_tile(self):
        '''a finer tile paged out keeps its top up until the coarse one
        under it has its own top there'''
        coarse = tile(size=0.04)
        fine = tile(lon0=HOME[1] + 0.01)
        manager = roof_manager({(11, 0, 0): coarse, (12, 1, 1): fine})
        manager.set_overlays([self.OVERLAY])
        manager._cut_roofs()
        run_jobs(manager)
        manager._cut_roofs()
        [fine_top] = fine.overlay_actors
        [cut_back] = coarse.overlay_actors
        manager._page_out((12, 1, 1))
        manager._overlay_all()
        assert not manager._cut_roofs()
        assert manager.ren.GetActors().IsItemPresent(fine_top)
        run_jobs(manager)
        assert manager._cut_roofs()
        assert not manager.ren.GetActors().IsItemPresent(fine_top)
        assert coarse.overlay_actors != [cut_back]
        assert on_show(manager) == 1

    def shown(self, manager):
        '''all the tops of all the tiles, cut and put up'''
        manager._cut_roofs()
        run_jobs(manager)
        assert manager._cut_roofs()

    def test_restyled_at_once(self):
        '''a volume made more see-through, or raised, keeps its top on
        show, changed straight away and not cut again'''
        manager = roof_manager({(12, 0, 0): tile()})
        manager.set_overlays([self.OVERLAY])
        self.shown(manager)
        [actor] = manager.tiles[(12, 0, 0)].overlay_actors
        surface = actor.GetMapper().GetInput()
        manager.set_overlays([('v', 300.0, AROUND, (0.0, 1.0, 0.0), 0.6)])
        [actor] = manager.tiles[(12, 0, 0)].overlay_actors
        assert actor.GetMapper().GetInput() is surface
        assert actor.GetProperty().GetOpacity() == pytest.approx(0.6)
        assert actor.GetPosition()[2] == pytest.approx(300.0)
        assert not manager._cut_roofs()
        assert manager.jobs.qsize() == 0

    def test_hiding_one_leaves_the_rest(self):
        '''the volumes after one hidden are numbered differently; their
        tops stay on show, and are not cut again'''
        far = tuple((e + 100.0, n) for (e, n) in AROUND)
        manager = roof_manager({(12, 0, 0): tile()})
        manager.set_overlays([self.OVERLAY,
                              ('volume1', 120.0, far, (0.0, 1.0, 0.0), 0.3)])
        self.shown(manager)
        manager.set_overlays([('volume0', 120.0, far, (0.0, 1.0, 0.0), 0.3)])
        assert on_show(manager) == 1
        assert not manager._cut_roofs()
        assert manager.jobs.qsize() == 0

    def test_retiring_tops_hidden_and_restyled(self):
        '''the tops of a tile paged out, waiting for those taking their
        place, follow the volumes too'''
        coarse = tile(size=0.04)
        fine = tile(lon0=HOME[1] + 0.01)
        manager = roof_manager({(11, 0, 0): coarse, (12, 1, 1): fine})
        manager.set_overlays([self.OVERLAY])
        self.shown(manager)
        manager._page_out((12, 1, 1))
        [(_, _, retiring)] = manager.retiring
        manager.set_overlays([('v', 120.0, AROUND, (1.0, 0.0, 1.0), 0.5)])
        assert retiring.GetProperty().GetOpacity() == pytest.approx(0.5)
        manager.set_overlays([])
        assert manager.retiring == []
        assert on_show(manager) == 0

    def test_a_late_cut_for_a_tile_paged_out_and_back(self):
        '''the cut for a tile paged out is not taken for that of the tile
        loaded in its place, and is not made at all'''
        pytest.importorskip("quantized_mesh_tile")
        from MAVProxy.modules.mavproxy_map3d import terrain
        manager = roof_manager({(12, 0, 0): tile()})
        manager.set_overlays([self.OVERLAY])
        manager._cut_roofs()
        # a worker has the cut in hand as the tile pages out
        old = manager.jobs.get_nowait()
        manager._page_out((12, 0, 0))
        again = manager.tiles[(12, 0, 0)] = tile()
        manager._overlay_all()
        manager._cut_roofs()
        assert manager.jobs.qsize() == 1
        new = manager.jobs.get_nowait()
        assert old[2][3] is not new[2][3]
        calls = []
        real = terrain.cut_roofs

        def counted(*args):
            calls.append(args)
            return real(*args)
        try:
            terrain.cut_roofs = counted
            manager._do_job(*old)
            assert calls == []
            (kind, jid, payload) = manager.results.get_nowait()
            manager._roofs_back(*payload)
            assert again.roof_job is not None
            manager._do_job(*new)
            (kind, jid, payload) = manager.results.get_nowait()
            manager._roofs_back(*payload)
        finally:
            terrain.cut_roofs = real
        assert len(calls) == 1
        assert manager._cut_roofs()
        assert len(again.overlay_actors) == 1

    def test_a_dropped_batch_does_not_hurry_the_next(self):
        '''cuts waiting for others, then not wanted, leave the next ones
        their full time to gather'''
        manager = roof_manager({(12, 0, 0): tile(),
                                (12, 0, 1): tile(lat0=HOME[0] + 0.02)})
        pytest.importorskip("quantized_mesh_tile")
        from MAVProxy.modules.mavproxy_map3d import terrain
        manager.set_overlays([self.OVERLAY])
        manager._cut_roofs()
        run_jobs(manager, keep=[(12, 0, 1)])
        assert not manager._cut_roofs()
        # it has waited long, then is dropped
        manager.roofs_since -= terrain.ROOF_SETTLE
        manager._page_out((12, 0, 0))
        assert not manager._cut_roofs()
        assert manager.roofs_since is None
        # a tile loaded again: the other's cut waits for its
        manager.tiles[(12, 0, 0)] = tile()
        manager._overlay_all()
        run_jobs(manager, keep=[(12, 0, 0)])
        assert not manager._cut_roofs()
        assert on_show(manager) == 0

    def test_a_failed_cut_leaves_the_coarse_tile_its_top(self):
        '''where a finer tile's cut fails, the coarse tile under it is not
        cut back, so the top has no hole'''
        pytest.importorskip("quantized_mesh_tile")
        from MAVProxy.modules.mavproxy_map3d import terrain
        coarse = tile(size=0.04)
        fine = tile(lon0=HOME[1] + 0.01)
        manager = roof_manager({(11, 0, 0): coarse, (12, 1, 1): fine})
        manager.set_overlays([self.OVERLAY])
        manager._cut_roofs()
        real = terrain.cut_roofs

        def fail_fine(geometry, wanted, alive=None):
            if geometry is fine.cut_geo:
                raise RuntimeError("no")
            return real(geometry, wanted, alive)
        try:
            terrain.cut_roofs = fail_fine
            run_jobs(manager)
            manager._cut_roofs()
            run_jobs(manager)
        finally:
            terrain.cut_roofs = real
        assert manager._cut_roofs()
        loop = manager.overlays[0][2]
        assert manager._covers((11, 0, 0), coarse, loop) == ()
        [(covers, _)] = coarse.cuts.values()
        assert covers == ()
        assert fine.overlay_actors == []
        assert len(coarse.overlay_actors) == 1

    def test_hidden_and_shown_while_cutting(self):
        '''all volumes hidden while a tile is cut, and shown again before
        the cut is done: the next job has a copy of the surface of its own'''
        manager = roof_manager({(12, 0, 0): tile()})
        manager.set_overlays([self.OVERLAY])
        manager._cut_roofs()
        first = manager.jobs.get_nowait()
        manager.set_overlays([])
        manager.set_overlays([self.OVERLAY])
        manager._cut_roofs()
        second = manager.jobs.get_nowait()
        assert second[2][3] is not first[2][3]
        manager.jobs.put(first)
        manager.jobs.put(second)
        run_jobs(manager)
        assert manager._cut_roofs()
        assert on_show(manager) == 1

    def test_a_failed_cut_is_for_its_volume_only(self):
        '''a finer tile whose cut of one volume failed leaves the coarse
        tile to draw that volume's top over it, not the other's; and a later
        good cut of the other does not forget the failure'''
        from MAVProxy.modules.mavproxy_map3d import terrain
        other = ('w', 300.0, tuple((e + 100.0, n) for (e, n) in AROUND),
                 (0.0, 1.0, 0.0), 0.3)
        coarse = tile(size=0.04)
        fine = tile(lon0=HOME[1] + 0.01)
        manager = roof_manager({(11, 0, 0): coarse, (12, 1, 1): fine})
        manager.set_overlays([self.OVERLAY])
        manager._cut_roofs()
        real = terrain.cut_roofs

        def fail_fine(geometry, wanted, alive=None):
            if geometry is fine.cut_geo:
                raise RuntimeError("no")
            return real(geometry, wanted, alive)
        try:
            terrain.cut_roofs = fail_fine
            run_jobs(manager)
        finally:
            terrain.cut_roofs = real
        manager._cut_roofs()
        run_jobs(manager)
        manager._cut_roofs()
        manager.set_overlays([self.OVERLAY, other])
        manager._cut_roofs()
        run_jobs(manager)
        assert manager._cut_roofs()
        loop = manager.overlays[0][2]
        assert fine.failed_loops == {loop}
        assert coarse.cuts[loop][0] == ()
        assert coarse.cuts[other[2]][0] == (fine.extent,)
        assert len(fine.overlay_actors) == 1

    def test_paged_out_with_a_result_on_its_way(self):
        '''the only cut waiting is dropped when its tile pages out, and
        another arrives before the next look: it waits its full time'''
        from MAVProxy.modules.mavproxy_map3d import terrain
        manager = roof_manager({(12, 0, 0): tile(),
                                (12, 0, 1): tile(lat0=HOME[0] + 0.02),
                                (12, 0, 2): tile(lat0=HOME[0] - 0.02)})
        manager.set_overlays([self.OVERLAY])
        manager._cut_roofs()
        run_jobs(manager, keep=[(12, 0, 1), (12, 0, 2)])
        assert not manager._cut_roofs()
        manager.roofs_since -= terrain.ROOF_SETTLE
        manager._page_out((12, 0, 0))
        run_jobs(manager, keep=[(12, 0, 2)])
        assert not manager._cut_roofs()
        assert on_show(manager) == 0

    def test_retiring_tops_keep_their_heights(self):
        '''two volumes over one footprint, at different heights: the tops of
        a tile paged out keep to theirs when the volumes change'''
        low = ('low', 120.0, AROUND, (1.0, 0.0, 1.0), 0.3)
        high = ('high', 300.0, AROUND, (0.0, 1.0, 0.0), 0.3)
        coarse = tile(size=0.04)
        manager = roof_manager({(11, 0, 0): coarse,
                                (12, 1, 1): tile(lon0=HOME[1] + 0.01)})
        manager.set_overlays([low, high])
        self.shown(manager)
        manager._page_out((12, 1, 1))
        manager.set_overlays([low[:4] + (0.5,), high[:4] + (0.5,)])
        heights = sorted(actor.GetPosition()[2]
                         for (_, _, actor) in manager.retiring)
        assert heights == [120.0, 300.0]

    def test_retiring_top_of_a_hidden_volume(self):
        '''two volumes over one footprint, and one hidden: its top of a
        tile paged out is taken down, not given to the other'''
        low = ('low', 120.0, AROUND, (1.0, 0.0, 1.0), 0.3)
        high = ('high', 300.0, AROUND, (0.0, 1.0, 0.0), 0.3)
        manager = roof_manager({(11, 0, 0): tile(size=0.04),
                                (12, 1, 1): tile(lon0=HOME[1] + 0.01)})
        manager.set_overlays([low, high])
        self.shown(manager)
        manager._page_out((12, 1, 1))
        manager.set_overlays([low])
        [(_, overlay, actor)] = manager.retiring
        assert overlay[0] == 'low'
        assert actor.GetPosition()[2] == 120.0
        # a ceiling changed still finds its top
        manager.set_overlays([('low', 150.0, AROUND, (1.0, 0.0, 1.0), 0.3)])
        [(_, _, actor)] = manager.retiring
        assert actor.GetPosition()[2] == 150.0

    def test_tiles_come_and_go_while_a_cut_waits(self):
        '''a cut made for a finer tile which has gone again is not put up:
        the coarse tile keeps its whole top'''
        coarse = tile(size=0.04)
        manager = roof_manager({(11, 0, 0): coarse,
                                (12, 0, 0): tile(lat0=HOME[0] + 0.03)})
        manager.set_overlays([self.OVERLAY])
        self.shown(manager)
        [whole] = coarse.overlay_actors
        area = footprint(whole.GetMapper().GetInput())
        # a finer tile arrives over it: the coarse tile is cut back, and
        # the cut waits for the finer tile's own
        manager.tiles[(12, 1, 1)] = tile(lon0=HOME[1] + 0.01)
        manager._overlay_all()
        manager._cut_roofs()
        run_jobs(manager, keep=[(12, 1, 1)])
        assert not manager._cut_roofs()
        # and goes again before that is back
        manager._page_out((12, 1, 1))
        manager._overlay_all()
        manager._cut_roofs()
        run_jobs(manager)
        manager._cut_roofs()
        [actor] = coarse.overlay_actors
        assert footprint(actor.GetMapper().GetInput()) == pytest.approx(area)

    def test_one_failed_cut_in_a_job(self, monkeypatch):
        '''one loop's cut failing leaves the others in the job cut'''
        from MAVProxy.modules.mavproxy_map3d import terrain
        other = ('w', 300.0, tuple((e + 100.0, n) for (e, n) in AROUND),
                 (0.0, 1.0, 0.0), 0.3)
        manager = roof_manager({(12, 0, 0): tile()})
        manager.set_overlays([self.OVERLAY, other])
        bad = manager.overlays[0][2]
        real = terrain.cut_to_loop

        def fail_one(geometry, loop, alive=None):
            if loop == bad:
                raise RuntimeError("no")
            return real(geometry, loop, alive)
        monkeypatch.setattr(terrain, 'cut_to_loop', fail_one)
        self.shown(manager)
        t = manager.tiles[(12, 0, 0)]
        assert t.failed_loops == {bad}
        assert [o[0] for o in t.overlays_shown] == ['w']

    def test_a_dropped_cut_takes_its_failure_with_it(self):
        '''a waiting cut which failed, dropped as the finer tiles it was
        cut for went again, leaves the tile's cut made again: not marked
        failed beside the good one it holds'''
        from MAVProxy.modules.mavproxy_map3d import terrain
        top = tile(size=0.08)
        mid = tile(size=0.04)
        manager = roof_manager({(10, 0, 0): top, (11, 0, 0): mid})
        manager.set_overlays([self.OVERLAY])
        self.shown(manager)
        loop = manager.overlays[0][2]
        # a finer tile arrives over mid, whose cut for it fails, and waits
        # for the finer tile's own
        manager.tiles[(12, 1, 1)] = tile(lon0=HOME[1] + 0.01)
        manager._overlay_all()
        manager._cut_roofs()
        real = terrain.cut_roofs

        def fail_mid(geometry, wanted, alive=None):
            if geometry is mid.cut_geo:
                raise RuntimeError("no")
            return real(geometry, wanted, alive)
        try:
            terrain.cut_roofs = fail_mid
            run_jobs(manager, keep=[(12, 1, 1)])
        finally:
            terrain.cut_roofs = real
        assert mid.failed_loops == {loop}
        # and the finer tile goes again before its cut is back
        manager._page_out((12, 1, 1))
        manager._overlay_all()
        manager._cut_roofs()
        run_jobs(manager)
        manager._cut_roofs()
        run_jobs(manager)
        manager._cut_roofs()
        assert mid.failed_loops == set()
        assert top.cuts[loop][0] == (mid.extent,)

    def test_cleared_volumes_let_their_cuts_go(self):
        manager = roof_manager({(12, 0, 0): tile()})
        manager.set_overlays([self.OVERLAY])
        self.shown(manager)
        t = manager.tiles[(12, 0, 0)]
        assert t.cuts and t.cut_geo is not None
        manager.set_overlays([])
        assert (t.cuts, t.cut_geo) == ({}, None)

    def test_a_dropped_cut_keeps_the_good_one_on_show(self):
        '''a waiting cut dropped as the finer tile it was cut for went
        again leaves the good cut the top on show is drawn from: restyled
        before the next cut is back, the top stays up'''
        coarse = tile(size=0.04)
        manager = roof_manager({(11, 0, 0): coarse})
        manager.set_overlays([self.OVERLAY])
        self.shown(manager)
        loop = manager.overlays[0][2]
        manager.tiles[(12, 1, 1)] = tile(lon0=HOME[1] + 0.01)
        manager._overlay_all()
        manager._cut_roofs()
        run_jobs(manager, keep=[(12, 1, 1)])
        manager._page_out((12, 1, 1))
        manager._overlay_all()
        manager._cut_roofs()
        assert coarse.cuts[loop][1] is not None
        manager.set_overlays([self.OVERLAY[:4] + (0.5,)])
        assert len(coarse.overlay_actors) == 1

    def test_hidden_with_a_failed_cut_waiting(self):
        '''the only volume over a tile hidden while the tile's failed cut
        waits, and shown again: its top is cut again, not left marked
        failed beside the good cut held'''
        from MAVProxy.modules.mavproxy_map3d import terrain
        top = tile(size=0.08)
        mid = tile(size=0.04)
        far = ('far', 300.0, tuple((e + 50000.0, n) for (e, n) in AROUND),
               (0.0, 1.0, 0.0), 0.3)
        manager = roof_manager({(10, 0, 0): top, (11, 0, 0): mid})
        manager.set_overlays([self.OVERLAY, far])
        self.shown(manager)
        loop = manager.overlays[0][2]
        manager.tiles[(12, 1, 1)] = tile(lon0=HOME[1] + 0.01)
        manager._overlay_all()
        manager._cut_roofs()
        real = terrain.cut_roofs

        def fail_mid(geometry, wanted, alive=None):
            if geometry is mid.cut_geo:
                raise RuntimeError("no")
            return real(geometry, wanted, alive)
        try:
            terrain.cut_roofs = fail_mid
            run_jobs(manager, keep=[(12, 1, 1)])
        finally:
            terrain.cut_roofs = real
        assert mid.failed_loops == {loop}
        # hidden, and the finer tile goes meanwhile: the cut mid holds suits
        # the tiles again
        manager.set_overlays([far])
        manager._cut_roofs()
        manager._page_out((12, 1, 1))
        manager.set_overlays([self.OVERLAY, far])
        for _ in range(3):
            manager._cut_roofs()
            run_jobs(manager)
        manager._cut_roofs()
        assert mid.failed_loops == set()
        assert top.cuts[loop][0] == (mid.extent,)

    def test_a_failed_recut_keeps_the_surface_on_show(self):
        '''a recut which fails, dropped as the finer tile it was cut for
        goes again, leaves the good surface the top on show is drawn from,
        marked to be cut again'''
        from MAVProxy.modules.mavproxy_map3d import terrain
        coarse = tile(size=0.04)
        manager = roof_manager({(11, 0, 0): coarse})
        manager.set_overlays([self.OVERLAY])
        self.shown(manager)
        loop = manager.overlays[0][2]
        manager.tiles[(12, 1, 1)] = tile(lon0=HOME[1] + 0.01)
        manager._overlay_all()
        manager._cut_roofs()
        real = terrain.cut_roofs

        def fail_coarse(geometry, wanted, alive=None):
            if geometry is coarse.cut_geo:
                raise RuntimeError("no")
            return real(geometry, wanted, alive)
        try:
            terrain.cut_roofs = fail_coarse
            run_jobs(manager, keep=[(12, 1, 1)])
        finally:
            terrain.cut_roofs = real
        manager._page_out((12, 1, 1))
        manager._overlay_all()
        manager._cut_roofs()
        assert coarse.cuts[loop][1] is not None
        manager.set_overlays([self.OVERLAY[:4] + (0.5,)])
        assert len(coarse.overlay_actors) == 1
        for _ in range(3):
            manager._cut_roofs()
            run_jobs(manager)
        manager._cut_roofs()
        assert coarse.cuts[loop][0] == ()
        assert coarse.failed_loops == set()

    def test_cleared_volumes_take_their_cuts_off_the_queue(self):
        manager = roof_manager({(12, 0, 0): tile()})
        manager.set_overlays([self.OVERLAY])
        manager._cut_roofs()
        assert any(job[0] == "overlay" for job in manager.jobs.queue)
        manager.set_overlays([])
        assert not any(job[0] == "overlay" for job in manager.jobs.queue)

    def test_hiding_a_volume_takes_its_cut_off_the_queue(self):
        '''a cut not yet begun of a volume hidden while another is shown is
        not made; the tile is cut again for what is wanted now'''
        manager = roof_manager({(12, 0, 0): tile()})
        other = ('w', 60.0, tuple((e / 2, n / 2) for (e, n) in AROUND),
                 (0.0, 1.0, 0.0), 0.3)
        manager.set_overlays([self.OVERLAY, other])
        manager._cut_roofs()
        assert manager.jobs.qsize() == 1
        manager.set_overlays([other])
        manager._cut_roofs()
        [job] = list(manager.jobs.queue)
        loops = [loop for (loop, _) in job[2][2]]
        assert loops == [other[2]]

    def test_hiding_a_volume_stops_its_cut_being_made(self):
        '''a cut a worker has begun, of a volume hidden while another is
        shown, is given up, and the tile cut again with a copy of its
        own'''
        manager = roof_manager({(12, 0, 0): tile()})
        other = ('w', 60.0, tuple((e / 2, n / 2) for (e, n) in AROUND),
                 (0.0, 1.0, 0.0), 0.3)
        manager.set_overlays([self.OVERLAY, other])
        manager._cut_roofs()
        # a worker has it in hand
        old = manager.jobs.get_nowait()
        (_, number, _, geometry) = old[2]
        manager.set_overlays([other])
        assert number not in manager.roof_jobs_live
        manager._cut_roofs()
        [new] = list(manager.jobs.queue)
        assert [loop for (loop, _) in new[2][2]] == [other[2]]
        assert new[2][3] is not geometry

    def test_paging_out_takes_its_cut_off_the_queue(self):
        manager = roof_manager({(12, 0, 0): tile()})
        manager.set_overlays([self.OVERLAY])
        manager._cut_roofs()
        assert any(job[0] == "overlay" for job in manager.jobs.queue)
        manager._page_out((12, 0, 0))
        assert not any(job[0] == "overlay" for job in manager.jobs.queue)

    def test_ground_on_the_antimeridian(self):
        '''a point on the antimeridian finds the tile whose western edge
        it is'''
        manager = roof_manager({(12, 0, 0): tile(lon0=-179.99)})
        (manager.lat0, manager.lon0) = HOME[:2]
        (manager.mesh_revision, manager.tiles_by_detail) = (0, ([], -1))
        assert manager.height_at(HOME[0], 180.0) == pytest.approx(650.0)
        assert manager.height_at(HOME[0], -180.0) == pytest.approx(650.0)


def kml_module():
    '''the kmlread module, with no 2D map to draw on'''
    pytest.importorskip("lxml")
    pytest.importorskip("wx")
    from MAVProxy.modules import mavproxy_kmlread
    module = mavproxy_kmlread.KmlReadModule.__new__(
        mavproxy_kmlread.KmlReadModule)
    for (name, value) in (('allayers', []), ('curlayers', []),
                          ('alltextlayers', []), ('curtextlayers', []),
                          ('map_objects', {}), ('counter', 0),
                          ('last_change', 0), ('snap_points', []),
                          ('menu_needs_refreshing', False)):
        setattr(module, name, value)
    module.kml_settings = mavproxy_kmlread.make_settings()
    module.add_object_to_maps = lambda obj: None
    module.remove_object_from_maps = lambda obj: None
    return module


class TestFromKmlModule(object):
    '''"kml load" puts the polygons on the 2D map, and after "kml set
    volumes 1" the 3D map draws those which say how high they go as
    volumes'''
    def recording_map(self, pushed):
        from types import SimpleNamespace
        return SimpleNamespace(
            is_alive=lambda: True, set_fpv_fov=lambda fov: None,
            set_mission_arrows=lambda enable: None,
            set_mission_labels=lambda enable: None,
            set_mission_label_size=lambda size: None,
            set_trail_ribbon=lambda enable, width: None,
            set_trail_length=lambda seconds: None,
            set_mission_style=lambda style: None,
            set_render_settings=lambda *args: None,
            set_kml=lambda features: pushed.append(('kml', features)),
            set_volumes=lambda *args: pushed.append(('volumes',) + args))

    def sent(self, pushed, kind):
        return [p for p in pushed if p[0] == kind][-1][1:]

    def mirroring(self, map3d_module, kml, pushed, volumes=True):
        '''the map3d module, with the kmlread module to mirror'''
        module = map3d_module(self.recording_map(pushed))
        module.mpstate.module = (lambda name:
                                 kml if name == 'kmlread' else None)
        kml.kml_settings.volumes = volumes
        return module

    def test_off_by_default(self, map3d_module, kml_file):
        '''until asked for, they are lines as they always were'''
        kml = kml_module()
        kml.loadkml(kml_file)
        pushed = []
        module = map3d_module(self.recording_map(pushed))
        assert kml.kml_settings.volumes is False
        module.send_kml(kml)
        assert self.sent(pushed, 'volumes')[0] == []
        assert len(self.sent(pushed, 'kml')[0]) == 8

    def test_turned_on_and_off(self, map3d_module, kml_file):
        kml = kml_module()
        kml.loadkml(kml_file)
        pushed = []
        module = self.mirroring(map3d_module, kml, pushed, volumes=False)
        module.send_kml(kml)
        kml.cmd_param(['set', 'volumes', '1'])
        # which the 3D map notices, and draws the KML again
        assert module._kml_state(kml) != module.kml_change_state
        module.send_kml(kml)
        assert len(self.sent(pushed, 'volumes')[0]) == 5
        assert len(self.sent(pushed, 'kml')[0]) == 3
        kml.cmd_param(['set', 'volumes', '0'])
        module.send_kml(kml)
        assert self.sent(pushed, 'volumes')[0] == []
        assert len(self.sent(pushed, 'kml')[0]) == 8

    def test_setting_unchanged(self, capsys):
        '''showing the settings, or setting one to what it was, does not
        have the maps draw the KML again'''
        kml = kml_module()
        before = kml.last_change
        kml.cmd_param(['set'])
        kml.cmd_param(['set', 'volumes'])
        kml.cmd_param(['set', 'volumes', '0'])
        assert kml.last_change == before
        kml.cmd_param(['set', 'volumes', '1'])
        assert kml.last_change == before + 1

    def test_volumes_and_lines(self, map3d_module, kml_file):
        kml = kml_module()
        kml.loadkml(kml_file)
        pushed = []
        module = self.mirroring(map3d_module, kml, pushed)
        module.send_kml(kml)
        (volumes, opacity, labels) = self.sent(pushed, 'volumes')
        assert sorted(v.name for v in volumes) == [
            '400ft AGL Altitude Limited Area', 'Altitude Limit - 3900 ft AMSL',
            'Altitude Limit - 4900 ft AMSL', "Bull's Head NFZ", 'Mast']
        assert (opacity, labels) == (0.25, True)
        # the rest are lines, as before, and the volumes are not
        (features,) = self.sent(pushed, 'kml')
        lines = sorted(key.split(':', 1)[1].rsplit('-', 1)[0]
                       for (key, _, _, _) in features)
        assert lines == ['Flight Geography', 'Hut NFZ_grb_0', 'Route']

    def test_follows_toggle_and_clear(self, map3d_module, kml_file):
        kml = kml_module()
        kml.loadkml(kml_file)
        pushed = []
        module = self.mirroring(map3d_module, kml, pushed)
        module.send_kml(kml)
        layer = [name for name in kml.curlayers if name.startswith('Mast')][0]
        kml.togglekml(layer)
        module.send_kml(kml)
        (volumes, _, _) = self.sent(pushed, 'volumes')
        assert 'Mast' not in [v.name for v in volumes]
        assert len(volumes) == 4
        kml.clearkml()
        module.send_kml(kml)
        assert self.sent(pushed, 'volumes')[0] == []

    def test_settings_go_to_the_view(self, map3d_module, kml_file):
        kml = kml_module()
        kml.loadkml(kml_file)
        pushed = []
        module = self.mirroring(map3d_module, kml, pushed)
        module.send_kml(kml)
        module.cmd_map3d(['set', 'volumeopacity', '0.5'])
        module.cmd_map3d(['set', 'volumelabels', '0'])
        (volumes, opacity, labels) = self.sent(pushed, 'volumes')
        assert len(volumes) == 5
        assert (opacity, labels) == (0.5, False)

    def test_view_draws_them(self, map3d_frame):
        (viewer, frame) = connect(map3d_frame)
        viewer.set_volumes([volume('low', 'agl', 120.0)], 0.25)
        deliver(viewer, frame)
        # the terrain draws the top of a volume above it
        [(key, agl, loop, colour, opacity)] = frame.terrain.overlays
        assert (agl, opacity) == (120.0, 0.25)
        assert frame.elements.actors['volumes']


def connect(map3d_frame):
    '''a Map3D with plain queues, and the frame at the other end of them'''
    import queue
    from types import SimpleNamespace
    from MAVProxy.modules.mavproxy_map3d.map3d import Map3D
    viewer = Map3D.__new__(Map3D)
    viewer.child = SimpleNamespace(is_alive=lambda: True)
    viewer.object_queue = queue.Queue()
    viewer.event_queue = queue.Queue()
    viewer._origin_set = True
    return (viewer, map3d_frame(elements(), state=viewer))


def deliver(viewer, frame):
    '''the view takes everything it has been sent'''
    import queue
    from MAVProxy.modules.mavproxy_map3d.map3d_ui import Map3DFrame
    while True:
        try:
            msg = viewer.object_queue.get_nowait()
        except queue.Empty:
            return
        Map3DFrame.handle(frame, msg)


def test_label_point():
    '''a label goes at the mean of the corners, or inside a concave
    volume where that is outside it'''
    pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d.elements import _label_point
    square = [(0.0, 0.0), (0.0, 2.0), (2.0, 2.0), (2.0, 0.0)]
    assert _label_point(square) == pytest.approx((1.0, 1.0))
    ell = [(0.0, 0.0), (0.0, 3.0), (1.0, 3.0), (1.0, 1.0), (3.0, 1.0),
           (3.0, 0.0)]
    # across its widest part, midway between corners
    assert _label_point(ell) == pytest.approx((0.5, 1.5))
    # its middle on the inner corner of an L, which is on its edge, with
    # the notch to the north and to the south
    corner = [(0.0, 0.0), (0.0, 2.0), (1.0, 2.0), (1.0, 1.0), (2.0, 1.0),
              (2.0, 0.0)]
    assert _label_point(corner) == pytest.approx((0.5, 1.0))
    south = [(0.0, 0.0), (0.0, 1.0), (1.0, 1.0), (1.0, 2.0), (2.0, 2.0),
             (2.0, 0.0)]
    assert _label_point(south) == pytest.approx((1.5, 1.0))
    # the mean of an L's corners rounded to just inside it, past its inner
    # corner
    rounded = [(-35.3 + lat * 0.02, 148.9 + lon * 0.02)
               for (lat, lon) in corner]
    assert _label_point(rounded) == pytest.approx((-35.29, 148.92))
    # across the antimeridian
    seam = [(0.0, 179.0), (0.0, -179.0), (2.0, -179.0), (2.0, 179.0)]
    (lat, lon) = _label_point(seam)
    assert lat == pytest.approx(1.0)
    assert abs(lon) == pytest.approx(180.0)


def test_label_point_is_kept():
    '''a ring's label point is worked out once'''
    pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d import elements
    ring = [(0.0, 0.0), (0.0, 2.0), (1.0, 2.0), (1.0, 1.0), (2.0, 1.0),
            (2.0, 0.0)]
    elements._label_point(ring)
    hits = elements._ring_label_point.cache_info().hits
    assert elements._label_point(list(ring)) == elements._label_point(ring)
    assert elements._ring_label_point.cache_info().hits == hits + 2


def test_label_point_on_a_detailed_ring():
    '''a ring of thousands of corners, with its mean outside it, has its
    label looked for along some of its latitudes, and inside it'''
    import math
    pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d import elements
    # a C, open to the east
    ring = []
    for i in range(3000):
        angle = math.radians(30.0 + 300.0 * i / 2999)
        ring.append((math.sin(angle), math.cos(angle)))
    for i in range(3000):
        angle = math.radians(330.0 - 300.0 * i / 2999)
        ring.append((0.5 * math.sin(angle), 0.5 * math.cos(angle)))
    (lat, lon) = elements._label_point(ring)
    assert 0.5 < math.hypot(lat, lon) < 1.0
    info = elements._ring_label_point.cache_info()
    assert info.currsize <= info.maxsize


def test_see_through_peels_one_layer_at_a_time(monkeypatch):
    '''the renderer peels the see-through surfaces one layer at a time, as
    VTK's dual depth peeling loses some, and with no multisampling'''
    vtk = pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d import elements as elements_module
    monkeypatch.delenv('VTK_USE_LEGACY_DEPTH_PEELING', raising=False)
    (window, renderer) = (vtk.vtkRenderWindow(), vtk.vtkRenderer())
    elements_module.see_through(window, renderer)
    assert os.environ['VTK_USE_LEGACY_DEPTH_PEELING'] == '1'
    assert renderer.GetUseDepthPeeling()
    assert renderer.GetUseFXAA()
    assert window.GetMultiSamples() == 0


PEEL_SCENE = '''
import math, sys
import numpy as np
import vtk
from vtk.util.numpy_support import vtk_to_numpy
from MAVProxy.modules.mavproxy_map3d import camera, elements
from MAVProxy.modules.mavproxy_map3d.volumes import Volume
(lat0, lon0, size) = (-35.3, 149.0, 400.0)
d = size / 2 / 111320.0
dl = d / math.cos(math.radians(lat0))
ring = [(lat0 - d, lon0 - dl), (lat0 - d, lon0 + dl), (lat0 + d, lon0 + dl),
        (lat0 + d, lon0 - dl)]
ren = vtk.vtkRenderer()
win = vtk.vtkRenderWindow()
win.SetOffScreenRendering(1)
win.SetSize(700, 450)
win.AddRenderer(ren)
elements.see_through(win, ren)
# the ground, flat
plane = vtk.vtkPlaneSource()
plane.SetOrigin(-5000, -5000, 600)
plane.SetPoint1(5000, -5000, 600)
plane.SetPoint2(-5000, 5000, 600)
mapper = vtk.vtkPolyDataMapper()
mapper.SetInputConnection(plane.GetOutputPort())
ground = vtk.vtkActor()
ground.SetMapper(mapper)
ren.AddActor(ground)
em = elements.ElementManager(ren, lat0, lon0, 1.0)
em.set_terrain_height(lambda lat, lon: 600.0)
em.set_terrain_floor(lambda s, w, n, e: 600.0)
em.set_home(600.0)
em.set_volumes([Volume('v', ring, 750.0, 'amsl', (1.0, 0.55, 0.1))], 0.3,
               labels=False)
# a label inside the volume, seen through its wall
label = vtk.vtkBillboardTextActor3D()
label.SetInput("WP 3")
label.SetPosition(0, 0, 680)
label.GetTextProperty().SetFontSize(28)
ren.AddActor(label)


def grab():
    ren.ResetCameraClippingRange()
    win.Render()
    w2i = vtk.vtkWindowToImageFilter()
    w2i.SetInput(win)
    w2i.ReadFrontBufferOff()
    w2i.Update()
    scalars = w2i.GetOutput().GetPointData().GetScalars()
    return vtk_to_numpy(scalars)[:, :3].astype(int)


changed = []
for yaw in (0.0, 5.0, 90.0):
    camera.TerrainCamera(ren.GetActiveCamera(), focal=(0, 0, 660),
                         dist=3 * size, yaw=yaw, pitch=10.0)
    label.SetVisibility(True)
    shown = grab()
    label.SetVisibility(False)
    hidden = grab()
    changed.append(int(np.sum(np.abs(shown - hidden).max(axis=1) > 8)))
print("CHANGED", " ".join(str(c) for c in changed))
'''


def test_see_through_hides_nothing_behind():
    '''a label inside a small volume, seen square-on through its wall,
    is drawn: VTK 9.6's dual depth peeling left it out.  Drawn offscreen in
    a process of its own, and skipped where that cannot be done'''
    import subprocess
    import sys
    pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    pytest.importorskip("numpy")
    environ = dict(os.environ)
    environ.pop('VTK_USE_LEGACY_DEPTH_PEELING', None)
    environ['PYTHONPATH'] = os.pathsep.join(
        [os.path.dirname(os.path.dirname(os.path.abspath(__file__)))] +
        [p for p in [environ.get('PYTHONPATH')] if p])
    try:
        run = subprocess.run([sys.executable, '-c', PEEL_SCENE], env=environ,
                             capture_output=True, text=True, timeout=120)
    except subprocess.TimeoutExpired:
        pytest.skip("offscreen rendering took too long")
    lines = [line for line in run.stdout.splitlines()
             if line.startswith("CHANGED ")]
    if run.returncode != 0 or not lines:
        pytest.skip("no offscreen rendering here: %s" % run.stderr[-300:])
    changed = [int(c) for c in lines[0].split()[1:]]
    assert min(changed) > 300, changed


def test_volume_caches_cleared_with_the_volumes():
    '''what was worked out for the volumes, which may be large, is let go
    once there are none'''
    em = elements(terrain=lambda lat, lon: 650.0)
    from MAVProxy.modules.mavproxy_map3d import elements as elements_module
    em.set_volumes([volume('step', 'amsl', 1189.0)])
    assert elements_module._ring_label_point.cache_info().currsize > 0
    assert elements_module._lid_triangles.cache_info().currsize > 0
    em.set_volumes([])
    assert elements_module._ring_label_point.cache_info().currsize == 0
    assert elements_module._lid_triangles.cache_info().currsize == 0


def test_cuts_wanted_once_per_loop():
    '''a loop several overlays share is wanted cut once, and one already
    cut for the same covers not at all'''
    pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d import terrain
    tile = terrain.Tile.__new__(terrain.Tile)
    (a, b, c) = (((0, 0), (1, 0), (0, 1)), ((0, 0), (2, 0), (0, 2)),
                 ((0, 0), (3, 0), (0, 3)))
    tile.cuts = {c: ('covers', 'cut')}
    overlays = [(None, None, loop, None, None) for loop in (a, b, a, c, b)]
    assert tile.cuts_wanted(overlays, lambda loop: 'covers') == (
        (a, 'covers'), (b, 'covers'))


def test_volume_refresh_is_not_put_off_for_ever():
    '''terrain arriving all the time does not keep putting the volumes'
    refresh off'''
    from types import SimpleNamespace
    pytest.importorskip("wx")
    pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d.map3d_ui import Map3DFrame
    frame = SimpleNamespace(elements=object(), volumes=['v'],
                            volume_refresh_due=None, kml_features=['f'],
                            kml_refresh_due=None)
    for (schedule, attr) in ((Map3DFrame.schedule_volume_refresh,
                              'volume_refresh_due'),
                             (Map3DFrame.schedule_kml_refresh,
                              'kml_refresh_due')):
        schedule(frame)
        due = getattr(frame, attr)
        assert due is not None
        schedule(frame)
        assert getattr(frame, attr) == due


def test_refresh_waits_for_the_camera():
    '''the volumes' and lines' refresh waits while the camera moves, for a
    while'''
    pytest.importorskip("wx")
    pytest.importorskip("vtk")
    pytest.importorskip("quantized_mesh_tile")
    from MAVProxy.modules.mavproxy_map3d import map3d_ui
    now = map3d_ui.time.monotonic()
    ready = map3d_ui.refresh_ready
    assert ready(now - 0.1, interacting=False)
    assert not ready(now - 0.1, interacting=True)
    assert ready(now - map3d_ui.REFRESH_HOLD_MAX - 0.1, interacting=True)
    assert not ready(None, interacting=False)


def test_kml_lines_follow_the_terrain_as_it_changes():
    '''the heights of KML lines are looked up again once the terrain
    changes, rather than kept from the first tile loaded'''
    ground = {'z': 650.0}
    em = elements(terrain=lambda lat, lon: ground['z'])
    em.set_kml([('k', SQUARE, (1.0, 0.0, 0.0), 2.0)])
    low = min(p[2] for p in em.kml_geometry[0][1])
    ground['z'] = 900.0
    em.forget_kml_heights()
    em.refresh_kml()
    assert min(p[2] for p in em.kml_geometry[0][1]) == pytest.approx(
        low + 250.0)
