'''colours read from a KML file'''

from MAVProxy.modules.lib import kmlread

KML = '''<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2" xmlns:gx="http://www.google.com/kml/ext/2.2">
<Document>
  <gx:CascadingStyle kml:id="__managed_style_red" xmlns:kml="http://www.opengis.net/kml/2.2">
    <Style><LineStyle><color>ff0000ff</color></LineStyle></Style>
  </gx:CascadingStyle>
  <StyleMap id="red_map">
    <Pair><key>normal</key><styleUrl>#__managed_style_red</styleUrl></Pair>
  </StyleMap>
  <Placemark>
    <name>red line</name>
    <styleUrl>#red_map</styleUrl>
    <LineString><coordinates>149.1,-35.1,0 149.2,-35.2,0</coordinates></LineString>
  </Placemark>
</Document>
</kml>
'''


def test_line_colour_is_rgb(tmp_path):
    # KML writes colours as aabbggrr, so ff0000ff is opaque red
    path = tmp_path / "red.kml"
    path.write_text(KML)
    kml = kmlread.KMLRead(str(path))
    kml.parse()
    polygons = [kml.readObject(n) for n in kml.placemark_nodes()]
    assert polygons[0].line_colour == (255, 0, 0)


def test_line_colour_in_3d_map(tmp_path):
    # the 3D map draws a KML line in the same colour as the 2D map
    from types import SimpleNamespace
    from MAVProxy.modules.mavproxy_map3d import Map3DModule, make_settings
    path = tmp_path / "red.kml"
    path.write_text(KML)
    kml = kmlread.KMLRead(str(path))
    kml.parse()
    polygon = [kml.readObject(n) for n in kml.placemark_nodes()][0]
    line = SimpleNamespace(points=polygon.vertexes,
                           colour=polygon.line_colour, linewidth=2)
    kml_mod = SimpleNamespace(map_objects={'kml': {'red line': line}})
    sent = []
    module = Map3DModule.__new__(Map3DModule)
    module.map3d_settings = make_settings()
    module.map = SimpleNamespace(set_kml=sent.extend,
                                 set_volumes=lambda *args: None)
    module.send_kml(kml_mod)
    assert sent[0][2] == (1.0, 0.0, 0.0)
