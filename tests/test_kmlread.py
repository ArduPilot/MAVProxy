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
