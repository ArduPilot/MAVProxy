#!/usr/bin/env python3

'''
AP_FLAKE8_CLEAN
'''


import lxml.etree as etree
from io import BytesIO as SIO
from zipfile import ZipFile
import html
import pathlib
import re

namespaces = {
    'kml': 'http://www.opengis.net/kml/2.2',
    'gx': 'http://www.google.com/kml/ext/2.2',
}

FEET = 0.3048

# an altitude limit given in a placemark's name: "Altitude Limit - 3900 ft
# AMSL", "400ft AGL Altitude Limited Area", "120 m AGL", "1,200 ft AMSL".
# Thousands may be grouped with commas or with the spaces made for it
# (no-break and thin), and any space may come between the number and its
# unit.  name_ceiling() decides what a match means from what comes before
# it
GROUPING = ',\u00a0\u2009\u202f\'\u2019'
NAME_ALTITUDE = re.compile(
    r'((?:-|\u2212\s*)?)((?:\d{1,3}(?:[' + GROUPING + r']\d{3})+|\d+)(?:\.\d+)?)'
    r'\s*(ft|feet|foot|m|metres|meters)\s*(AMSL|MSL|ASL|AGL)\b',
    re.IGNORECASE)
# a number, then spaces: a number after it may be the rest of the first
AFTER_NUMBER = re.compile(r'\d\s+$')


class Style():
    def __init__(self, id):
        self.id = id
        self.line_colour = None


class StyleMap():
    def __init__(self, id, otherstyle):
        self.id = id
        self.otherstyle = otherstyle


class Polygon():
    def __init__(self, name, latlon, line_colour=None, ceiling=None,
                 folders=()):
        self.name = name
        self.vertexes = latlon
        self.line_colour = line_colour
        # how high the volume the polygon bounds goes, as (metres, 'amsl')
        # or (metres, 'agl'), or None where it does not say
        self.ceiling = ceiling
        # the names of the folders the placemark is in, outermost first
        self.folders = list(folders)


class Point():
    def __init__(self, name, latlon):
        self.name = name
        self.latlon = latlon


def readkmz(filename):
    '''reads in a kmz file and returns xml nodes'''
    xpath = xpath = ".//kml:Placemark"

    tree = etree_for_filepath(filename)

    return tree.findall(xpath, namespaces)


def etree_for_filepath(filename):
    '''reads in a kmz file and returns lxml.etree.ElementTree'''
    # Strip quotation marks if neccessary
    filename.strip('"')
    # Open the zip file (as applicable)
    suffix = pathlib.Path(filename).suffix
    if suffix.lower() == '.kml':
        fo = open(filename, "rb")
        fstring = fo.read()
        fo.close()
    elif suffix.lower() == '.kmz':
        zip = ZipFile(filename)
        fstring = None
        for z in zip.filelist:
            if z.filename[-4:] == '.kml':
                fstring = zip.read(z)
                break
        if fstring is None:
            raise Exception("Could not find kml file in %s" % filename)
    else:
        raise Exception(f"load expects a .kml or .kmz file, got ({suffix}) from ({filename})")

    parser = etree.XMLParser(encoding='utf-8', recover=True)
    return etree.parse(SIO(fstring), parser)


def find_tag(node, tagname):
    for c in node.getchildren():
        if c.tag == "{" + namespaces['kml'] + "}" + tagname:
            return c
    return None


def find_tag_recursive(node, tagname):
    for c in node.getchildren():
        if c.tag == "{" + namespaces['kml'] + "}" + tagname:
            return c
        if hasattr(c, 'getchildren'):
            ret = find_tag_recursive(c, tagname)
            if ret is not None:
                return ret
    return None


# heights in a name in different units which differ by no more than this
# share are one limit, given in both and rounded
SAME_LIMIT = 0.02


def name_ceiling(name):
    '''(metres, 'amsl' or 'agl') for an altitude limit given in a name, or
    None'''
    # some tools escape a name's entities twice over, leaving "&apos;"
    # and the like in it
    name = html.unescape(name or '')
    (found, firsts) = (None, {})
    for match in NAME_ALTITUDE.finditer(name):
        (sign, number, unit, reference) = match.groups()
        before = name[:match.start(1)]
        if sign == '-' and before and (before[-1].isalnum() or
                                       before[-1] == '_'):
            # joined to a word, as in "Area-400ft AGL", a hyphen only
            # separates the two; the Unicode minus is always a sign, and
            # may have spaces after it
            (sign, before) = ('', name[:match.start(2)])
        if not sign and not number_starts(before):
            continue
        value = float(re.sub('[' + GROUPING + ']', '', number))
        if sign:
            value = -value
        feet = unit.lower() in ('ft', 'feet', 'foot')
        if feet:
            value *= FEET
        reference = 'agl' if reference.lower() == 'agl' else 'amsl'
        if reference == 'agl' and value <= 0:
            # at or below the ground is no limit to fly under, as for
            # coordinates
            continue
        # one limit may be given twice, the same, or in both units and so
        # rounded, as "1500 ft AMSL (457 m AMSL)"; two limits, as "1500 ft
        # AMSL to 4500 ft AMSL", leave which is the ceiling not for guessing
        for (other_feet, (other, other_reference)) in firsts.items():
            slack = 0.0 if feet == other_feet else SAME_LIMIT
            if (reference != other_reference or abs(other - value) >
                    slack * max(abs(other), abs(value))):
                return None
        if found is None:
            found = (value, reference)
        # each unit's first, as "5000 ft AMSL (1524 m AMSL) to 1550 m
        # AMSL" has two limits in metres
        firsts.setdefault(feet, (value, reference))
    return found


def number_starts(before):
    '''whether a number with no sign starts after the text before: not in
    the middle of a word or another number, as in "v2.5 m" or "1,2000 ft",
    and not after a number and a space, as in "Zone 3 900 ft AMSL", where
    it may be zone 3 or 3900 ft and so is neither'''
    if not before:
        return True
    last = before[-1]
    if last.isalnum() or last in '_.':
        return False
    if last in GROUPING and len(before) > 1 and before[-2].isdigit():
        return False
    return AFTER_NUMBER.search(before) is None


def kml_tag(node, tag):
    '''whether node is the KML element tag'''
    return node.tag == "{" + namespaces['kml'] + "}" + tag


def polygon_ceiling(coordinates, name):
    '''(metres, 'amsl' or 'agl') for how high the volume a polygon bounds
    goes, or None where it does not say.  coordinates is the element the
    placemark's points were read from: only the outer boundary of a polygon
    with no holes bounds a volume.  Anything else, such as a line, or a
    polygon whose holes the points leave out, has no ceiling.

    The polygon's coordinates give it where they carry an altitude and its
    altitudeMode is absolute (AMSL) or relativeToGround (AGL), as Google
    Earth writes an extruded polygon; one which varies round the polygon is
    taken at its highest.  Otherwise its name may give it'''
    ring = coordinates.getparent()
    boundary = ring.getparent() if ring is not None else None
    polygon = boundary.getparent() if boundary is not None else None
    if (polygon is None or not kml_tag(ring, 'LinearRing') or
            not kml_tag(boundary, 'outerBoundaryIs') or
            not kml_tag(polygon, 'Polygon') or
            find_tag(polygon, 'innerBoundaryIs') is not None):
        return None
    mode = find_tag(polygon, 'altitudeMode')
    if mode is None:
        mode = polygon.find('gx:altitudeMode', namespaces)
    mode = (mode.text or '').strip() if mode is not None else ''
    reference = {'absolute': 'amsl', 'relativeToGround': 'agl'}.get(mode)
    if reference is not None:
        altitudes = []
        for c in (coordinates.text or '').split():
            s = c.split(',')
            if len(s) > 2 and s[2]:
                try:
                    altitudes.append(float(s[2]))
                except ValueError:
                    pass
        if altitudes and max(altitudes) > 0:
            return (max(altitudes), reference)
    return name_ceiling(name)


def folder_names(node):
    '''the names of the folders a node is in, outermost first.  The
    document's own name is left out: it usually names the whole file'''
    names = []
    for ancestor in node.iterancestors():
        if not kml_tag(ancestor, 'Folder'):
            continue
        name = find_tag(ancestor, 'name')
        if name is not None and name.text:
            names.insert(0, name.text.strip())
    return names


def readObject(innode):
    '''reads in a node and returns as a tuple: (type, name, points[])'''
    # get name
    name = find_tag(innode, 'name')
    if name is None:
        return None
    point = find_tag(innode, 'Point')
    if point is not None:
        coordinates = find_tag(point, 'coordinates')
        if coordinates is None:
            return None
        s = coordinates.text.split(',')
        return Point(name.text, (float(s[1]), float(s[0])))

    coordinates = find_tag_recursive(innode, 'coordinates')
    if coordinates is not None:
        latlon = []
        for c in coordinates.text.split():
            s = c.split(',')
            latlon.append((float(s[1]), float(s[0])))

        return Polygon(name.text, latlon,
                       ceiling=polygon_ceiling(coordinates, name.text),
                       folders=folder_names(innode))

    return ('Unknown', None, None)


class KMLRead():
    def __init__(self, filepath):
        self.filepath = filepath

    def placemark_nodes(self):
        return self.tree.findall(".//kml:Placemark", namespaces)

    def readObject(self, innode):
        '''reads in a node and returns as a tuple: (type, name, points[])'''
        # get name
        name = find_tag(innode, 'name')
        if name is None:
            return None
        point = find_tag(innode, 'Point')
        if point is not None:
            coordinates = find_tag(point, 'coordinates')
            if coordinates is None:
                return None
            s = coordinates.text.split(',')
            return Point(name.text, (float(s[1]), float(s[0])))

        coordinates = find_tag_recursive(innode, 'coordinates')
        if coordinates is not None:
            # a Polygon
            latlon = []
            for c in coordinates.text.split():
                s = c.split(',')
                latlon.append((float(s[1]), float(s[0])))

            styleURL = find_tag_recursive(innode, 'styleUrl')
            line_colour = None
            if styleURL is not None:
                styleurl_name = styleURL.text.lstrip('#')
                if styleurl_name in self.stylemap:
                    stylemap = self.stylemap[styleurl_name]
                    otherstyle = stylemap.otherstyle
                    if otherstyle in self.style:
                        style = self.style[otherstyle]
                        line_colour = style.line_colour

            return Polygon(name.text, latlon, line_colour=line_colour,
                           ceiling=polygon_ceiling(coordinates, name.text),
                           folders=folder_names(innode))

        return ('Unknown', None, None)

    def parse(self):
        self.tree = etree_for_filepath(self.filepath)

        # extract styles:
        self.style = {}
        for s in self.tree.findall(".//gx:CascadingStyle", namespaces):
            idname = f"{{{namespaces['kml']}}}id"
            _id = s.get(idname)
            style = Style(_id)
            self.style[_id] = style
            line_style = find_tag_recursive(s, 'LineStyle')
            if line_style is None:
                continue
            colour = find_tag_recursive(line_style, 'color')
            # KML colours are written aabbggrr
            g = re.match("(?P<alpha>..)(?P<b>..)(?P<g>..)(?P<r>..)", colour.text)
            if g is None:
                continue
            style.line_colour = (
                int(g.group("r"), 16),
                int(g.group("g"), 16),
                int(g.group("b"), 16)
            )

        # extract stylemaps:
        self.stylemap = {}
        for s in self.tree.findall(".//kml:StyleMap", namespaces):
            _id = s.get("id")
            styleurl_obj = None
            for pair in s.getchildren():
                if pair is None:
                    continue
                if find_tag_recursive(pair, "key").text == "normal":
                    styleurl_obj = find_tag_recursive(pair, "styleUrl")
                    if styleurl_obj is not None:
                        break
                    break

            if styleurl_obj is None:
                continue
            stylemap = StyleMap(_id, styleurl_obj.text.lstrip('#'))
            self.stylemap[_id] = stylemap


if __name__ == '__main__':
    import sys

    kml = KMLRead(sys.argv[1])
    kml.parse()

    for n in kml.placemark_nodes():
        obj = kml.readObject(n)
        if obj is None:
            continue

#    for n in readkmz(sys.argv[1]):
#        print(readObject(n))
