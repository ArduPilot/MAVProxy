'''
Flight volumes for the 3D map, from the polygons the kmlread module has
loaded.

An operating area's volumes are polygons with a ceiling: an altitude limit
above mean sea level, or a height above the terrain.  lib/kmlread reads a
polygon's ceiling from its coordinates or its name; a polygon with none is
drawn as the 2D map draws it, as a line, and is not a volume.

Volumes are coloured for the 3D view rather than as the 2D map colours the
polygons: the AMSL ceilings take a few colours in turn by height, so
neighbouring steps of an operating area can be told apart, ceilings above
the terrain are pink and no-fly zones red.

This module does not import VTK: the parent process works out the volumes
and sends them to the viewer.

AP_FLAKE8_CLEAN
'''

import collections
import html
import math

# name: the placemark's name.  ring: [(lat, lon), ...], without the first
# point repeated at the end.  ceiling: metres, above whatever reference says,
# 'amsl' or 'agl'.  colour: RGB floats
Volume = collections.namedtuple('Volume', 'name ring ceiling reference colour')

NFZ_COLOUR = (1.0, 0.15, 0.15)
AGL_COLOUR = (1.0, 0.35, 0.85)
# AMSL ceilings, lowest first, so the most restrictive is the warmest
AMSL_COLOURS = ((1.0, 0.55, 0.1), (1.0, 0.9, 0.2), (0.35, 0.9, 0.35),
                (0.25, 0.75, 1.0), (0.6, 0.5, 1.0))
# what a no-fly zone's name, or the name of a folder it is in, says
NFZ_WORDS = ('nfz', 'no fly', 'no-fly')


def is_nfz(name, folders=()):
    description = ' / '.join(list(folders) + [name]).lower()
    return any(word in description for word in NFZ_WORDS)


def make_volumes(polygons):
    '''Volumes for polygons: (name, folders, [(lat, lon), ...], ceiling) for
    each, ceiling being (metres, 'amsl' or 'agl') as lib/kmlread reads it'''
    found = []
    for (name, folders, points, ceiling) in polygons:
        ring = [tuple(p) for p in points]
        if len(ring) > 1 and ring[0] == ring[-1]:
            ring = ring[:-1]
        if len(ring) < 3 or ceiling is None:
            continue
        (value, reference) = ceiling
        if reference not in ('amsl', 'agl'):
            continue
        # a coordinate of nan or inf, or far off the earth, which a corrupt
        # KML file can hold, would break the cutting and drawing of the
        # volume
        if not (math.isfinite(value) and
                all(math.isfinite(lat) and math.isfinite(lon) and
                    abs(lat) <= 90.0 and abs(lon) <= 360.0
                    for (lat, lon) in ring)):
            continue
        # some tools escape a name's entities twice over
        name = html.unescape(name or '')
        found.append((name, ring, float(value), reference,
                      is_nfz(name, folders)))
    # no-fly zones are always the one colour, so take no place in the
    # ranking of the others
    amsl = sorted(set(round(value, 1) for (_, _, value, reference, nfz)
                      in found if reference == 'amsl' and not nfz))
    volumes = []
    for (name, ring, value, reference, nfz) in found:
        if nfz:
            colour = NFZ_COLOUR
        elif reference == 'agl':
            colour = AGL_COLOUR
        else:
            rank = amsl.index(round(value, 1))
            colour = AMSL_COLOURS[rank % len(AMSL_COLOURS)]
        volumes.append(Volume(name, ring, value, reference, colour))
    return volumes
