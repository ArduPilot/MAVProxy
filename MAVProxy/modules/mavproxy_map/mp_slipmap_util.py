#!/usr/bin/env python3
# -*- coding: utf-8 -*-
'''
slipmap based on mp_tile
Andrew Tridgell
June 2012

AP_FLAKE8_CLEAN
'''

import math
import time
import cv2
import numpy as np
import warnings

from MAVProxy.modules.mavproxy_map import mp_tile
from MAVProxy.modules.lib import mp_util

font = cv2.FONT_HERSHEY_DUPLEX
altitude_frames = ['AboveHome', 'AGL', 'AMSL']


# Popup callbacks must stay picklable when loading another map reloads MapModule.
def valid_altitude(value, frame):
    '''check both fields before remembering or using an altitude'''
    try:
        valid = abs(float(value)) <= float(np.finfo(np.float32).max)
    except ValueError:
        valid = False
    if not valid:
        print("Bad altitude")
        return False
    if frame not in altitude_frames:
        print("Bad altitude frame")
        return False
    return True


def image_shape(img):
    '''handle different image formats, returning (width,height) tuple'''
    if hasattr(img, 'shape'):
        return (img.shape[1], img.shape[0])
    return (img.width, img.height)


def mission_arcs(wploader, wp_indexes):
    '''return the arcs dict to hand to SlipPolygon for a mission polygon.

    wp_indexes is the list of mission item indexes making up the polygon (as
    returned by wploader.view_list()).  The returned dict maps the index of a
    polygon segment to the angle in degrees swept by that segment, for those
    segments which are MAV_CMD_NAV_ARC_WAYPOINT arcs
    '''
    arcs = {}
    for i in range(1, len(wp_indexes)):
        wp = wploader.wp(wp_indexes[i])
        if wp is None:
            continue
        if wp.command != mp_util.MAV_CMD_NAV_ARC_WAYPOINT:
            continue
        # the arc runs from the previous point in the mission view
        arcs[i-1] = wp.param1
    return arcs


def mission_circle_radius(wp, default_radius=None, vehicle=None):
    '''return the signed radius of the circle a mission item flies about its
    own location, or None if it does not fly one.  A positive radius is a
    clockwise circle, negative counter-clockwise'''
    return mp_util.mission_circle_radius(
        wp.command,
        (wp.param1, wp.param2, wp.param3, wp.param4),
        default_radius,
        vehicle)


def mission_circles(key_prefix, layer, wploader, wp_indexes, points,
                    default_radius=None, colour=(255, 255, 255),
                    linewidth=2, arrow=False, vehicle=None):
    '''return SlipCircle objects for those mission items which fly a circle
    about their own location.  points are the map positions of wp_indexes'''
    circles = []
    for i in range(len(wp_indexes)):
        wp = wploader.wp(wp_indexes[i])
        if wp is None:
            continue
        radius = mission_circle_radius(wp, default_radius, vehicle)
        if radius is None:
            continue
        circles.append(SlipCircle(
            '%s %u' % (key_prefix, wp_indexes[i]),
            layer,
            points[i],
            radius,
            colour,
            linewidth,
            arrow=arrow,
        ))
    return circles


class SlipObject:
    '''an object to display on the map'''
    def __init__(self, key, layer, popup_menu=None):
        self.key = key
        self.layer = str(layer)
        self.latlon = None
        self.popup_menu = popup_menu
        self.hidden = False
        self._timestamp_range = None

    def clip(self, px, py, w, h, img):
        '''clip an area for display on the map'''
        sx = 0
        sy = 0

        if px < 0:
            sx = -px
            w += px
            px = 0
        if py < 0:
            sy = -py
            h += py
            py = 0
        (width, height) = image_shape(img)
        if px+w > width:
            w = width - px
        if py+h > height:
            h = height - py
        return (px, py, sx, sy, w, h)

    def draw(self, img, pixmapper, bounds):
        '''default draw method'''
        pass

    def update_position(self, newpos):
        '''update object position'''
        if getattr(self, 'trail', None) is not None:
            self.trail.update_position(newpos)
        self.latlon = newpos.latlon
        if hasattr(self, 'rotation'):
            self.rotation = newpos.rotation

    def clicked(self, px, py):
        '''check if a click on px,py should be considered a click
        on the object. Return None if definitely not a click,
        otherwise return the distance of the click, smaller being nearer
        '''
        return None

    def selection_info(self):
        '''extra selection information sent when object is selected'''
        return None

    def bounds(self):
        '''return bounding box or None'''
        return None

    def set_hidden(self, hidden):
        '''set hidden attribute'''
        self.hidden = hidden

    def set_time_range(self, trange):
        '''set timestamp range for display'''
        self._timestamp_range = trange


class SlipLabel(SlipObject):
    '''a text label to display on the map'''
    def __init__(self, key, point, label, layer, colour, size=0.5):
        SlipObject.__init__(self, key, layer)
        self.point = point
        self.colour = colour
        self.label = label
        self.size = size

    def draw_label(self, img, pixmapper):
        pix1 = pixmapper(self.point)
        cv2.putText(img, self.label, pix1, font, self.size, self.colour)

    def draw(self, img, pixmapper, bounds):
        if self.hidden:
            return
        self.draw_label(img, pixmapper)

    def bounds(self):
        '''return bounding box'''
        if self.hidden:
            return None
        return (self.point[0], self.point[1], 0, 0)


class SlipArrow(SlipObject):
    '''an arrow to display direction of movement'''
    def __init__(self, key, layer, xy_pix, colour, linewidth, rotation, reverse=False, arrow_size=7, popup_menu=None):
        SlipObject.__init__(self, key, layer, popup_menu=popup_menu)
        self.xy_pix = xy_pix
        self.colour = colour
        self.arrow_size = arrow_size
        self.linewidth = linewidth
        if reverse:
            self.rotation = rotation + math.pi
        else:
            self.rotation = rotation

    def draw(self, img):
        if self.hidden:
            return
        crot = self.arrow_size*math.cos(self.rotation)
        srot = self.arrow_size*math.sin(self.rotation)
        x1 = -crot-srot
        x2 = crot-srot
        y1 = crot-srot
        y2 = crot+srot
        pix1 = (int(self.xy_pix[0]+x1), int(self.xy_pix[1]+y1))
        pix2 = (int(self.xy_pix[0]+x2), int(self.xy_pix[1]+y2))
        cv2.line(img, pix1, self.xy_pix, self.colour, self.linewidth)
        cv2.line(img, pix2, self.xy_pix, self.colour, self.linewidth)


class SlipCircle(SlipObject):
    '''a circle to display on the map'''
    def __init__(self, key, layer, latlon, radius, color, linewidth, arrow=False, popup_menu=None, start_angle=None, end_angle=None, rotation=None, add_radii=False):  # noqa:E501
        SlipObject.__init__(self, key, layer, popup_menu=popup_menu)
        self.latlon = latlon
        if radius < 0:
            self.reverse = True
        else:
            self.reverse = False
        self.radius = abs(float(radius))
        self.color = color
        self.linewidth = linewidth
        self.arrow = arrow
        self.start_angle = start_angle
        self.end_angle = end_angle
        self.rotation = rotation
        self.add_radii = add_radii

    def draw(self, img, pixmapper, bounds):
        if self.hidden:
            return
        center_px = pixmapper(self.latlon)
        # figure out pixels per meter
        ref_pt = (self.latlon[0] + 1.0, self.latlon[1])
        dis = mp_util.gps_distance(self.latlon[0], self.latlon[1], ref_pt[0], ref_pt[1])
        ref_px = pixmapper(ref_pt)
        dis_px = math.sqrt(float(center_px[1] - ref_px[1]) ** 2.0)
        pixels_per_meter = dis_px / dis
        radius_px = int(self.radius * pixels_per_meter)
        if self.start_angle is not None:
            axes = (radius_px, radius_px)
            cv2.ellipse(img, center_px, axes, self.rotation, self.start_angle, self.end_angle, self.color, self.linewidth)
            if self.add_radii:
                rimpoint1 = (center_px[0] + int(radius_px * math.cos(math.radians(self.rotation+self.start_angle))),
                             center_px[1] + int(radius_px * math.sin(math.radians(self.rotation+self.start_angle))))
                rimpoint2 = (center_px[0] + int(radius_px * math.cos(math.radians(self.rotation+self.end_angle))),
                             center_px[1] + int(radius_px * math.sin(math.radians(self.rotation+self.end_angle))))
                cv2.line(img, center_px, rimpoint1, self.color, self.linewidth)
                cv2.line(img, center_px, rimpoint2, self.color, self.linewidth)
        else:
            cv2.circle(img, center_px, radius_px, self.color, self.linewidth)
        if self.arrow:
            SlipArrow(self.key, self.layer, (center_px[0]-radius_px, center_px[1]),
                      self.color, self.linewidth, 0, reverse=self.reverse).draw(img)
            SlipArrow(self.key, self.layer, (center_px[0]+radius_px, center_px[1]),
                      self.color, self.linewidth, math.pi, reverse=self.reverse).draw(img)
        # stash some values for determining closest click location
        self.radius_px = radius_px
        self.center_px = center_px

    def bounds(self):
        '''return bounding box'''
        if self.hidden:
            return None
        return (self.latlon[0], self.latlon[1], 0, 0)

    def clicked(self, px, py):
        '''check if a click on px,py should be considered a click
        on the object. Return None if definitely not a click,
        otherwise return the distance of the click, smaller being nearer
        '''
        radius_px = getattr(self, "radius_px", None)
        if radius_px is None:
            return

        dx = self.center_px[0] - px
        dy = self.center_px[1] - py
        ret = abs(math.sqrt(dx*dx+dy*dy) - radius_px)
        if ret > 10:  # threshold of within 10 pixels for a click to count
            return None
        return ret


class SlipPolygon(SlipObject):
    '''a polygon to display on the map'''
    def __init__(self, key, points, layer, colour, linewidth, arrow=False, popup_menu=None, showlines=True, showcircles=True, arcs=None, fill_alpha=0):  # noqa:E501
        SlipObject.__init__(self, key, layer, popup_menu=popup_menu)
        self.points = points
        self.colour = colour
        self.linewidth = linewidth
        self.arrow = arrow
        # arcs is an optional dict mapping the index of a segment (the
        # index of the point the segment starts at) to the angle in
        # degrees swept by a circular arc joining the two points.
        # Positive angles are clockwise arcs.
        self.arcs = arcs if arcs is not None else {}
        # an arc can bulge a long way outside its chord, and the map culls
        # objects whose bounds do not overlap the view, so the bounding box
        # has to cover the arc bodies rather than just the vertices
        self._bounds = mp_util.polygon_bounds(self.bounds_points())
        self._pix_points = []
        self._selected_vertex = None
        self._has_timestamps = False
        self._showlines = showlines
        self._showcircles = showcircles
        self.fill_alpha = max(0.0, min(1.0, fill_alpha))

    def bounds_points(self):
        '''the polygon points, plus samples along any arcs, for bounding'''
        if not self.arcs:
            return self.points
        points = []
        for i in range(len(self.points)):
            points.append(self.points[i])
            if i in self.arcs and i+1 < len(self.points):
                points.extend(mp_util.arc_points(self.points[i][:2],
                                                 self.points[i+1][:2],
                                                 self.arcs[i])[1:-1])
        return points

    def set_colour(self, colour):
        self.colour = colour

    def bounds(self):
        '''return bounding box'''
        if self.hidden:
            return None
        return self._bounds

    def draw_arc(self, img, pixmapper, pt1, pt2, arc_angle, colour, linewidth):
        '''draw a circular arc between two points on the image.  The arc
        sweeps arc_angle degrees, positive being clockwise.  Only the
        arc end point is added to self._pix_points so that the
        pix-point indexes continue to match the polygon point indexes
        '''
        pt1 = mp_util.constrain_latlon(pt1)
        pt2 = mp_util.constrain_latlon(pt2)
        arc = mp_util.arc_points(pt1, pt2, arc_angle)
        (width, height) = image_shape(img)
        pix1 = pixmapper(pt1)
        pix2 = pixmapper(pt2)
        drawn = []
        for i in range(len(arc)-1):
            apix1 = pixmapper(arc[i])
            apix2 = pixmapper(arc[i+1])
            (ret, apix1, apix2) = cv2.clipLine((0, 0, width, height), apix1, apix2)
            if ret is False:
                continue
            if self._showlines:
                cv2.line(img, apix1, apix2, colour, linewidth)
            drawn.append((apix1, apix2))
        if len(drawn) == 0:
            # entirely off-screen
            if len(self._pix_points) == 0:
                self._pix_points.append(None)
            self._pix_points.append(None)
            return
        if self._showcircles:
            cv2.circle(img, pix2, linewidth*2, colour)
        if len(self._pix_points) == 0:
            self._pix_points.append(pix1)
        self._pix_points.append(pix2)
        if self.arrow:
            # put an arrow at the mid-point of the arc, pointing along
            # the arc
            (mpix1, mpix2) = drawn[len(drawn)//2]
            xdiff = mpix2[0]-mpix1[0]
            ydiff = mpix2[1]-mpix1[1]
            SlipArrow(self.key, self.layer, (int(mpix1[0]+xdiff/2.0), int(mpix1[1]+ydiff/2.0)), self.colour,
                      self.linewidth, math.atan2(ydiff, xdiff)+math.pi/2.0).draw(img)

    def draw_line(self, img, pixmapper, pt1, pt2, colour, linewidth):
        '''draw a line on the image'''
        pt1 = mp_util.constrain_latlon(pt1)
        pt2 = mp_util.constrain_latlon(pt2)
        pix1 = pixmapper(pt1)
        pix2 = pixmapper(pt2)
        (width, height) = image_shape(img)
        (ret, pix1, pix2) = cv2.clipLine((0, 0, width, height), pix1, pix2)
        if ret is False:
            if len(self._pix_points) == 0:
                self._pix_points.append(None)
            self._pix_points.append(None)
            return
        if self._showlines:
            cv2.line(img, pix1, pix2, colour, linewidth)
        if self._showcircles:
            cv2.circle(img, pix2, linewidth*2, colour)
        if len(self._pix_points) == 0:
            self._pix_points.append(pix1)
        self._pix_points.append(pix2)
        if self.arrow:
            xdiff = pix2[0]-pix1[0]
            ydiff = pix2[1]-pix1[1]
            if (xdiff*xdiff + ydiff*ydiff) > 400: # the segment is longer than 20 pix
                SlipArrow(self.key, self.layer, (int(pix1[0]+xdiff/2.0), int(pix1[1]+ydiff/2.0)), self.colour,
                          self.linewidth, math.atan2(ydiff, xdiff)+math.pi/2.0).draw(img)

    def draw(self, img, pixmapper, bounds):
        '''draw a polygon on the image'''
        if self.hidden:
            return
        if self.fill_alpha and len(self.points) >= 3:
            # Clip allocation to the viewport, regardless of offscreen footprint size.
            polygon = np.array([pixmapper(p[:2]) for p in self.points], dtype=np.int32)
            x0 = max(0, int(polygon[:, 0].min()))
            y0 = max(0, int(polygon[:, 1].min()))
            x1 = min(img.shape[1], int(polygon[:, 0].max())+1)
            y1 = min(img.shape[0], int(polygon[:, 1].max())+1)
            if x1 > x0 and y1 > y0:
                region = img[y0:y1, x0:x1]
                overlay = region.copy()
                cv2.fillPoly(overlay, [polygon - (x0, y0)], self.colour)
                cv2.addWeighted(overlay, self.fill_alpha, region, 1-self.fill_alpha, 0, dst=region)
        self._has_timestamps = len(self.points) > 0 and len(self.points[0]) > 3
        self._pix_points = []
        for i in range(len(self.points)-1):
            if len(self.points[i]) > 2:
                colour = self.points[i][2]
            else:
                colour = self.colour
            if len(self.points[i]) > 3:
                timestamp = self.points[i][3]
                if self._timestamp_range is not None:
                    if timestamp < self._timestamp_range[0] or timestamp > self._timestamp_range[1]:
                        continue
            if i in self.arcs:
                self.draw_arc(img, pixmapper, self.points[i], self.points[i+1],
                              self.arcs[i], colour, self.linewidth)
            else:
                self.draw_line(img, pixmapper, self.points[i], self.points[i+1],
                               colour, self.linewidth)

    def clicked(self, px, py):
        '''see if the polygon has been clicked on.
        Consider it clicked if the pixel is within 6 of the point
        '''
        if self.hidden:
            return None
        num_points = len(self._pix_points)
        if num_points <= 0:
            return None
        for idx in range(num_points):
            # the odd ordering here is to that the home point, which is index 0, is checked last
            # as home cannot be moved
            i = (idx+1) % num_points
            if self._pix_points[i] is None:
                continue
            (pixx, pixy) = self._pix_points[i]
            if abs(px - pixx) < 6 and abs(py - pixy) < 6:
                self._selected_vertex = i
                return math.sqrt((px - pixx)**2 + (py - pixy)**2)
        return None

    def selection_info(self):
        '''extra selection information sent when object is selected'''
        return self._selected_vertex


class UnclosedSlipPolygon(SlipPolygon):
    '''a polygon to display on the map - but one with no return point or
    closing vertex'''
    def draw(self, img, pixmapper, bounds, colour=(0, 0, 0)):
        '''draw a polygon on the image'''
        if self.hidden:
            return
        self._pix_points = []
        for i in range(len(self.points)):
            if len(self.points[i]) > 2:
                colour = self.points[i][2]
            else:
                colour = self.colour
            _from = self.points[i]
            if i+1 == len(self.points):
                _to = self.points[0]
            else:
                _to = self.points[i+1]
            self.draw_line(
                img,
                pixmapper,
                _from,
                _to,
                colour,
                self.linewidth)


class SlipGrid(SlipObject):
    '''a map grid'''
    def __init__(self, key, layer, colour, linewidth):
        SlipObject.__init__(self, key, layer, )
        self.colour = colour
        self.linewidth = linewidth

    def draw_line(self, img, pixmapper, pt1, pt2, colour, linewidth):
        '''draw a line on the image'''
        pt1 = mp_util.constrain_latlon(pt1)
        pt2 = mp_util.constrain_latlon(pt2)
        pix1 = pixmapper(pt1)
        pix2 = pixmapper(pt2)
        (width, height) = image_shape(img)
        (ret, pix1, pix2) = cv2.clipLine((0, 0, width, height), pix1, pix2)
        if ret is False:
            return
        cv2.line(img, pix1, pix2, colour, linewidth)

    def draw(self, img, pixmapper, bounds):
        '''draw a lat/lon grid on the image.

        In Web Mercator meridians and parallels are straight lines (vertical
        and horizontal respectively), so each grid line is drawn as a single
        straight line. Line positions are derived from the projection itself,
        which keeps the grid correct at any zoom level, from metres-wide up to
        a whole-planet view.
        '''
        if self.hidden:
            return None
        (width_img, height_img) = image_shape(img)
        (bottom_lat, left_lon, lat_span, lon_span) = bounds
        top_lat = bottom_lat + lat_span
        mid_lat = mp_util.constrain(bottom_lat + lat_span*0.5, -85, 85)

        # pixels per degree of longitude (linear in Mercator). Sample over a
        # wide (90 deg) baseline so the integer pixel rounding from pixmapper is
        # negligible even at world zoom; a 1 degree step rounds too coarsely
        # (e.g. ~1.67px/deg -> 2px/deg) and misplaces the meridians.
        base_deg = 90.0
        x0 = pixmapper((mid_lat, left_lon))[0]
        xb = pixmapper((mid_lat, left_lon + base_deg))[0]
        px_per_deg_lon = (xb - x0) / base_deg
        if abs(px_per_deg_lon) < 1.0e-9:
            return None
        lon_span_deg = width_img / px_per_deg_lon

        # ground distances spanned by the view
        R = mp_util.radius_of_earth
        width_m = abs(math.radians(lon_span_deg) * R * math.cos(math.radians(mid_lat)))
        height_m = mp_util.gps_distance(bottom_lat, left_lon, top_lat, left_lon)

        # choose a nice grid spacing in metres giving roughly 2..50 lines
        extent = max(width_m, height_m, 1.0)
        spacing = 1000.0
        while extent / spacing > 50:
            spacing *= 10.0
        while extent / spacing < 2 and spacing > 1.0e-6:
            spacing /= 10.0

        dlat_deg = math.degrees(spacing / R)
        dlon_deg = math.degrees(spacing / (R * max(0.01, math.cos(math.radians(mid_lat)))))

        colour = self.colour
        lw = self.linewidth

        # vertical lines (meridians), placed by linear pixel position so wrap
        # around the antimeridian cannot fold them onto the wrong side
        i = int(math.floor(left_lon / dlon_deg))
        for _ in range(2000):
            lon_i = i * dlon_deg
            x = int(round(x0 + (lon_i - left_lon) * px_per_deg_lon))
            i += 1
            if x < 0:
                continue
            if x > width_img:
                break
            cv2.line(img, (x, 0), (x, height_img), colour, lw)

        # horizontal lines (parallels). Use the pixmapper for y so the Mercator
        # latitude compression is handled exactly.
        j = int(math.floor(bottom_lat / dlat_deg))
        for _ in range(2000):
            lat_j = j * dlat_deg
            j += 1
            if lat_j < -85:
                continue
            if lat_j > top_lat or lat_j > 85:
                break
            y = int(round(pixmapper((lat_j, left_lon))[1]))
            if y < 0 or y > height_img:
                continue
            cv2.line(img, (0, y), (width_img, y), colour, lw)

        return spacing


class SlipFlightModeLegend(SlipObject):
    '''a legend to display in the map area'''
    def __init__(self, key, tuples, layer=1):
        SlipObject.__init__(self, key, layer)
        self.tuples = tuples
        self._img = None
        self.top_margin = 5
        self.bottom_margin = 5
        self.left_margin = 5
        self.right_margin = 5
        self.swatch_min_width = 5
        self.swatch_min_height = 5
        self.swatch_text_gap = 2
        self.row_gap = 2
        self.border_width = 1
        self.border_colour = (255, 0, 0)
        self.text_colour = (0, 0, 0)
        self.font_scale = 0.5

    def draw_legend(self):
        fontscale = self.font_scale
        width = 0
        height = self.top_margin + self.bottom_margin
        row_height_max = self.swatch_min_height
        for (mode, colour) in self.tuples:
            if mode is None:
                mode = "Unknown"
            ((tw, th), tb) = cv2.getTextSize(mode, font, fontscale, 1)
            width = max(width, tw)
            row_height_max = max(row_height_max, th)
        row_count = len(self.tuples)
        height = self.top_margin + row_count*row_height_max + (row_count-1)*self.row_gap + self.bottom_margin
        swatch_height = max(self.swatch_min_height, row_height_max)
        swatch_width = max(self.swatch_min_width, swatch_height)
        width += self.left_margin + self.right_margin
        width += swatch_width + self.swatch_text_gap
        img = np.zeros((height, width, 3), np.uint8)
        img[:] = (255, 255, 255)
        cv2.rectangle(
            img,
            (0, 0), (width-1, height-1),
            self.border_colour,
            self.border_width
        )
        y = self.top_margin
        for (mode, colour) in self.tuples:
            if mode is None:
                mode = "Unknown"
            x = self.left_margin
            cv2.rectangle(img, (x, y), (x+swatch_width-1, y+swatch_height-1), colour, -1)
            x += swatch_width
            x += self.swatch_text_gap
            cv2.putText(img, mode, (x, y+row_height_max), font, fontscale, self.text_colour)
            y += row_height_max + self.row_gap

        return img

    def draw(self, img, pixmapper, bounds):
        '''draw legend on the image'''
        if self._img is None:
            self._img = self.draw_legend()

        w = self._img.shape[1]
        h = self._img.shape[0]
        px = 5
        py = 5
        img[py:py+h, px:px+w] = self._img


class SlipThumbnail(SlipObject):
    '''a thumbnail to display on the map'''
    def __init__(self, key, latlon, layer, img,
                 border_colour=None, border_width=0,
                 popup_menu=None):
        SlipObject.__init__(self, key, layer, popup_menu=popup_menu)
        self.latlon = latlon
        self._img = None
        if isinstance(img, str):
            img = mp_tile.mp_icon(img)
        if not hasattr(img, 'shape'):
            img = np.asarray(img[:, :])
        self.original_img = img
        (self.width, self.height) = image_shape(img)
        self.border_width = border_width
        self.border_colour = border_colour
        self.posx = -1
        self.posy = -1

    def bounds(self):
        '''return bounding box'''
        if self.hidden:
            return None
        return (self.latlon[0], self.latlon[1], 0, 0)

    def img(self):
        '''return a cv image for the thumbnail'''
        if self._img is not None:
            return self._img
        self._img = cv2.cvtColor(self.original_img, cv2.COLOR_BGR2RGB)
        if self.border_width and self.border_colour is not None:
            cv2.rectangle(self._img, (0, 0), (self.width-1, self.height-1),
                          self.border_colour, self.border_width)
        return self._img

    def draw(self, img, pixmapper, bounds):
        '''draw the thumbnail on the image'''
        if self.hidden:
            return
        thumb = self.img()
        (px, py) = pixmapper(self.latlon)

        # find top left
        (w, h) = image_shape(thumb)
        px -= w//2
        py -= h//2

        (px, py, sx, sy, w, h) = self.clip(px, py, w, h, img)

        thumb_roi = thumb[sy:sy+h, sx:sx+w]
        img[py:py+h, px:px+w] = thumb_roi

        # remember where we placed it for clicked()
        self.posx = px+w//2
        self.posy = py+h//2

    def clicked(self, px, py):
        '''see if the image has been clicked on'''
        if self.hidden:
            return None
        if (abs(px - self.posx) > self.width/2 or
                abs(py - self.posy) > self.height/2):
            return None
        return math.sqrt((px-self.posx)**2 + (py-self.posy)**2)


class SlipTrail:
    '''trail information for a moving icon'''
    def __init__(self, timestep=0.2, colour=(255, 255, 0), count=60, points=[]):
        self.timestep = timestep
        self.colour = colour
        self.count = count
        self.points = points
        self.last_time = time.time()

    def update_position(self, newpos):
        '''update trail'''
        tnow = time.time()
        if tnow >= self.last_time + self.timestep:
            self.points.append(newpos.latlon)
            self.last_time = tnow
            while len(self.points) > self.count:
                self.points.pop(0)

    def draw(self, img, pixmapper, bounds):
        '''draw the trail'''
        for p in self.points:
            (px, py) = pixmapper(p)
            (width, height) = image_shape(img)
            if px >= 0 and py >= 0 and px < width and py < height:
                cv2.circle(img, (px, py), 1, self.colour)


class SlipIcon(SlipThumbnail):
    '''a icon to display on the map'''
    def __init__(self, key, latlon, img, layer=1, rotation=0,
                 follow=False, trail=None, popup_menu=None, label=None, colour=(255, 255, 255),
                 label_below=False):
        SlipThumbnail.__init__(self, key, latlon, layer, img, popup_menu=popup_menu)
        self.rotation = rotation
        self.follow = follow
        self.trail = trail
        self.label = label
        self.colour = colour # label colour
        self.label_below = label_below # under the icon, not above it

    def img(self):
        '''return a cv image for the icon'''
        SlipThumbnail.img(self)

        if self.rotation:
            # rotate the image
            mat = cv2.getRotationMatrix2D((self.height//2, self.width//2), -self.rotation, 1.0)
            self._rotated = cv2.warpAffine(self._img, mat, (self.height, self.width))
        else:
            self._rotated = self._img
        return self._rotated

    def draw(self, img, pixmapper, bounds):
        '''draw the icon on the image'''

        if self.hidden:
            return

        if self.trail is not None:
            self.trail.draw(img, pixmapper, bounds)

        icon = self.img()
        (px, py) = pixmapper(self.latlon)

        # find top left
        (w, h) = image_shape(icon)
        px -= w//2
        py -= h//2

        (px, py, sx, sy, w, h) = self.clip(px, py, w, h, img)

        img[py:py + h, px:px + w] = cv2.add(img[py:py+h, px:px+w], icon[sy:sy+h, sx:sx+w])

        if self.label is not None:
            ly = py
            if self.label_below:
                ly += h + cv2.getTextSize(self.label, font, 1.0, 1)[0][1]
            cv2.putText(img, self.label, (px, ly), font, 1.0, self.colour)

        # remember where we placed it for clicked()
        self.posx = px+w//2
        self.posy = py+h//2


class SlipPosition:
    '''an position object to move an existing object on the map'''
    def __init__(self, key, latlon, layer='', rotation=0, label=None, colour=None):
        self.key = key
        self.layer = str(layer)
        self.latlon = latlon
        self.rotation = rotation
        self.label = label
        self.colour = colour


class SlipClickLocation(SlipObject):
    '''current click location tuple'''
    def __init__(self, location, layer='', timeout=-1):
        self.location = location
        self.linewidth = 2
        self.colour = (0, 0, 255)
        self.length = 10
        self.layer = layer
        self.key = "click"
        self.timeout = timeout
        self.start = time.time()

    def draw(self, img, pixmapper, bounds):
        '''X marks the spot'''
        if self.location is None:
            return
        if self.timeout != -1 and time.time() - self.start > self.timeout:
            return

        (px, py) = pixmapper(self.location)

        p1 = (px-self.length, py-self.length)
        p2 = (px+self.length, py+self.length)
        p3 = (px-self.length, py+self.length)
        p4 = (px+self.length, py-self.length)

        cv2.line(img, p1, p2, self.colour, self.linewidth)
        cv2.line(img, p3, p4, self.colour, self.linewidth)


class SlipCenter:
    '''an object to move the view center'''
    def __init__(self, latlon):
        self.latlon = latlon


class SlipZoom:
    '''an object to change ground width'''
    def __init__(self, ground_width):
        self.ground_width = ground_width


class SlipFollow:
    '''enable/disable follow'''
    def __init__(self, enable):
        self.enable = enable


class SlipFollowObject:
    '''enable/disable follow for an object'''
    def __init__(self, key, enable):
        self.key = key
        self.enable = enable


class SlipBrightness:
    '''an object to change map brightness'''
    def __init__(self, brightness):
        self.brightness = brightness


class SlipClearLayer:
    '''remove all objects in a layer'''
    def __init__(self, layer):
        self.layer = str(layer)


class SlipRemoveObject:
    '''remove an object by key'''
    def __init__(self, key):
        self.key = key


class SlipHideObject:
    '''hide an object by key'''
    def __init__(self, key, hide):
        self.key = key
        self.hide = hide


class SlipInformation:
    '''an object to display in the information box'''
    def __init__(self, key):
        self.key = key

    def draw(self, parent, box):
        '''default draw method'''
        pass

    def update(self, newinfo):
        '''update the information'''
        pass


class SlipDefaultPopup:
    '''an object to hold a default popup menu'''
    def __init__(self, popup, combine=False):
        self.popup = popup
        self.combine = combine


class SlipInfoImage(SlipInformation):
    '''an image to display in the info box'''
    def __init__(self, key, img):
        SlipInformation.__init__(self, key)
        self.imgstr = img.tostring()
        (self.width, self.height) = image_shape(img)
        self.imgpanel = None

    def img(self):
        '''return a wx image'''
        import wx
        with warnings.catch_warnings():
            warnings.simplefilter('ignore')
            img = wx.EmptyImage(self.width, self.height)
            img.SetData(self.imgstr)
        return img

    def draw(self, parent, box):
        '''redraw the image'''
        import wx
        from MAVProxy.modules.lib import mp_widgets
        if self.imgpanel is None:
            self.imgpanel = mp_widgets.ImagePanel(parent, self.img())
            box.Add(self.imgpanel, flag=wx.LEFT, border=0)
            box.Layout()

    def update(self, newinfo):
        '''update the image'''
        self.imgstr = newinfo.imgstr
        self.width = newinfo.width
        self.height = newinfo.height
        if self.imgpanel is not None:
            self.imgpanel.set_image(self.img())


class SlipInfoText(SlipInformation):
    '''text to display in the info box'''
    def __init__(self, key, text):
        SlipInformation.__init__(self, key)
        self.text = text
        self.textctrl = None

    def _resize(self):
        '''calculate and set text size, handling multi-line'''
        lines = self.text.split('\n')
        xsize, ysize = 0, 0
        for line in lines:
            size = self.textctrl.GetTextExtent(line)
            xsize = max(xsize, size[0])
            ysize = ysize + size[1]
        xsize = int(xsize*1.2)
        self.textctrl.SetSize((xsize, ysize))
        self.textctrl.SetMinSize((xsize, ysize))

    def draw(self, parent, box):
        '''redraw the text'''
        import wx
        if self.textctrl is None:
            self.textctrl = wx.TextCtrl(parent, style=wx.TE_MULTILINE | wx.TE_READONLY)
            self.textctrl.WriteText(self.text)
            self._resize()
            box.Add(self.textctrl, flag=wx.LEFT, border=0)
        box.Layout()

    def update(self, newinfo):
        '''update the image'''
        self.text = newinfo.text
        if self.textctrl is not None:
            self.textctrl.Clear()
            self.textctrl.WriteText(self.text)
            self._resize()


class SlipObjectSelection:
    '''description of a object under the cursor during an event'''
    def __init__(self, objkey, distance, layer, extra_info=None):
        self.distance = distance
        self.objkey = objkey
        self.layer = str(layer)
        self.extra_info = extra_info


class SlipEvent:
    '''an event sent to the parent.

    latlon  = (lat,lon) of mouse on map
    event   = wx event
    objkeys = list of SlipObjectSelection selections
    '''
    def __init__(self, latlon, event, selected):
        self.latlon = latlon
        self.event = mp_util.object_container(event)
        self.selected = selected


class SlipMouseEvent(SlipEvent):
    '''a mouse event sent to the parent'''
    def __init__(self, latlon, event, selected):
        SlipEvent.__init__(self, latlon, event, selected)


class SlipKeyEvent(SlipEvent):
    '''a key event sent to the parent'''
    def __init__(self, latlon, event, selected):
        SlipEvent.__init__(self, latlon, event, selected)


class SlipMenuEvent(SlipEvent):
    '''a menu event sent to the parent'''
    def __init__(self, latlon, event, selected, menuitem):
        SlipEvent.__init__(self, latlon, event, selected)
        self.menuitem = menuitem
