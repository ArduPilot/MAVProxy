'''the 3D map draws the fence in the same colours as the 2D map'''

from types import SimpleNamespace


def fence_item(lat, lon, radius=0.0):
    return SimpleNamespace(x=lat, y=lon, param1=radius,
                           get_type=lambda: 'MISSION_ITEM')


class FakeFence:
    '''one of each kind of fence item'''

    def inclusion_polygons(self):
        return [[fence_item(-35.0, 149.0), fence_item(-35.0, 149.1),
                 fence_item(-35.1, 149.1)]]

    def exclusion_polygons(self):
        return [[fence_item(-35.2, 149.0), fence_item(-35.2, 149.1),
                 fence_item(-35.3, 149.1)]]

    def inclusion_circles(self):
        return [fence_item(-35.0, 149.2, 100.0)]

    def exclusion_circles(self):
        return [fence_item(-35.2, 149.2, 50.0)]

    def home_inclusion_circles(self):
        return [fence_item(0.0, 0.0, 300.0)]

    def returnpoint(self):
        return fence_item(-35.1, 149.05)


def sent_fence_colours(map3d_module):
    sent = []
    module = map3d_module(SimpleNamespace(set_fence=sent.extend))
    fence = FakeFence()
    module.mpstate.module = lambda name: fence if name == 'fence' else None
    module.home_position = (-35.05, 149.05)
    module.send_fence()
    return [shape[-1] for shape in sent]


def test_fence_colours_match_2d_map(map3d_module):
    # the 2D map draws these RGB colours: inclusion (0, 255, 0), exclusion
    # (255, 0, 0), home inclusion (0, 255, 96), return point (255, 127, 127)
    green = (0.0, 1.0, 0.0)
    red = (1.0, 0.0, 0.0)
    assert sent_fence_colours(map3d_module) == [
        green,                          # inclusion polygon
        red,                            # exclusion polygon
        green,                          # inclusion circle
        red,                            # exclusion circle
        (0.0, 1.0, 96 / 255.0),         # home inclusion circle
        (1.0, 127 / 255.0, 127 / 255.0),  # return point
    ]
