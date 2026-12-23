import pytest

from MAVProxy.modules.mavproxy_joystick.controls import Joystick


class FakeJoystick:
    def __init__(self):
        self.hat = (0, 0)
        self.axis = 0

    def init(self):
        pass

    def get_hat(self, _id):
        return self.hat

    def get_axis(self, _id):
        return self.axis


@pytest.mark.parametrize(
    ('invert', 'expected'),
    [
        (False, [1000, 1500, 2000]),
        (True, [2000, 1500, 1000]),
    ],
)
def test_axis_scaling_defaults_and_invert(invert, expected):
    device = FakeJoystick()
    joystick = Joystick(device, {
        'controls': [{
            'channel': 1,
            'type': 'axis',
            'id': 0,
            'invert': invert,
        }]
    })

    actual = []
    for value in (-1, 0, 1):
        device.axis = value
        actual.append(joystick.read()[0])

    assert actual == expected


@pytest.mark.parametrize(
    ('invert', 'expected'),
    [
        (False, [1100, 1500, 1900]),
        (True, [1900, 1500, 1100]),
    ],
)
def test_axis_scaling_custom_input_and_output_limits(invert, expected):
    device = FakeJoystick()
    joystick = Joystick(device, {
        'controls': [{
            'channel': 1,
            'type': 'axis',
            'id': 0,
            'inlow': -0.5,
            'inhigh': 0.5,
            'outlow': 1100,
            'outhigh': 1900,
            'invert': invert,
        }]
    })

    actual = []
    for value in (-0.5, 0, 0.5):
        device.axis = value
        actual.append(joystick.read()[0])

    assert actual == expected


def test_axis_invert_uses_custom_input_range_center():
    device = FakeJoystick()
    joystick = Joystick(device, {
        'controls': [{
            'channel': 1,
            'type': 'axis',
            'id': 0,
            'inlow': -0.2,
            'inhigh': 0.8,
            'outlow': 1100,
            'outhigh': 1900,
            'invert': True,
        }]
    })

    actual = []
    for value in (-0.2, 0.3, 0.8):
        device.axis = value
        actual.append(joystick.read()[0])

    assert actual == [1900, 1500, 1100]


@pytest.mark.parametrize(
    ('axis', 'positive_hat', 'negative_hat'),
    [
        ('x', (1, 0), (-1, 0)),
        ('y', (0, 1), (0, -1)),
    ],
)
def test_hat_uses_configured_output_range(axis, positive_hat, negative_hat):
    device = FakeJoystick()
    config = {
        'controls': [
            {
                'channel': 1,
                'type': 'hat',
                'id': 0,
                'axis': axis,
                'outlow': 1100,
                'outhigh': 1900,
            }
        ]
    }

    joystick = Joystick(device, config)

    device.hat = positive_hat
    assert joystick.read() == [1900]
    device.hat = negative_hat
    assert joystick.read() == [1100]
    device.hat = (0, 0)
    assert joystick.read() == [1100]
