'''LowPassFilter2p, compared with ArduPilot's libraries/Filter/LowPassFilter2p.cpp'''

import pytest

from pymavlink.rotmat import Vector3

from MAVProxy.modules.lib.LowPassFilter2p import LowPassFilter2p


@pytest.mark.parametrize("sample_freq, cutoff_freq", [(200.0, 30.0), (1000.0, 98.0), (50.0, 5.0)])
def test_constant_input_gives_constant_output(sample_freq, cutoff_freq):
    f = LowPassFilter2p(sample_freq, cutoff_freq)
    for _ in range(50):
        assert f.apply(10.0) == pytest.approx(10.0)


def test_step_is_still_filtered():
    f = LowPassFilter2p(200.0, 30.0)
    assert f.apply(0.0) == 0.0
    assert f.apply(10.0) == pytest.approx(10.0 * f.b0)


def test_set_cutoff_frequency_uses_the_new_sample_rate():
    f = LowPassFilter2p(200.0, 30.0)
    f.set_cutoff_frequency(100.0, 30.0)
    g = LowPassFilter2p(100.0, 30.0)
    assert f.sample_freq == 100.0
    assert (f.b0, f.b1, f.b2, f.a1, f.a2) == (g.b0, g.b1, g.b2, g.a1, g.a2)


def test_cutoff_is_kept_below_nyquist():
    # vicon passes its measured frame rate, which starts low
    f = LowPassFilter2p(50.0, 30.0)
    assert f.cutoff_freq == pytest.approx(20.0)
    for i in range(200):
        assert abs(f.apply(10.0 if i % 2 else -10.0)) < 20.0


def test_zero_cutoff_or_sample_rate_passes_samples_through():
    for sample_freq, cutoff_freq in [(200.0, 0.0), (0.0, 30.0)]:
        f = LowPassFilter2p(sample_freq, cutoff_freq)
        assert f.apply(3.0) == 3.0
        assert f.apply(-7.5) == -7.5


def test_vector3_input():
    f = LowPassFilter2p(1000.0, 98.0)
    v = f.apply(Vector3(1, 2, 3))
    assert (v.x, v.y, v.z) == pytest.approx((1, 2, 3))


def test_changing_the_sample_rate_keeps_a_constant_output():
    # vicon updates the rate about every 0.1 s while the filter is running
    f = LowPassFilter2p(200.0, 30.0)
    for _ in range(20):
        f.apply(10.0)
    f.set_cutoff_frequency(100.0, 30.0)
    for _ in range(20):
        assert f.apply(10.0) == pytest.approx(10.0)


def test_pass_through_then_filtering_starts_from_the_new_input():
    f = LowPassFilter2p(200.0, 30.0)
    for _ in range(20):
        f.apply(10.0)
    f.set_cutoff_frequency(200.0, 0.0)
    assert f.apply(0.0) == 0.0
    f.set_cutoff_frequency(200.0, 30.0)
    assert f.apply(0.0) == pytest.approx(0.0)


def test_tiny_cutoff_does_not_divide_by_zero():
    f = LowPassFilter2p(100.0, 1e-7)
    assert f.apply(10.0) == pytest.approx(10.0)


def test_lowering_the_cutoff_does_not_amplify_a_recent_change():
    # a 1 cm jump just before vel_filter_hz goes from 30 to 2
    f = LowPassFilter2p(100.0, 30.0)
    for _ in range(50):
        f.apply(1.0)
    f.apply(1.01)
    f.set_cutoff_frequency(100.0, 2.0)
    for _ in range(50):
        assert abs(f.apply(1.0) - 1.0) < 0.02
