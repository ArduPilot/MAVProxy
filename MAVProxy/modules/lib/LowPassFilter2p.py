#!/usr/bin/env python3

from math import *

class LowPassFilter2p:
    def __init__(self, sample_freq, cutoff_freq):
        self.cutoff_freq = cutoff_freq
        self.sample_freq = sample_freq
        self.a1 = 0.0
        self.a2 = 0.0
        self.b0 = 0.0
        self.b1 = 0.0
        self.b2 = 0.0
        self.delay_element_1 = None
        self.delay_element_2 = None
        self.requested_cutoff = None
        self.last_output = None
        self.set_cutoff_frequency(sample_freq, cutoff_freq)

    def set_cutoff_frequency(self, sample_freq, cutoff_freq):
        cutoff_changed = cutoff_freq != self.requested_cutoff
        self.requested_cutoff = cutoff_freq
        # keep well under the Nyquist limit, as ArduPilot does
        self.cutoff_freq = min(cutoff_freq, 0.4 * sample_freq)
        self.sample_freq = sample_freq
        if self.cutoff_freq <= 0.0:
            # zero cutoff (or sample rate) means pass-through; restart from the next sample
            self.delay_element_1 = None
            self.delay_element_2 = None
            return
        old_b0 = self.b0
        fr = self.sample_freq/self.cutoff_freq
        ohm = tan(pi/fr)
        c = 1.0+2.0*cos(pi/4.0)*ohm + ohm*ohm
        self.b0 = ohm*ohm/c
        self.b1 = 2.0*self.b0
        self.b2 = self.b0
        self.a1 = 2.0*(ohm*ohm-1.0)/c
        self.a2 = (1.0-2.0*cos(pi/4.0)*ohm+ohm*ohm)/c
        if self.delay_element_1 is None or old_b0 <= 0.0:
            return
        if cutoff_changed:
            # a new cutoff restarts from the steady state of the last output,
            # so earlier sample-to-sample noise is not amplified
            self.delay_element_1 = self.last_output * (1.0 / (4.0 * self.b0))
            self.delay_element_2 = self.delay_element_1
        else:
            # rescale the state so a running filter keeps its output when the rate changes
            scale = old_b0 / self.b0
            self.delay_element_1 = self.delay_element_1 * scale
            self.delay_element_2 = self.delay_element_2 * scale

    def apply(self, sample):
        if self.cutoff_freq <= 0.0:
            return sample
        if self.delay_element_1 is None:
            # start in the steady state for this sample, so a constant input gives a constant output
            # 1 + a1 + a2 equals 4 * b0, which does not round to zero for tiny cutoffs
            self.delay_element_1 = sample * (1.0 / (4.0 * self.b0))
            self.delay_element_2 = self.delay_element_1
        delay_element_0 = sample - (self.delay_element_1 * self.a1) - (self.delay_element_2 * self.a2)
        output = (delay_element_0 * self.b0) + (self.delay_element_1 * self.b1) + (self.delay_element_2 * self.b2)
    
        self.delay_element_2 = self.delay_element_1
        self.delay_element_1 = delay_element_0
        self.last_output = output * 1.0

        return output

if __name__ == "__main__":
    from pymavlink.rotmat import Vector3
    filter = LowPassFilter2p(1000.0, 98.0)

    v2 = filter.apply(Vector3(1,2,3))
    print(v2)
