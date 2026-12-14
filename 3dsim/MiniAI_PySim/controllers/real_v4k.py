# -*- coding: utf-8 -*-
"""real_v4k.py - real_v4 with three options for a very strong motor (Kurohyo): with all three off it is real_v4.

Found with real_v4 and a Kurohyo on the oval (mbse/strategies/oval_design.py): the vehicle model is the only speed
estimate on the straights, and with a strong motor a small model error (motor strength of the car, battery sag)
is a large speed error: the estimate stayed at the limit while the car went 1 m/s faster into the next curve.
After the lane-change climb, full power at the landing lifted the car off the lane-change base.

VSAG = 1   the vehicle model uses the battery voltage under load (filtered) instead of the voltage at rest
AX   = 1   on the straights the speed follows the forward accelerometer (bias taken at rest) instead of the model
A_MAX > 0  the duty never asks the model for more than A_MAX [m/s^2]
A_LC  > 0  the same, only for LC_S [s] after the climb's brake ends (on the bridge and at the landing; no launch off it)
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import real_v4  # noqa: E402

G = 9.80665


class Controller(real_v4.Controller):
    def __init__(self, VSAG=0, AX=0, A_MAX=0.0, A_LC=0.0, LC_S=0.7, **kw):
        super().__init__(**kw)
        self.VSAG, self.AX, self.A_MAX, self.A_LC = int(VSAG), int(AX), float(A_MAX), float(A_LC)
        self.LC_S = float(LC_S)

    def setup(self, io):
        super().setup(io)
        self.io, self.vb, self.ax0, self.nax = io, None, 0.0, 0

    def volts(self):
        if self.VSAG and self.vb is not None:
            return self.vb
        return self.V

    def estimate(self, dt, duty, ph):
        if not (self.VSAG or self.AX):
            return super().estimate(dt, duty, ph)
        io = self.io
        vb = io.vbat()
        self.vb = vb if self.vb is None else self.vb + (vb - self.vb) * min(1.0, dt / 0.01)
        v0 = self.v
        Vsave = self.V
        self.V = self.volts()
        super().estimate(dt, duty, ph)                       # model step, and the yaw-rate speed in curves
        self.V = Vsave
        if self.AX and not self.curve:
            self.v = max(0.0, v0 + dt * G * (io.acc[0] - self.ax0))

    def step(self, io):
        if self.m == 1:
            self.ax0 = (self.ax0 * self.nax + io.acc[0]) / (self.nax + 1)
            self.nax += 1
            return super().step(io)
        if not (self.VSAG or self.A_MAX or self.A_LC):
            return super().step(io)
        Vsave = self.V
        self.V = self.volts()                                 # feed-forward with the voltage under load
        super().step(io)
        self.V = Vsave
        a = self.A_LC if (self.A_LC > 0.0 and self.m == 5 and io.t - self.tm < self.LC_S) else (self.A_MAX if self.m in (2, 5) else 0.0)
        if a > 0.0 and io.duty:
            cap = (self.v / self.KAPPA + (a + self.drag()) / self.K) / self.volts()
            io.duty = max(0.0, min(io.duty, cap))
