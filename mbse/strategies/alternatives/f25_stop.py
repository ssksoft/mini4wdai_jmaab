# -*- coding: utf-8 -*-
"""Design alternatives for the platform's FSS2025 car, made because PSR_V_F25_01 (event 1, 80 points) fails:
the car stops 40-50 mm from the line, and 80 points needs about 5 mm.  The adopted platform (pf/) is not changed;
each alternative is a variant plus, for B and C, a sensor and an estimator that uses it.

  A  values only: search the stop deceleration and the limits again, over a wider range
  B  add a reflective sensor that sees the start line: snap the position at every line, creep to the last line
     and brake on seeing it
  C  add a wheel encoder: distance from the wheel instead of the vehicle model (the map is in encoder units too)
  D  B + C (made after evaluating B and C: B stalls while creeping because it does not know its true speed)
"""
import math

from pf import controller as PF
from pf import core
from pf.modes import MODES, StopAtLine
from pf.variants import FSS2025Rally, FSS2025Stop


class LineSnap:
    """Mixed into an estimator: at every start line seen, the position is set to the line (lap start), and the lap
    length of this run is measured line to line.

    Implements: DES_ALT_F25_B, DES_ALT_F25_D
    """
    def __init__(self, vehicle, cmap=None):
        super().__init__(vehicle, cmap)
        self.lines, self.L_run = 0, cmap.L if cmap else None

    def step(self, o, duty):
        super().step(o, duty)
        if o.get("line") and self.map:
            L, half = self.map.L, self.v * o["dt"] * 0.5            # seen one step late: half a step on average
            n = max(1, round(self.dist / L))
            if n >= 2:                                              # the lap as this run measures it (line to line)
                self.L_run = L + (self.dist - n * L)
            self.dist, self.s = n * L + half, half % L
            self.lines = n


class EncoderEstimator(core.Estimator):
    """The core estimator, but distance and speed come from the wheel encoder (map snaps are kept).

    Implements: DES_ALT_F25_C
    """
    M = 0.0017

    def __init__(self, vehicle, cmap=None):
        super().__init__(vehicle, cmap)
        self.enc0, self.v_enc = None, 0.0

    def step(self, o, duty):
        s0, d0 = self.s, self.dist
        super().step(o, duty)
        if o.get("enc") is None:
            return
        if self.enc0 is None:
            self.enc0 = o["enc"]
        d = (o["enc"] - self.enc0) * self.M
        self.enc0 = o["enc"]
        self.v_enc += 0.2 * (d / o["dt"] - self.v_enc)              # smoothed: one count is 1.7 mm
        corr = d - self.v * o["dt"]                                 # replace the model's step by the measured one
        self.s = (self.s + corr) % self.map.L if self.map else self.s + corr
        self.dist += corr
        self.v += 0.05 * (self.v_enc - self.v)                      # the model's speed, pulled to the measured one


class LineEstimator(LineSnap, core.Estimator):
    """Start-line sensor on the core estimator.

    Implements: DES_ALT_F25_B
    """


class LineEncoderEstimator(LineSnap, EncoderEstimator):
    """Start-line sensor and wheel encoder.

    Implements: DES_ALT_F25_D
    """


class StopOnLine(StopAtLine):
    """Brake to a creep before the last line (from the estimate), creep, and brake hard when the sensor sees it.

    Implements: DES_ALT_F25_B
    """
    def __init__(self, cmap, est, laps=3, a_stop=1.6, margin=0.08, v_creep=0.05, **kw):
        super().__init__(cmap, est, laps, a_stop)
        self.margin, self.v_creep = margin, v_creep

    def cap(self, t):
        left = (self.laps - 1) * self.map.L + self.est.L_run - self.est.dist
        if self.est.dist < (self.laps - 0.5) * self.map.L:
            return 9.0
        if left <= self.margin:
            return self.v_creep
        return math.sqrt(self.v_creep ** 2 + 2 * self.A_STOP * (left - self.margin))

    def hold(self, vt):
        return self.est.lines >= self.laps


MODES["stop_line"] = StopOnLine


class AltA(FSS2025Stop):
    """Alternative A: the adopted FSS2025 variant, values searched again over a wider range (no new parts).

    Implements: DES_ALT_F25_A
    """
    sensors, estimator = (), core.Estimator


class AltARally(FSS2025Rally):
    """Alternative A in event 2: the adopted variant (no new parts).

    Implements: DES_ALT_F25_A
    """
    sensors, estimator = (), core.Estimator


class AltB(FSS2025Stop):
    """Alternative B: start-line sensor; stop mode that creeps to the line and brakes on seeing it.

    Implements: DES_ALT_F25_B
    """
    sensors, estimator = ("line",), LineEstimator
    mode, mode_args = "stop_line", dict(laps=3, a_stop=1.6, margin=0.08, v_creep=0.05)


class AltBRally(FSS2025Rally):
    """Alternative B in event 2: the same car (the sensor is fitted), the line snaps the position every lap.

    Implements: DES_ALT_F25_B
    """
    sensors, estimator = ("line",), LineEstimator


class AltC(FSS2025Stop):
    """Alternative C: wheel encoder for distance and speed.

    Implements: DES_ALT_F25_C
    """
    sensors, estimator = ("enc",), EncoderEstimator


class AltCRally(FSS2025Rally):
    """Alternative C in event 2: the same car with the encoder.

    Implements: DES_ALT_F25_C
    """
    sensors, estimator = ("enc",), EncoderEstimator


class AltD(AltB):
    """Alternative D (= B + C, made after B and C were evaluated): start-line sensor and wheel encoder; the encoder gives
    the true speed while creeping, so the car does not stall before the line.

    Implements: DES_ALT_F25_D
    """
    sensors, estimator = ("line", "enc"), LineEncoderEstimator


class AltDRally(FSS2025Rally):
    """Alternative D in event 2.

    Implements: DES_ALT_F25_D
    """
    sensors, estimator = ("line", "enc"), LineEncoderEstimator


ALTS = dict(A=dict(stop=AltA, rally=AltARally), B=dict(stop=AltB, rally=AltBRally), C=dict(stop=AltC, rally=AltCRally),
            D=dict(stop=AltD, rally=AltDRally))


class Controller(PF.Controller):
    """The platform controller with the variant's estimator (the sensor it needs).

    Implements: DES_ALT_F25_B, DES_ALT_F25_C, DES_ALT_F25_D
    """
    def __init__(self, variant, cmap=None, final=False, **tune):
        super().__init__(variant, cmap, final, **tune)
        cls = getattr(self.var, "estimator", core.Estimator)
        if cls is not core.Estimator:
            self.est = cls(self.var.vehicle, cmap)
            for part in ("mode", "rec"):
                if getattr(self, part, None) is not None:
                    getattr(self, part).est = self.est
            if cmap is None:
                self.mapper.e = self.est


def practice(variant, rng, run, seconds=30.0, **car):
    c = Controller(variant)
    run(c, rng, "endurance", run_s=seconds, sensors=variant.sensors, **car)
    return c.mapper.map
