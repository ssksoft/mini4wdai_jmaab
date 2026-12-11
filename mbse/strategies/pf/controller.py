# -*- coding: utf-8 -*-
"""Platform controller: the core plus one variant.  Without a map it makes one (practice run at the variant's v_map)."""
from . import core
from .modes import MODES
from .variants import VARIANTS


class Controller:
    """Assembles estimator, planner, recovery and the variant's race mode; mapping mode when there is no map yet.

    Implements: DES_PF_VARIANT
    """
    def __init__(self, variant, cmap=None, final=False, **tune):
        self.var = VARIANTS[variant]() if isinstance(variant, str) else variant
        self.est = core.Estimator(self.var.vehicle, cmap)
        self.duty, self.map = 0.0, cmap
        if cmap is None:
            self.mapper = core.Mapper(self.est)
            return
        lim, a_brake = self.var.limits(final, tune)
        self.plan = core.Planner(cmap, lim, a_brake=a_brake)
        self.mode = MODES[self.var.mode](cmap, self.est, **self.var.mode_args)
        self.rec = core.Recovery(self.plan, self.est) if self.mode.recover else None

    def step(self, o):
        if self.map is None:                                   # practice run: slow and steady, build the map
            self.est.step(o, self.duty)
            self.mapper.step(o)
            if o["t"] < 2.0:
                return 0.0
            self.duty = core.drive(self.var.v_map, self.est, o["vbat"])
            return self.duty
        if self.rec:
            self.rec.step(o)
        self.est.step(o, self.duty)
        if o["t"] < 2.0:
            return 0.0
        vt = min(self.plan.target(self.est.s), self.mode.cap(o["t"]))
        if hasattr(self.mode, "hold") and self.mode.hold(vt):
            self.duty = -1.0 if self.est.v > 0.02 else 0.0
            return self.duty
        self.duty = core.drive(vt, self.est, o["vbat"])
        return self.duty


def practice(variant, rng, run, seconds=30.0, **car):
    """one practice run; returns the learned map (or None if it did not close)"""
    c = Controller(variant)
    run(c, rng, "endurance", run_s=seconds, **car)
    return c.mapper.map
