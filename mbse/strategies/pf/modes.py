# -*- coding: utf-8 -*-
"""Platform race modes.  A variant picks one; each gives a speed cap on top of the planner's limits."""
import math


class Endurance:
    """Laps in a fixed time: no cap; re-runs after course-outs are handled by the core's Recovery.

    Implements: DES_PF_MODE_ENDURANCE
    """
    recover = True

    def __init__(self, cmap, est, **kw):
        pass

    def cap(self, t):
        return 9.0


class StopAtLine:
    """N laps, then brake so that the car stops with its nose on the start line (lap length from the map).

    Implements: DES_PF_MODE_STOP
    """
    recover = False

    def __init__(self, cmap, est, laps=3, a_stop=1.6, **kw):
        self.map, self.est, self.laps, self.A_STOP = cmap, est, laps, a_stop

    def cap(self, t):
        if self.est.dist < (self.laps - 0.5) * self.map.L:
            return 9.0
        return math.sqrt(2 * self.A_STOP * max(0.0, self.laps * self.map.L - self.est.dist))

    def hold(self, vt):
        return vt < 0.05


class Rally:
    """N laps in a target time: hold the average speed that ends at the target (lap length from the map).

    Implements: DES_PF_MODE_RALLY
    """
    recover = False

    def __init__(self, cmap, est, laps=3, target=21.212, pace=1.12, **kw):
        self.map, self.est, self.laps, self.TARGET, self.PACE = cmap, est, laps, target, pace

    def cap(self, t):
        left_m, left_s = self.laps * self.map.L - self.est.dist, self.TARGET - (t - 2.0)
        return 9.0 if left_s <= 0.3 else self.PACE * left_m / left_s


MODES = dict(endurance=Endurance, stop=StopAtLine, rally=Rally)
