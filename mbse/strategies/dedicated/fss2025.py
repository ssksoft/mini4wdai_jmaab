# -*- coding: utf-8 -*-
"""Dedicated controller for FSS2025: AI-FT course, NiMH 2 cells (3.2 V), MA chassis + Mach-Dash PRO.
Event 1: 3 laps, then stop with the nose on the start line.  Event 2: 3 laps in 21.212 s.  A course-out scores 0.

Copied from the GAT2026 controller: no re-run (so no recovery), safer limits, plus stopping and pacing.  Requirements: DSR_F25_*.  Design: DES_D_F25_*.
"""
import math

G = 9.80665


class Course:
    """The AI-FT course as a table (from the drawing; start line, outer lane, clockwise).  Lengths [m], radius [m].

    Implements: DES_D_F25_COURSE
    """
    CIRCUITS = [  # kind, length, radius, climbs
        [("str", 0.60, 0, 0), ("slope", 0.87, 0, 0), ("str", 0.50, 0, 0), ("curve", 2.02, 0.644, 0),
         ("lc", 1.40, 0, 0), ("wave", 0.70, 0, 0), ("str", 0.40, 0, 0), ("curve", 1.66, 0.527, 0)],
        [("str", 0.60, 0, 0), ("slope", 0.87, 0, 0), ("str", 0.50, 0, 0), ("curve", 1.66, 0.527, 0),
         ("lc", 1.40, 0, 0), ("wave", 0.70, 0, 0), ("str", 0.40, 0, 0), ("curve", 1.29, 0.41, 0)],
        [("str", 0.60, 0, 0), ("slope", 0.87, 0, 0), ("str", 0.50, 0, 0), ("curve", 1.29, 0.41, 0),
         ("lc", 1.40, 0, 1), ("wave", 0.70, 0, 0), ("str", 0.40, 0, 0), ("curve", 2.02, 0.644, 0)]]

    def __init__(self):
        self.segs, s = [], 0.0
        for c in self.CIRCUITS:
            for kind, L, R, climb in c:
                self.segs.append(dict(kind=kind, L=L, R=R, climb=climb, s0=s))
                s += L
        self.L = s
        self.curve_starts = [g["s0"] for g in self.segs if g["kind"] == "curve"]
        self.curve_ends = [g["s0"] + g["L"] for g in self.segs if g["kind"] == "curve"]
        self.slope_starts = [g["s0"] for g in self.segs if g["kind"] == "slope"]


class Estimator:
    """Speed from the vehicle model, corrected in curves by v = a_y / yaw rate; position along the lap from the speed,
    snapped to the table at curve entry, curve exit and the slope's nose-up.

    Implements: DES_D_F25_EST
    """
    K, KAPPA, D, KB = 2.9, 2.0, 0.3, 3.0          # MA + Mach-Dash PRO, fitted to the real car

    def __init__(self, course):
        self.c, self.v, self.s, self.dist, self.theta = course, 0.0, 0.0, 0.0, 0.0
        self.curve_n, self.in_curve = 0, False

    def _snap(self, targets, window=0.6):
        L = self.c.L
        best = min(targets, key=lambda p: abs((p - self.s + L / 2) % L - L / 2))
        d = (best - self.s + L / 2) % L - L / 2
        if abs(d) < window:
            self.s = best % L
            self.dist += d

    def step(self, o, duty):
        dt, w = o["dt"], math.radians(o["yaw"])
        self.theta = (self.theta + math.radians(o["pitch"]) * dt) * (1 - dt / 1.0)
        if duty >= 0:
            a = self.K * (duty * o["vbat"] - self.v / self.KAPPA) - self.D
        else:
            a = -self.KB * (-duty) * self.v - self.D
        self.v = max(0.0, self.v + (a - G * math.sin(self.theta)) * dt)
        if w < -2.5:
            self.v += 0.1 * (o["ay"] * G / w - self.v)
            self.curve_n += 1
            if self.curve_n == 3 and not self.in_curve:
                self.in_curve = True
                self._snap(self.c.curve_starts)
        else:
            if self.in_curve and self.curve_n == 0:
                self.in_curve = False
                self._snap(self.c.curve_ends)
            self.curve_n = 0 if w > -2.0 else self.curve_n
        if o["pitch"] > 250 and not self.in_curve:
            self._snap([p + 0.03 for p in self.c.slope_starts], 0.4)
        self.s = (self.s + self.v * dt) % self.c.L
        self.dist += self.v * dt


class Planner:
    """Speed limit at every place (slope crest, climbing lane change, curves, wave) and the braking curve before it.

    Implements: DES_D_F25_PLAN
    """
    A_BRAKE, CURVE_K = 3.0, 1.5

    def __init__(self, course):
        self.c = course
        self.lim = dict(slope=2.1, lc=3.1, wave=4.0, curve=3.9)    # curve: at R = 0.41 m, + CURVE_K x (R - 0.41)
        self.build()

    def build(self):
        P = []
        for g in self.c.segs:
            s0 = g["s0"]
            if g["kind"] == "slope":
                P.append((s0 + 0.40, s0 + 0.46, self.lim["slope"], "slope"))
            elif g["kind"] == "lc" and g["climb"]:
                P.append((s0 + 0.66, s0 + 0.74, self.lim["lc"], "lc"))
            elif g["kind"] == "curve":
                P.append((s0, s0 + g["L"], self.lim["curve"] + self.CURVE_K * (g["R"] - 0.41), "curve"))
            elif g["kind"] == "wave":
                P.append((s0, s0 + g["L"], self.lim["wave"], "wave"))
        L = self.c.L
        self.P = P + [(a + L, b + L, v, k) for a, b, v, k in P]

    def target(self, s):
        best = 9.0
        for a, b, v, _ in self.P:
            if a <= s <= b:
                best = min(best, v)
            elif s < a < s + 4.0:
                best = min(best, math.sqrt(v * v + 2 * self.A_BRAKE * (a - s)))
        return best

    def kind_at(self, s):
        """the limited place the car is in or has just passed"""
        near = [(min(abs(s - a), abs(s - b)) if not a <= s <= b else 0.0, k) for a, b, v, k in self.P if a - 0.2 <= s <= b + 0.6]
        return min(near)[1] if near else None


class Stop:
    """Event 1: after 3 laps, brake so that the car stops with its nose on the start line.

    Implements: DES_D_F25_STOP
    """
    A_STOP = 1.6

    def __init__(self, course, est):
        self.c, self.est = course, est

    def cap(self):
        left = 3 * self.c.L - self.est.dist
        if self.est.dist < 2.5 * self.c.L:
            return 9.0
        return math.sqrt(2 * self.A_STOP * max(0.0, left))


class Rally:
    """Event 2: hold the average speed that ends 3 laps at the target time.

    Implements: DES_D_F25_RALLY
    """
    TARGET, PACE = 21.212, 1.12

    def __init__(self, course, est):
        self.c, self.est = course, est

    def cap(self, t):
        left_m, left_s = 3 * self.c.L - self.est.dist, self.TARGET - (t - 2.0)
        return 9.0 if left_s <= 0.3 else self.PACE * left_m / left_s


class Controller:
    """Duty from the target speed: feed-forward from the vehicle model plus proportional correction.

    Implements: DES_D_F25_DRIVE
    """
    GAIN = 2.0

    def __init__(self, event="stop", **tune):
        self.course = Course()
        self.est, self.plan = Estimator(self.course), Planner(self.course)
        self.plan.lim.update(tune)
        self.plan.build()
        self.event = Stop(self.course, self.est) if event == "stop" else Rally(self.course, self.est)
        self.duty = 0.0

    def step(self, o):
        self.est.step(o, self.duty)
        if o["t"] < 2.0:                              # standing still: gyro zero (as the real car)
            return 0.0
        e = self.est
        vt = min(self.plan.target(e.s), self.event.cap() if isinstance(self.event, Stop) else self.event.cap(o["t"]))
        if isinstance(self.event, Stop) and vt < 0.05:
            self.duty = -1.0 if e.v > 0.02 else 0.0
            return self.duty
        ff = (vt / e.KAPPA + e.D / e.K) / max(o["vbat"], 0.5)
        self.duty = max(-1.0, min(1.0, ff + self.GAIN * (vt - e.v)))
        return self.duty
