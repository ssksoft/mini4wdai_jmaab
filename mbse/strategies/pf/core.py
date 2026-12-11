# -*- coding: utf-8 -*-
"""Platform core: shared by every competition.  Nothing here knows the course, the battery or the race format;
those come from the map (learned on a practice run) and from the variant.  Requirements: PSR_C_*.  Design: DES_PF_*.
"""
import math

G = 9.80665


class Map:
    """The course as learned on a practice run: lap length, curves (start, end, radius), nose-up features
    (start, crest, rise).  Kept between runs, as in flash memory.

    Implements: DES_PF_MAP
    """
    def __init__(self, L, curves, features):
        self.L, self.curves, self.features = L, curves, features


class Estimator:
    """Speed from the variant's vehicle model, corrected in curves by v = a_y / yaw rate; pitch angle from the gyro;
    position along the lap, snapped to the map at curve entry, curve exit and large nose-up features.

    Implements: DES_PF_EST
    """
    def __init__(self, vehicle, cmap=None):
        self.K, self.KAPPA, self.D, self.KB = vehicle
        self.map, self.v, self.s, self.dist, self.theta, self.h = cmap, 0.0, 0.0, 0.0, 0.0, 0.0
        self.curve_n, self.in_curve, self.entered, self.exited = 0, False, False, False

    def _snap(self, targets, window):
        if not self.map or not targets:
            return
        L = self.map.L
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
        self.entered = self.exited = False
        if w < -2.5:
            self.v += 0.1 * (o["ay"] * G / w - self.v)
            self.curve_n += 1
            if self.curve_n == 3 and not self.in_curve:
                self.in_curve = self.entered = True
                self._snap([c[0] for c in self.map.curves] if self.map else [], 0.6)
        else:
            if self.in_curve and self.curve_n == 0:
                self.in_curve, self.exited = False, True
                self._snap([c[1] for c in self.map.curves] if self.map else [], 0.6)
            self.curve_n = 0 if w > -2.0 else self.curve_n
        if self.map and o["pitch"] > 250 and not self.in_curve:
            self._snap([f[0] + 0.03 for f in self.map.features if f[2] >= 0.075], 0.4)
        step = self.v * dt
        self.h += math.sin(self.theta) * step
        self.s = (self.s + step) % self.map.L if self.map else self.s + step
        self.dist += step


class Mapper:
    """Practice run: records curves (radius = a_y / yaw rate^2) and nose-up features (rise from the pitch angle) and
    closes the map when the sequence of curves repeats (any number of lanes, any course).

    Implements: DES_PF_MAP
    """
    def __init__(self, est):
        self.e, self.curves, self.features, self.map = est, [], [], None
        self.cur, self.Rs, self.feat = None, [], None

    def step(self, o):
        e = self.e
        w = math.radians(o["yaw"])
        if e.entered:
            self.cur, self.Rs = e.s - 3 * e.v * o["dt"], []
        if e.in_curve and w < -2.5:
            self.Rs.append(abs(o["ay"] * G) / (w * w))
        if e.exited and self.cur is not None and self.Rs:
            self.curves.append((self.cur, e.s, sum(self.Rs) / len(self.Rs)))
            self.cur = None
            self.close()
        if self.feat is None and o["pitch"] > 120 and not e.in_curve:
            self.feat = [e.s, e.s, e.h, e.h]                    # start, crest, h at start, h max
        elif self.feat is not None:
            if e.h > self.feat[3]:
                self.feat[1], self.feat[3] = e.s, e.h
            if e.s - self.feat[0] > 0.15 and e.h < self.feat[2] + 0.3 * (self.feat[3] - self.feat[2]) or e.s - self.feat[0] > 1.2:
                if self.feat[3] - self.feat[2] > 0.002:                 # ignore noise
                    self.features.append((self.feat[0], self.feat[1], self.feat[3] - self.feat[2]))
                self.feat = None

    def close(self):
        C, n = self.curves, len(self.curves)
        if self.map or n < 8:
            return
        gap = lambda i: C[i + 1][0] - C[i][1]
        for P in range(2, n - 1, 2):
            pairs = range(0, n - P - 1)
            if len(pairs) >= 1 and all(abs(C[i][2] - C[i + P][2]) < 0.12 * C[i][2] and
                                       abs(gap(i) - gap(i + P)) < 0.15 * max(gap(i), 0.2) for i in pairs):
                L = C[P][0] - C[0][0]
                self.map = Map(L, [(a % L, b % L if b % L > a % L else b % L + L, R) for a, b, R in C[:P]],
                               [f for f in self.features if f[0] < L])
                return


class Planner:
    """Speed limit at every curve (from its radius) and every nose-up feature (from its rise: high, mid, small), from
    the variant's table, and the braking curve before it.

    Implements: DES_PF_PLAN
    """
    H_HIGH, H_MID = 0.075, 0.03

    def __init__(self, cmap, lim, curve_k=1.5, a_brake=3.0):
        self.map, self.lim, self.CURVE_K, self.A_BRAKE = cmap, dict(lim), curve_k, a_brake
        self.build()

    def kind(self, rise):
        return "high" if rise >= self.H_HIGH else "mid" if rise >= self.H_MID else "small"

    def build(self):
        P = [(a, b, self.lim["curve"] + self.CURVE_K * (R - 0.41), "curve") for a, b, R in self.map.curves]
        for s0, crest, rise in self.map.features:
            k = self.kind(rise)
            P.append((crest - 0.04, crest + 0.04, self.lim[k], k))
        L = self.map.L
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
        near = [(min(abs(s - a), abs(s - b)) if not a <= s <= b else 0.0, k) for a, b, v, k in self.P if a - 0.2 <= s <= b + 0.6]
        return min(near)[1] if near else None


class Recovery:
    """After a course-out and re-run (the clock jumps): the car starts from rest, and the limit of the place where it
    went out is lowered by 4 %.

    Implements: DES_PF_RECOVER
    """
    def __init__(self, planner, est):
        self.p, self.est, self.t_last = planner, est, 0.0

    def step(self, o):
        if o["t"] - self.t_last > 1.0 and self.t_last > 0:
            self.est.v = 0.0
            k = self.p.kind_at(self.est.s)
            if k:
                self.p.lim[k] *= 0.96
                self.p.build()
        self.t_last = o["t"]


def drive(vt, est, vbat, gain=2.0):
    """Duty from the target speed: feed-forward from the vehicle model plus proportional correction.

    Implements: DES_PF_DRIVE
    """
    ff = (vt / est.KAPPA + est.D / est.K) / max(vbat, 0.5)
    return max(-1.0, min(1.0, ff + gain * (vt - est.v)))
