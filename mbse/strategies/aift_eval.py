# -*- coding: utf-8 -*-
"""Evaluation simulator of the AI-FT course (spec: trace need SIM_AIFT_EVAL).  Not part of either system.

The car follows its lane exactly.  Speed: point-mass motor model with battery sag, motor braking and slope gravity.
IMU signals (yaw rate, pitch rate, lateral and vertical acceleration) come from the path, with noise.
Course-outs (thresholds vary per car): slope crest faster than V_SLOPE (about 9 km/h, from the competition pages),
lane-change crest (climbing lane) faster than V_LC, wave faster than V_WAVE, curve faster than V_CURVE(R).
Far above the slope threshold the car turns over: DNF.

Competitions (scoring from the rule pages; rivals' best values are ASSUMED):
  GAT2026 / FSS2026  laps in 180 s; course-out -> 7 s lost, re-run from the same place; turned over -> run ends
  FSS2026 final      the slope's friction changes: slope threshold x0.85, braking x0.7
  FSS2025            event 1: 3 laps then stop with the nose on the start line (time 50 points, stop 50 points)
                     event 2: 3 laps as close as possible to 21.212 s (100 - 33.3 x error [s]); course-out = 0 points

Controller interface:  ctrl.step(obs) -> duty in [-1, 1] (negative = motor brake)
  obs: t, dt, yaw [dps, left +], pitch [dps, nose up +], ay [g, left +], az [g], vbat [V under load]

Optional sensors (run(..., sensors=(...)); without them nothing changes, not even the random numbers):
  "line"  reflective sensor at the nose: obs["line"] is True on the step after the nose crosses the start line
          (mounting offset N(0, 0.5 mm) per car, misses 0.5 % of crossings; ASSUMED: the line can be seen on the course)
  "enc"   wheel encoder: obs["enc"] counts, 1.7 mm per count; scale change since the practice run N(0, 0.1 %),
          wheels skid under motor braking (the count falls short by up to 4 %)
"""
import math
import random

G = 9.80665
LANE_PITCH = 0.117
R_LANE = {0: 0.41, 1: 0.41 + LANE_PITCH, 2: 0.41 + 2 * LANE_PITCH}   # inner, centre, outer (centre line of the lane)
NEXT = {2: 1, 1: 0, 0: 2}
START_LANE = 2                                                       # AI-FT: start in the outer lane
SLOPE_UP = 0.1 / math.sin(math.radians(15))
DT = 1.0 / 200
PENALTY_S = 7.0
START_S = 2.0                                                        # the clock starts after 2 s at rest (gyro zero)
RALLY_TARGET = 21.212
RIVAL = dict(t3=21.0, stop_mm=3.0)                                   # assumed best values of the rivals (FSS2025)


def circuit(lane):
    R1, R2 = R_LANE[lane], R_LANE[NEXT[lane]]
    return [dict(kind="str", L=0.60), dict(kind="slope", L=2 * SLOPE_UP + 0.10), dict(kind="str", L=0.50),
            dict(kind="curve", L=math.pi * R1, R=R1), dict(kind="lc", L=1.40, climb=(lane == 0)),
            dict(kind="wave", L=0.70), dict(kind="str", L=0.40), dict(kind="curve", L=math.pi * R2, R=R2)]


def lap():
    """one lap = 3 circuits from the start line in the outer lane; every segment gets its start distance s0"""
    segs, lane, s = [], START_LANE, 0.0
    for _ in range(3):
        for g in circuit(lane):
            segs.append(dict(g, lane=lane, s0=s))
            s += g["L"]
        lane = NEXT[lane]
    return segs, s


SEGS, LAP_M = lap()


def _ramp(x, x0, a0, a1, w=0.06):
    u = min(1.0, max(0.0, (x - x0) / w))
    return a0 + (a1 - a0) * (1 - math.cos(math.pi * u)) / 2


def pitch(seg, x):
    """road angle [rad], nose up +"""
    if seg["kind"] == "slope":
        a, up, top = math.radians(15.0), SLOPE_UP, 0.10
        if x < up:
            return _ramp(x, 0.0, 0.0, a) if x < up - 0.06 else _ramp(x, up - 0.06, a, 0.0)
        if x < up + top:
            return 0.0 if x < up + top - 0.06 else _ramp(x, up + top - 0.06, 0.0, -a)
        return _ramp(x, up + top - 0.06, 0.0, -a) if x < up + top + 0.06 else _ramp(x, 2 * up + top - 0.06, -a, 0.0)
    if seg["kind"] == "lc" and seg["climb"]:
        a = math.radians(10.0)
        if x < 0.7:
            return _ramp(x, 0.05, 0.0, a) if x < 0.35 else (_ramp(x, 0.35, a, 0.0) if x < 0.5 else 0.0)
        return _ramp(x, 0.85, 0.0, -a) if x < 1.05 else _ramp(x, 1.05, -a, 0.0)
    if seg["kind"] == "wave":
        return math.radians(5.0) * math.sin(2 * math.pi * x / 0.233)
    return 0.0


def curvature(seg, x):
    """1/m, left +; clockwise course"""
    if seg["kind"] == "curve":
        return -1.0 / seg["R"]
    if seg["kind"] == "lc" and not seg["climb"]:
        return math.radians(12.0) * math.pi / 1.40 * math.sin(2 * math.pi * x / 1.40)
    return 0.0


class Car:
    """one car condition (scenario)"""
    def __init__(self, rng, power="nimh32", motor="pro", friction=1.0):
        f = lambda sd: 1.0 + rng.gauss(0, sd)
        self.K, self.KAPPA = 2.9 * f(0.04), 2.0 * f(0.02)
        if motor == "fa130":                                         # assumed: single-shaft car, a little slower, +5 g
            self.K, self.KAPPA = self.K * 0.95, self.KAPPA * 0.95
        self.D, self.KB = 0.3 * f(0.15), 3.0 * f(0.1) * (0.7 if friction < 1 else 1.0)
        self.v0, self.dv = (2.75, 0.20) if power == "nimh32" else (4.15, 0.20)
        self.v0 += rng.gauss(0, 0.04)
        self.sag = 0.30 if power == "nimh32" else 0.15
        c = f(0.04)
        self.V_SLOPE, self.V_LC, self.V_WAVE = 2.5 * c * friction, 3.6 * c, 4.6 * c
        self.v_curve = lambda R: (4.4 + 1.5 * (R - 0.41)) * c
        self.noise = rng


ENC_M = 0.0017


class Track:
    """position on the repeating lap, speed, and the sensor model"""
    def __init__(self, car, rng, sensors=()):
        self.car, self.rng, self.sensors = car, rng, tuple(sensors)
        self.i, self.x, self.v, self.dist, self.prev_th = 0, 0.0, 0.0, 0.0, 0.0
        if self.sensors:                     # own random numbers, so the car and IMU noise stay as without sensors
            sr = random.Random(sum(rng.getstate()[1][:8]))
            self.srng, self.line_off, self.enc_k = sr, sr.gauss(0, 0.0005), 1 + sr.gauss(0, 0.001)
            self.line_flag, self.enc, self.duty = False, 0.0, 0.0

    @property
    def seg(self):
        return SEGS[self.i]

    def s_lap(self):
        return self.seg["s0"] + self.x

    def sense(self, t, duty, run_s):
        c, seg, n = self.car, self.seg, self.rng.gauss
        th = pitch(seg, self.x)
        dth = (th - self.prev_th) / DT
        self.prev_th = th
        w = self.v * curvature(seg, self.x)
        vb = c.v0 - c.dv * min(1.0, t / max(run_s, 1.0)) - c.sag * abs(duty)
        o = dict(t=t, dt=DT, yaw=math.degrees(w) + n(0, 1.0), pitch=math.degrees(dth) + n(0, 3.0),
                 ay=self.v * w / G + n(0, 0.03), az=math.cos(th) + self.v * dth / G + n(0, 0.03), vbat=vb)
        if "line" in self.sensors:
            o["line"], self.line_flag = self.line_flag, False
        if "enc" in self.sensors:
            o["enc"] = int(self.enc / ENC_M)
        return o

    def move(self, duty, vbat):
        """advance one step; returns the course-out kind or None"""
        c, seg = self.car, self.seg
        th = pitch(seg, self.x)
        if duty >= 0:
            a = c.K * (duty * vbat - self.v / c.KAPPA) - c.D
        else:
            a = -c.KB * (-duty) * self.v - c.D - self.v / c.KAPPA * 0.2
        a -= G * math.sin(th)
        v_old = self.v
        self.v = max(0.0, self.v + a * DT)
        x_old, self.x = self.x, self.x + self.v * DT
        d_old = self.dist
        self.dist += self.v * DT
        if self.sensors:
            n0, n1 = math.floor((d_old - self.line_off) / LAP_M), math.floor((self.dist - self.line_off) / LAP_M)
            if n1 > n0 and n1 >= 1 and self.srng.random() > 0.005:
                self.line_flag = True
            skid = 0.04 * min(1.0, -duty) * min(1.0, self.v / 2.0) if duty < 0 else 0.0
            self.enc += self.v * DT * self.enc_k * (1 - skid)
        out = None
        if seg["kind"] == "slope":
            crest = SLOPE_UP + 0.10 - 0.06
            if x_old < crest <= self.x:
                if v_old > 1.3 * c.V_SLOPE:
                    out = "flip"
                elif v_old > c.V_SLOPE:
                    out = "slope"
        elif seg["kind"] == "lc" and seg["climb"] and x_old < 0.7 <= self.x and v_old > c.V_LC:
            out = "lc"
        elif seg["kind"] == "wave" and v_old > c.V_WAVE:
            out = "wave"
        elif seg["kind"] == "curve" and v_old > c.v_curve(seg["R"]):
            out = "curve"
        while self.x >= self.seg["L"]:
            self.x -= self.seg["L"]
            self.i = (self.i + 1) % len(SEGS)
        return out


def run(ctrl, rng, mode, run_s=180.0, power="nimh32", motor="pro", friction=1.0, car=None, sensors=()):
    """one run. mode: 'endurance' | 'stop' (3 laps and stop on the line) | 'rally' (3 laps, time at the line)"""
    car = car or Car(rng, power, motor, friction)
    tr = Track(car, rng, sensors)
    t, duty, outs, lost = 0.0, 0.0, [], 0.0
    t_end = START_S + (run_s if mode == "endurance" else 60.0)
    t3, stopped = None, False
    while t < t_end:
        obs = tr.sense(t, duty, run_s)
        duty = max(-1.0, min(1.0, ctrl.step(obs)))
        out = tr.move(duty, obs["vbat"])
        t += DT
        if out:
            outs.append((round(t, 1), out, round(tr.dist / LAP_M, 2)))
            if mode != "endurance" or out == "flip":
                break
            tr.v, t, lost = 0.0, t + PENALTY_S, lost + PENALTY_S        # picked up, re-run from the same place
        if mode == "rally" and t3 is None and tr.dist >= 3 * LAP_M:
            t3 = t - START_S
            break
        if mode == "stop" and tr.dist > 2.5 * LAP_M and tr.v < 1e-3:
            t3, stopped = t - START_S, True
            break
    laps = int(tr.dist // LAP_M)
    res = dict(laps=laps, dist=round(tr.dist, 2), outs=outs, lost=lost,
               dnf=bool(outs and outs[-1][1] == "flip"), failed=bool(outs) and mode != "endurance")
    if mode == "stop":
        err = abs(tr.dist - 3 * LAP_M) if stopped else None
        res.update(t3=t3, stop_mm=None if err is None else 1000 * err)
    if mode == "rally":
        res.update(t3=t3)
    return res


# ---------------------------------------------------------------- scoring (rules)
def score_endurance(r):
    return r["laps"]


def score_stop(r):
    if r["failed"] or r.get("stop_mm") is None:
        return 0.0
    return min(50.0, 50 * RIVAL["t3"] / r["t3"]) + min(50.0, 50 * RIVAL["stop_mm"] / max(r["stop_mm"], 0.1))


def score_rally(r):
    if r["failed"] or r.get("t3") is None:
        return 0.0
    return max(0.0, 100 - 33.3 * abs(r["t3"] - RALLY_TARGET))
