# -*- coding: utf-8 -*-
"""real_v7_map.py - drive slowly until the whole course is mapped, then follow a speed plan made from the map

Map         at V_MAP the car records, between two curves, the straight's length (speed integrated) and where on it a
            ramp (pitch rate above CLIMB_DPS) or the flat crossing of the lane change (S bends) is; for every curve
            its angle and radius (r = sum(lateral acc) / sum(yaw rate^2)).  The course is mapped when the curves
            add up to 720 deg (two laps: the lane change takes the car to the other lane, so the lanes repeat every
            two laps).  Nothing about the layout is assumed.
Plan        a speed limit per curve and per lane-change zone (ramp or crossing):
            PLAN=table  from a small table (outer / inner curve by radius, ramp right after a curve or after a straight,
                        crossing, top speed on straights): T_OUT, T_IN, T_RAMP_C, T_RAMP_S, T_X, T_STR;
                        optional finer classes: 90 deg curves (T_OUT90, T_IN90), curves and straights after / on a
                        long straight (T_OUT_L, T_IN_L, T_STR_L; LONG_M)
            PLAN=pc     the map is written to MAP_OUT; a PC rebuilds the course from it and plans by simulation
                        (mbse/education/u8_map_plan.py); the plan is read from PLAN_DIR/<map key>.json.
                        (In the simulation the run is repeated with the plan in place, so the plan is there when the
                        map is done.  On the real car it would come back over BLE, or after a mapping run.)
                        No plan file -> the table plan.
Driving     the limit ahead is braked for with v^2 = v_lim^2 + 2 A_BRAKE (d - MARGIN_M) (a point-mass model);
            the speed estimate and the duty are those of real_v4 (vehicle model + yaw rate x radius in curves).
            Where the car is: idx = the unit (straight + the curve after it) the car is on, counted from the map's
            first curve and re-set at every ramp; x = distance since the last curve ended.
Where (self-check)  a climb is taken as the ramp only if the heading is a multiple of 720 deg (+-GATE_DEG) from the
            last ramp (the lane change comes every two laps); any other climb (a bump at the flat crossing...) only
            brakes.  At every curve the heading is compared with the map (from the last ramp, adding the curves on the
            way); off by more than CHECK_DEG -> the car is lost: drive at V_MAP until the next ramp, then re-sync.
            FAKE_X=1 (a test) fires one false climb at the flat crossing after the map is done; FAKE_X=2 instead moves
            the car's place on the map by two units there (lost without any climb).
Warnings    (WARN=1) after a ramp, vertical acceleration below -KNOCK_G within WATCH_S; in a curve or a crossing
            zone, a roll rate above ROLL_DPS.  Each warning lowers the limit of that place by DOWN (not below FLOOR)
            for the rest of the run.  (Thresholds from the logs of method A: mbse/education/u8_map_plan.py STAGE=signs.)
MAP_IN      (for the PC's own simulations) a map and plan file: drive at V_MAP until the first ramp, then the plan.
"""
import json
import math
import os

G = 9.80665
S_LEN = 0.465                    # length of a straight piece [m] (parts_manifest.json); lane change = 2 pieces
ZONE = (-0.15, 0.80)             # lane-change zone around the point where the ramp / S bend was seen [m]


def map_key(units):
    """a short name of the map: per curve: sign, 45 deg steps, straight before it in pieces, ramp / crossing place"""
    def q(x):
        return "-" if x is None else "%d" % round(x / S_LEN)
    return "_".join("%s%d.%s.%s.%s" % ("R" if u["sgn"] > 0 else "L", round(u["ang"] / 45.0), q(u["L"]), q(u["ramp"]),
                                      q(u["cross"])) for u in units)


def table_plan(units, T_OUT, T_IN, T_RAMP_C, T_RAMP_S, T_X, R_SPLIT, NEAR_M, T_STR=9.0, fine=None):
    """fine (optional, the finer table): T_OUT90 / T_IN90 for curves of about 90 deg, T_OUT_L / T_IN_L as a cap for a
    curve after a long straight (measured length >= LONG_M), T_STR_L top speed on long straights; None = as the base"""
    f = {k: v for k, v in (fine or {}).items() if v is not None}
    long_m = f.get("LONG_M", 99.0)
    vc, vs = [], []
    for u in units:
        out = u["r"] >= R_SPLIT
        v = T_OUT if out else T_IN
        if u["ang"] < 135.0:
            v = f.get("T_OUT90" if out else "T_IN90", v)
        if u["L"] >= long_m:
            v = min(v, f.get("T_OUT_L" if out else "T_IN_L", v))
        vc.append(v)
        vs.append(f.get("T_STR_L", T_STR) if u["L"] >= long_m else T_STR)
    vr = [None if u["ramp"] is None else (T_RAMP_C if u["ramp"] < NEAR_M else T_RAMP_S) for u in units]
    vx = [None if u["cross"] is None else T_X for u in units]
    return dict(vc=vc, vr=vr, vx=vx, vs=vs)


class Controller:
    CONTROL_HZ = 285

    def __init__(self, K=2.9, KAPPA=2.0, D=0.3, LEARN=1.0, GAIN=2.5, A_BRAKE=8.0, MARGIN_M=0.15, BRAKE_S=0.12,
                 CLIMB_DPS=200.0, W_CURVE=1.5, CURVE_DEG=55.0, S_MAX_DEG=75.0, GATE_DEG=45.0, CHECK_DEG=60.0, FAKE_X=0, V_MAP=2.6, V_STR=9.0,
                 T_OUT=4.7, T_IN=4.0, T_RAMP_C=4.0, T_RAMP_S=4.0, T_X=4.2, T_STR=9.0, R_SPLIT=0.5, NEAR_M=0.1,
                 T_OUT90=None, T_IN90=None, T_OUT_L=None, T_IN_L=None, T_STR_L=None, LONG_M=1.7,
                 WARN=0, KNOCK_G=2.5, ROLL_DPS=1000.0, WATCH_S=0.7, DOWN=0.2, FLOOR=2.6,
                 PLAN="table", PLAN_DIR="", MAP_OUT="", MAP_IN="", RUN_S=10.0, V_TARGET=0.0, OUT="", **ignored):
        self.K, self.KAPPA, self.D0, self.LEARN, self.GAIN, self.A, self.MARGIN = K, KAPPA, D, LEARN, GAIN, A_BRAKE, MARGIN_M
        self.BRAKE_S, self.CLIMB, self.W_CURVE, self.CURVE_DEG, self.S_MAX_DEG = BRAKE_S, CLIMB_DPS, W_CURVE, CURVE_DEG, S_MAX_DEG
        self.V_MAP, self.V_STR = V_MAP, V_STR
        self.TAB = (T_OUT, T_IN, T_RAMP_C, T_RAMP_S, T_X, R_SPLIT, NEAR_M, T_STR)
        self.FINE = dict(T_OUT90=T_OUT90, T_IN90=T_IN90, T_OUT_L=T_OUT_L, T_IN_L=T_IN_L, T_STR_L=T_STR_L, LONG_M=LONG_M)
        self.PLAN, self.PLAN_DIR, self.MAP_OUT, self.MAP_IN = PLAN, PLAN_DIR, MAP_OUT, MAP_IN
        self.RUN_S, self.VT, self.OUT = RUN_S, V_TARGET, OUT
        self.WARN, self.KNOCK, self.ROLL, self.WATCH, self.DOWN, self.FLOOR = WARN, KNOCK_G, ROLL_DPS, WATCH_S, DOWN, FLOOR
        self.GATE, self.CHECK, self.FAKE_X = GATE_DEG, CHECK_DEG, FAKE_X

    # ------------------------------------------------------------------ setup
    def setup(self, io):
        io.duty = 0.0
        self.m, self.tm = 1, 0.0
        self.s, self.n, self.b, self.vsum = [0.0] * 3, 0, [0.0] * 3, 0.0
        self.w, self.k, self.V, self.v = 0.0, 0, 2.7, 0.0
        self.raw = 0.0
        self.Dc, self.Ds, self.t_str = self.D0, {}, 0.0
        # element tracking
        self.turn, self.in_curve, self.csgn, self.c0raw = False, False, 0, 0.0
        self.rsum, self.wsum, self.rn = 0.0, 0.0, 0
        self.x, self.x_turn = 0.0, 0.0              # distance since the last curve ended / where the last turning began
        self.ramp, self.cross, self.t_climb = None, None, -9.0
        self.ramp_exit = False                      # climbed while still in the curve: the ramp is at its exit
        # map / plan
        self.phase, self.units, self.total, self.idx = "map", None, 0.0, 0
        self.plan, self.plan_src = None, "-"
        self.watch = None                           # [plan key, unit, end time or None (= while in the place), worst]
        self.n_warn = 0
        self.ramp_psi, self.n_lost, self.n_reject, self.faked = None, 0, 0, False   # heading of the last ramp
        if self.MAP_IN:
            d = json.load(open(self.MAP_IN))
            self.units, self.plan, self.phase, self.plan_src = d["units"], d["plan"], "sync", "given"
        self.f = open(self.OUT, "w") if self.OUT else None
        if self.f:
            self.f.write("time_s,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g,duty,mode,v_est,phase,idx,x,lim\n")

    def _set(self, m, t):
        self.m, self.tm = m, t

    # ------------------------------------------------------------------ elements
    def radius(self):
        if self.phase in ("plan", "sync") and self.units and self.in_curve:
            return self.units[self.idx]["r"]
        return self.rsum / self.wsum if self.rn >= 20 else None

    def track(self, ay_g):
        w = math.radians(self.w)
        sg = 1 if w > 0 else -1
        turning = abs(w) > self.W_CURVE and (not self.turn or sg == self.csgn)
        if turning and not self.turn:
            self.turn, self.csgn, self.c0raw = True, sg, self.raw
            self.rsum, self.wsum, self.rn, self.x_turn = 0.0, 0.0, 0, self.x
        elif self.turn and (not turning) and (abs(w) < 0.6 * self.W_CURVE or sg != self.csgn):
            self.turn = False
            if self.in_curve and self.phase == "plan" and abs(self.raw - self.c0raw) < 0.6 * self.units[self.idx]["ang"]:
                self.turn = True                             # a short dip of the yaw rate inside the curve: still in it
                return
            if self.in_curve:
                self.in_curve = False
                self.curve_end(abs(self.raw - self.c0raw), self.rsum / self.wsum if self.rn >= 5 else 0.5)
            elif abs(self.raw - self.c0raw) > 5.0 and self.cross is None and self.ramp is None:
                self.cross = self.x_turn                     # S bend without a climb: the flat crossing
        if not self.turn:
            return
        ang = abs(self.raw - self.c0raw)
        if abs(w) > 3.0 and ang > 15.0:
            self.rsum += abs(ay_g) * G
            self.wsum += w * w
            self.rn += 1
        if not self.in_curve and ang > self.CURVE_DEG:
            if self.phase == "plan" and ang < self.S_MAX_DEG and self.near_lc():
                return                                       # by the lane change and not much turned yet: an S bend
            self.in_curve = True
            self.curve_start()

    def curve_start(self):
        info = dict(L=self.x_turn, ramp=self.ramp, cross=self.cross)
        if self.phase == "map":
            if self.units is None:
                self.units, self.total = [], 0.0
                self.units.append(dict(sgn=self.csgn, ang=None, r=None, L=None, ramp=None, cross=None))
            elif abs(self.total) >= 690.0:               # back at the first curve: the map is complete
                self.units[0].update(info)
                self.idx = 0
                self.map_done()
            else:
                u = dict(sgn=self.csgn, ang=None, r=None)
                u.update(info)
                self.units.append(u)
            if self.phase == "map":
                self.idx = len(self.units) - 1
        # plan phase: the curve belongs to the unit whose straight the car was on (idx does not change)
        elif self.phase == "plan":
            self.check_heading()

    def check_heading(self):
        """the heading where this curve began, against the map: last ramp + the curves from the ramp's unit on"""
        if not self.CHECK or self.ramp_psi is None:
            return
        r = [i for i, u in enumerate(self.units) if u["ramp"] is not None]
        if not r:
            return
        n, k, exp = len(self.units), r[0], self.ramp_psi
        while k != self.idx:
            exp += self.units[k]["sgn"] * self.units[k]["ang"]
            k = (k + 1) % n
        err = (self.c0raw - exp + 360.0) % 720.0 - 360.0
        if abs(err) > self.CHECK:
            self.phase = "sync"                              # lost: V_MAP until the next ramp
            self.n_lost += 1

    def curve_end(self, ang, r):
        if self.phase == "map" and self.units is not None:
            u = self.units[self.idx]
            u["ang"], u["r"] = ang, r
            self.total += self.csgn * ang
        elif self.phase == "plan":
            self.idx = (self.idx + 1) % len(self.units)      # the straight before the next curve
        self.x, self.ramp, self.cross = 0.0, (0.0 if self.ramp_exit else None), None
        self.ramp_exit = False

    def map_done(self):
        key = map_key(self.units)
        if self.MAP_OUT:
            json.dump(dict(key=key, units=self.units), open(self.MAP_OUT, "w"))
        plan = None
        if self.PLAN == "pc" and self.PLAN_DIR:
            p = os.path.join(self.PLAN_DIR, key + ".json")
            if os.path.exists(p):
                plan, self.plan_src = json.load(open(p))["plan"], "pc"
        if plan is None:
            plan, self.plan_src = table_plan(self.units, *self.TAB, fine=self.FINE), "table"
        self.plan, self.phase = plan, "plan"

    def lower(self, key, i):
        v = self.plan[key][i]
        if v is not None:
            self.plan[key][i] = max(self.FLOOR, v - self.DOWN)
            self.n_warn += 1

    def warnings(self, t, io):
        """watch the place the car is in for a warning sign; lower its limit after a warning"""
        if not self.WARN or self.phase != "plan":
            return
        roll = abs(io.gyro[0] - self.b[0])
        az = io.acc[2]
        w = self.watch
        if w is not None:
            if w[0] == "vr":
                w[3] = min(w[3], az)
                if t > w[2]:
                    if w[3] < -self.KNOCK:
                        self.lower("vr", w[1])
                    self.watch = None
                return
            w[3] = max(w[3], roll)
            still = (self.in_curve and self.idx == w[1]) if w[0] == "vc" else self.in_zone("cross")
            if not still:
                if w[3] > self.ROLL:
                    self.lower(w[0], w[1])
                self.watch = None
            return
        if self.in_curve:
            self.watch = ["vc", self.idx, None, roll]
        elif self.in_zone("cross"):
            self.watch = ["vx", self.idx, None, roll]

    def in_zone(self, key):
        u = self.units[self.idx]
        return (not self.in_curve) and u[key] is not None and u[key] + ZONE[0] <= self.x <= u[key] + ZONE[1]

    def near_lc(self):
        u = self.units[self.idx]
        return any(u[k] is not None and u[k] - 0.3 <= self.x_turn <= u[k] + 1.0 for k in ("ramp", "cross"))

    def climbed(self):
        """a ramp: in the plan phase, re-set where the car is (the ramp's straight, or the curve before it when the
        ramp is at the curve's exit and the car is still turning)"""
        if self.phase in ("plan", "sync"):
            r = [i for i, u in enumerate(self.units) if u["ramp"] is not None]
            if not r:
                return
            r, n = r[0], len(self.units)
            if self.in_curve and self.units[r]["ramp"] < 0.3:
                if self.phase == "sync":
                    self.c0raw = self.raw - self.csgn * 0.9 * self.units[(r - 1) % n]["ang"]
                self.idx = (r - 1) % n
            elif not self.in_curve:
                self.idx, self.x, self.turn = r, self.units[r]["ramp"], False
            else:
                return
            self.phase = "plan"

    # ------------------------------------------------------------------ speed plan
    def limit(self):
        if self.phase != "plan":
            return self.V_MAP
        U, P, n = self.units, self.plan, len(self.units)

        def brake(v, d):
            return math.sqrt(v * v + 2.0 * self.A * max(0.0, d - self.MARGIN))
        cons = []
        i = self.idx
        if self.in_curve:
            u = U[i]
            cap = P["vc"][i]
            d = u["r"] * math.radians(max(0.0, u["ang"] - abs(self.raw - self.c0raw)))
            j = (i + 1) % n
        else:
            u = U[i]
            cap = P["vs"][i] if P.get("vs") else self.V_STR
            for key, vk in (("ramp", "vr"), ("cross", "vx")):
                if u[key] is not None and P[vk][i] is not None:
                    if u[key] + ZONE[0] <= self.x <= u[key] + ZONE[1]:
                        cap = min(cap, P[vk][i])
                    elif self.x < u[key]:
                        cons.append((u[key] + ZONE[0] - self.x, P[vk][i]))
            cons.append((u["L"] - self.x, P["vc"][i]))
            d = u["L"] - self.x + u["r"] * math.radians(u["ang"])
            j = (i + 1) % n
        for _ in range(2):                                 # two curves ahead
            u = U[j]
            for key, vk in (("ramp", "vr"), ("cross", "vx")):
                if u[key] is not None and P[vk][j] is not None:
                    cons.append((d + u[key] + ZONE[0], P[vk][j]))
            cons.append((d + u["L"], P["vc"][j]))
            d += u["L"] + u["r"] * math.radians(u["ang"])
            j = (j + 1) % n
        return min([cap] + [brake(v, dd) for dd, v in cons])

    # ------------------------------------------------------------------ speed estimate (real_v4)
    def drag(self):
        return self.Dc if self.in_curve else self.Ds.get(self.idx, self.D0)

    def estimate(self, dt, duty):
        self.v = max(0.0, self.v + dt * (self.K * (duty * self.V - self.v / self.KAPPA) - self.drag()))
        w = math.radians(abs(self.w))
        r = self.radius()
        if self.in_curve and w > 3.0 and r:
            e = r * w - self.v
            if self.t_str > 0.1:
                self.Ds[self.idx] = min(8.0, max(-8.0, self.Ds.get(self.idx, self.D0) - self.LEARN * 0.6 * e / self.t_str))
            self.t_str = 0.0
            self.v += e * min(1.0, dt / 0.03)
            self.Dc = min(8.0, max(-8.0, self.Dc - self.LEARN * 15.0 * e * dt))
        elif not self.in_curve:
            self.t_str += dt
        self.x += self.v * dt

    # ------------------------------------------------------------------ main loop
    def step(self, io):
        t, g = io.t, io.gyro
        pitch, yaw = -(g[1] - self.b[1]), g[2] - self.b[2]
        self.w += (yaw - self.w) * min(1.0, io.dt / 0.015)
        if self.m not in (1, 6) and t >= 2.0 + self.RUN_S:
            self._set(6, t)
        el = t - self.tm
        lim = 0.0
        if self.m == 1:
            for i in range(3):
                self.s[i] += g[i]
            self.n += 1
            self.vsum += io.vbat()
            io.duty = 0.0
            if el > 2.0:
                self.b, self.V = [x / self.n for x in self.s], self.vsum / self.n
                self.w = self.v = 0.0
                self._set(2, t)
        else:
            self.track(io.acc[1])
            self.estimate(io.dt, io.duty or 0.0)
            self.warnings(t, io)
            lim = self.limit()
            d = (lim / self.KAPPA + self.drag() / self.K) / self.V + self.GAIN * (lim - self.v)
            d = min(1.0, self.VT / self.V if self.VT > 0.0 else 1.0, max(0.0, d))
            fake = self.FAKE_X and not self.faked and self.phase == "plan" and self.in_zone("cross")
            if fake and self.FAKE_X == 2:
                self.idx, self.faked, fake = (self.idx + 2) % len(self.units), True, False
            if self.m == 2 and (pitch > self.CLIMB or fake) and t - 2.0 > 0.4 and t - self.t_climb > 1.0:
                self.faked = self.faked or bool(fake)
                self.t_climb = t
                ok = (not self.GATE or self.ramp_psi is None
                      or abs((self.raw - self.ramp_psi + 360.0) % 720.0 - 360.0) < self.GATE)
                if ok:                                       # the ramp: where it should be
                    self.ramp_psi = self.raw
                    if self.in_curve or self.turn:
                        self.ramp_exit = True
                    elif self.ramp is None:
                        self.ramp = self.x
                    self.climbed()
                    if self.WARN and self.phase == "plan":
                        r = [i for i, u in enumerate(self.units) if u["ramp"] is not None]
                        if r:
                            self.watch = ["vr", r[0], t + self.WATCH, 9.0]
                else:                                        # a climb somewhere else: brake, but keep the map's place
                    self.n_reject += 1
                self._set(4, t)
                d = 0.0
            elif self.m == 4:
                d = 0.0
                if el > self.BRAKE_S:
                    self._set(5, t)
            elif self.m == 5 and el > 0.7:
                self._set(2, t)
            io.duty = 0.0 if self.m == 6 else d
            self.raw += yaw * io.dt
        io.state["phase"] = "%s %s %d warn %d lost %d reject %d" % (self.phase, self.plan_src, self.idx, self.n_warn,
                                                                    self.n_lost, self.n_reject)
        self.k += 1
        if self.f and self.k % 2 == 0:
            self.f.write(",".join("%.4f" % x for x in (t, *g, *io.acc, io.duty)) + ",%d,%.3f,%s,%d,%.3f,%.3f\n" % (
                self.m, self.v, self.phase, self.idx, self.x, lim))
            self.f.flush()
