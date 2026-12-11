# -*- coding: utf-8 -*-
"""real_v6_learn.py - real_v5_loc that also learns the ramp speed while it drives (no ramp speed tuned beforehand)

Ramp speed  starts at VR0 (slow) and is raised by VR_UP after every ramp passed cleanly.  A pass is not clean when the
            IMU sees a hard knock on the bridge: vertical acceleration below -WARN_G within WATCH_S after the climb.
            Then the ramp speed goes down by VR_DOWN and never again comes back to the speed that gave the knock.
            (In the simulation the knock grows with the entry speed and shows up 0.1 - 0.5 m/s below the speed at which
            the car flips over at the ramp.)  The other speed limits (curves, crossing) are fixed parameters as in v5;
            V_RAMP is not used.  From the end of the curve before a lane change until the lane change the car holds
            the lane change speed, so straights between that curve and the ramp (other layouts) are covered.
            HOLD_G > 0: a lighter knock (below -HOLD_G) stops the raising there.
Lane check  after every curve set its radius is compared with the lane believed; two sets in a row that say the
            other lane swap the belief (a slow, bumpy first curve can give a wrong first decision).

Below, the description of real_v5_loc:

Same vehicle model, speed limits and parameters as real_v4.py.  What real_v4 assumed, this one measures:
  direction   the sign of the yaw rate in the first curve (a turn of more than CURVE_DEG)
  place       angle turned since the last lane change (0 ... 360 per lap), set again at the start of every curve set:
              the straight before it was
              - the lane change, if the car climbed (ramp) or swung against the turning direction (S bends), -> 8 deg
              - the plain straight otherwise                                                              -> 188 deg
  next lane change: ramp (bridge) or ground crossing; they alternate.  Not known yet -> treated as the ramp (slower).
  lane        the curve radius r = sum(lateral acc) / sum(yaw rate^2) over a whole curve set (outer about 0.56 m,
              inner about 0.44 m); afterwards it flips at every lane change
Until the place is known the car runs at the ramp speed V_RAMP; until the lane is known curves use the lower limit.
"""
import math


class Controller:
    CONTROL_HZ = 285

    def __init__(self, V_RAMP=3.2, V_OUT=4.2, V_X=4.4, V_IN=3.8, A_BRAKE=8.0, MARGIN_DEG=20.0, BRAKE_S=0.12, GAIN=2.5,
                 R_OUT=0.56, R_IN=0.44, K=2.9, KAPPA=2.0, D=0.3, LEARN=1.0, CLIMB_DPS=200.0, RUN_S=10.0, V_TARGET=0.0,
                 W_CURVE=1.5, CURVE_DEG=35.0, S_DPS=120.0, LANE_DEG=120.0, R_SPLIT=0.48,
                 VR0=2.8, VR_UP=0.25, VR_DOWN=0.3, VR_MAX=5.0, WARN_G=4.0, WATCH_S=0.6, W_LANE=3.0, HOLD_G=0.0, OUT=""):
        self.VT, self.CLIMB = V_TARGET, CLIMB_DPS
        self.V_RAMP, self.V_OUT, self.V_X, self.V_IN, self.A, self.MARGIN = V_RAMP, V_OUT, V_X, V_IN, A_BRAKE, MARGIN_DEG
        self.BRAKE_S, self.GAIN, self.R_OUT, self.R_IN = BRAKE_S, GAIN, R_OUT, R_IN
        self.K, self.KAPPA, self.D0, self.LEARN, self.RUN_S, self.OUT = K, KAPPA, D, LEARN, RUN_S, OUT
        self.W_CURVE, self.CURVE_DEG, self.S_DPS, self.LANE_DEG, self.R_SPLIT = W_CURVE, CURVE_DEG, S_DPS, LANE_DEG, R_SPLIT
        self.VR0, self.VR_UP, self.VR_DOWN, self.VR_MAX, self.WARN, self.WATCH = VR0, VR_UP, VR_DOWN, VR_MAX, WARN_G, WATCH_S
        self.HOLD = HOLD_G                            # > 0: a knock below -HOLD_G stops raising the ramp speed
        self.W_LANE = W_LANE                          # yaw rate [rad/s] above which a sample counts for the radius

    def setup(self, io):
        io.duty = 0.0
        self.m, self.tm = 1, 0.0
        self.s, self.n, self.b, self.vsum = [0.0] * 3, 0, [0.0] * 3, 0.0
        self.w, self.k, self.V, self.v = 0.0, 0, 2.7, 0.0
        self.sgn = 0                    # +1 / -1 once the turning direction is known
        self.raw = 0.0                  # integrated yaw [deg]
        self.anchor = None              # running angle at the start of the last lane change -> place
        self.next_ramp = None           # next lane change: True ramp, False crossing, None unknown
        self.lane = None                # "out" / "in": lane we are in
        self.turn = self.in_curve = False
        self.c0raw, self.rsum, self.wsum, self.rn = 0.0, 0.0, 0.0, 0
        self.seen_curve = False         # a whole straight has been watched since the last curve
        self.swing = self.climb = False # what that straight had
        self.t_climb, self.p_prev, self.flipped = -9.0, None, False
        self.Dc, self.Ds, self.t_str, self.key = self.D0, {}, 0.0, None
        self.vr, self.vr_cap = self.VR0, self.VR_MAX   # learned ramp speed and the ceiling found by a knock
        self.t_watch, self.azmin = None, 0.0           # watching the bridge after a climb
        self.nbad, self.lane_new = 0, False
        self.pre_lc = False                            # between the last curve before a lane change and the lane change            # curve sets in a row whose radius says the other lane
        self.f = open(self.OUT, "w") if self.OUT else None
        if self.f:
            self.f.write("time_s,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g,duty,mode,v_est,place,lane,v_ramp\n")

    def _set(self, m, t):
        self.m, self.tm = m, t

    def run(self):
        return self.sgn * self.raw

    def place(self):
        return None if self.anchor is None else (self.run() - self.anchor) % 360.0

    def flip(self):
        """a lane change: the lane swaps (once per lane change, even if the S bends swing the place back over 0)"""
        if self.flipped:
            return
        self.flipped = True
        if self.lane is not None:
            self.lane = "in" if self.lane == "out" else "out"

    # ------------------------------------------------------------------ where are we
    def track(self, ay_g):
        w = math.radians(abs(self.w))
        turning = w > self.W_CURVE and (self.sgn == 0 or self.w * self.sgn > 0)
        if not self.in_curve and self.sgn and self.w * self.sgn < -self.S_DPS:
            self.swing = True                               # S bend of the lane change (bridge or crossing)
        if turning and not self.turn:
            self.turn, self.c0raw, self.rsum, self.wsum, self.rn = True, self.raw, 0.0, 0.0, 0
        elif self.turn and not turning and w < 0.6 * self.W_CURVE:
            self.turn = False
            if self.in_curve:
                self.in_curve = False
                if self.lane is not None and not self.lane_new:
                    self.check_lane()
                self.lane_new = False
                self.decide_lane(self.LANE_DEG)
                p = self.place()
                if p is not None and (p > 300.0 or p < 40.0):
                    self.pre_lc = True                      # the lane change is the next thing (maybe after straights)
                self.seen_curve, self.swing, self.climb = True, False, False
        if not self.turn:
            return
        ang = abs(self.raw - self.c0raw)
        if w > self.W_LANE and ang > 20.0:
            self.rsum += abs(ay_g) * 9.80665
            self.wsum += w * w
            self.rn += 1
        if self.in_curve:
            self.decide_lane(150.0)
            return
        if ang <= self.CURVE_DEG:                           # S bends of the lane change turn less than CURVE_DEG
            return
        self.in_curve = True
        self.pre_lc = False
        if self.sgn == 0:
            self.sgn = 1 if self.w > 0 else -1
            if self.climb:                                  # climbed before the direction was known
                self.anchor = self.sgn * self.c0raw - 8.0
            return
        if not self.seen_curve:
            return
        # set the place again from the straight just passed
        c0 = self.sgn * self.c0raw
        lc = self.swing or self.climb
        new = c0 - (8.0 if lc else 188.0)
        p = self.place()
        if lc and not self.climb:                           # passed the crossing (no climb): the ramp is next
            if p is None or p > 270.0:
                self.flip()                                 # (the wrap at 0 has not happened yet)
            self.next_ramp = True
        q = (self.run() - new) % 360.0
        if p is None or min(abs(q - p), 360.0 - abs(q - p)) < 60.0:
            self.anchor = new
            self.p_prev = q

    def check_lane(self):
        """after every curve set: does its radius agree with the lane we believe?  Two sets in a row against -> swap
        (a wrong first decision, e.g. from a slow, bumpy first curve, would otherwise stay wrong for the whole run)"""
        if self.rn < 20:
            return
        r = self.rsum / self.wsum
        bad = (self.lane == "out" and r < self.R_SPLIT - 0.02) or (self.lane == "in" and r > self.R_SPLIT + 0.04)
        self.nbad = self.nbad + 1 if bad else 0
        if self.nbad >= 2:
            self.lane, self.nbad = ("in" if self.lane == "out" else "out"), 0

    def decide_lane(self, min_deg):
        """lane from the radius of the curve turned so far (only while the lane is not known)"""
        if self.lane is None and self.turn is not None and abs(self.raw - self.c0raw) > min_deg and self.rn >= 20:
            self.lane = "out" if self.rsum / self.wsum > self.R_SPLIT else "in"
            self.lane_new = True

    def lane_change(self, p):
        """the place passes 0: a lane change"""
        q = self.p_prev
        self.p_prev = p
        if p is not None and q is not None and q > 270.0 and p < 90.0:
            self.flip()
        if p is not None and 150.0 < p < 210.0:
            self.flipped = False

    # ------------------------------------------------------------------ control
    def limit(self):
        def before(v, deg_left, r):
            return math.sqrt(v * v + 2.0 * self.A * r * math.radians(max(0.0, deg_left - self.MARGIN)))
        p = self.place()
        if p is None:
            return self.vr
        if self.pre_lc and not self.in_curve:              # straights before the lane change: hold its speed
            return self.vr if self.next_ramp is not False else self.V_X
        base = self.V_OUT if self.lane == "out" else (self.V_IN if self.lane == "in" else min(self.V_OUT, self.V_IN))
        r = self.R_OUT if self.lane == "out" else self.R_IN
        if self.next_ramp is False:                         # crossing next
            if p > 180.0:
                return min(base if self.in_curve else max(base, self.V_X), before(self.V_X, 365.0 - p, r))
            if p < 20.0 and not self.in_curve:
                return self.V_X
            return base
        if p > 180.0:                                       # ramp next (or not known)
            return min(base, before(self.vr, 360.0 - p, r))
        if p < 5.0 and not self.in_curve:
            return self.vr
        return base

    def learn(self, t, az):
        """after a climb: watch the bridge for a hard knock, then set the ramp speed for the next time"""
        if self.t_watch is None:
            return
        self.azmin = min(self.azmin, az)
        if t - self.t_watch < self.WATCH:
            return
        if self.azmin < -self.WARN:
            self.vr_cap = self.vr - 0.5 * self.VR_DOWN
            self.vr = max(self.VR0 - self.VR_DOWN, self.vr - self.VR_DOWN)
        elif self.HOLD > 0.0 and self.azmin < -self.HOLD:
            self.vr_cap = self.vr                       # a light knock: stay at this speed from now on
        else:
            self.vr = min(self.vr_cap, self.vr + self.VR_UP)
        self.t_watch = None

    def drag(self):
        return self.Dc if self.in_curve else self.Ds.get(self.key, self.D0)

    def estimate(self, dt, duty):
        self.v = max(0.0, self.v + dt * (self.K * (duty * self.V - self.v / self.KAPPA) - self.drag()))
        w = math.radians(abs(self.w))
        if self.in_curve and w > 5.0:
            # lane not known yet: the outer radius (the higher speed, so the car rather slows down)
            e = (self.R_IN if self.lane == "in" else self.R_OUT) * w - self.v
            if self.t_str > 0.1:                            # what the model missed on the straight
                self.Ds[self.key] = min(8.0, max(-8.0, self.Ds.get(self.key, self.D0) - self.LEARN * 0.6 * e / self.t_str))
            self.t_str = 0.0
            self.v += e * min(1.0, dt / 0.03)
            self.Dc = min(8.0, max(-8.0, self.Dc - self.LEARN * 15.0 * e * dt))
        elif not self.in_curve:
            if self.t_str == 0.0:
                p = self.place()
                self.key = None if p is None else (int(90.0 < p < 270.0), self.next_ramp)
            self.t_str += dt

    def step(self, io):
        t, g = io.t, io.gyro
        pitch, yaw = -(g[1] - self.b[1]), g[2] - self.b[2]
        self.w += (yaw - self.w) * min(1.0, io.dt / 0.015)
        if self.m not in (1, 6) and t >= 2.0 + self.RUN_S:
            self._set(6, t)
        el = t - self.tm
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
            self.learn(t, io.acc[2])
            p = self.place()
            self.lane_change(p)
            self.estimate(io.dt, io.duty or 0.0)
            lim = self.limit()
            d = (lim / self.KAPPA + self.drag() / self.K) / self.V + self.GAIN * (lim - self.v)
            d = min(1.0, self.VT / self.V if self.VT > 0.0 else 1.0, max(0.0, d))
            near = p is None or p > 300.0 or p < 30.0
            if self.m == 2 and pitch > self.CLIMB and t - 2.0 > 0.4 and near and t - self.t_climb > 1.0:
                self.climb, self.t_climb = True, t
                self.pre_lc = False
                self.t_watch, self.azmin = t, 0.0
                if self.in_curve:
                    self.decide_lane(60.0)                  # the lane before the ramp, then the swap
                if p is None or p > 270.0:
                    self.flip()                             # the place jumps to 0 without passing the wrap
                if self.sgn:
                    self.anchor = self.run()
                self.p_prev = 0.0
                self.next_ramp = False                      # the crossing comes after the ramp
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
        self.k += 1
        if self.f and self.k % 2 == 0:
            p = self.place()
            self.f.write(",".join("%.4f" % x for x in (t, *g, *io.acc, io.duty)) + ",%d,%.3f,%.1f,%s,%.2f\n" % (
                self.m, self.v, -1.0 if p is None else p, self.lane or "-", self.vr))
            self.f.flush()
