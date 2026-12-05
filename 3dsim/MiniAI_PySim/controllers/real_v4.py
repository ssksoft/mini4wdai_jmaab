# -*- coding: utf-8 -*-
"""real_v4.py - model-based speed control: battery voltage + IMU + a small vehicle model

Vehicle model   dv/dt = K (duty x V_rest - v / KAPPA) - D          (D = drag, learned while driving)
Speed estimate  in curves: yaw rate x radius of the lane (outer / inner);  on straights: the model
Speed limits    by place on the course (heading after the ramp): outer curves, crossing, inner curves, ramp
Duty            what the model needs to hold the limit, plus a correction; full power while well below the limit
The same limits are meant to work for every battery charge, because the charge is an input of the model.
OUT = path of a CSV to write a log in the same form as runFastest.m (empty: none).
"""
import math


class Controller:
    CONTROL_HZ = 285

    def __init__(self, V_RAMP=3.2, V_OUT=4.2, V_X=4.4, V_IN=3.8, A_BRAKE=8.0, MARGIN_DEG=20.0, BRAKE_S=0.12, GAIN=2.5,
                 R_OUT=0.56, R_IN=0.44, K=2.9, KAPPA=2.0, D=0.3, LEARN=1.0, CLIMB_DPS=200.0, RUN_S=10.0, V_TARGET=0.0, OUT=""):
        self.VT = V_TARGET                 # > 0: duty never above V_TARGET / battery voltage (as in the firmware, for LiPo)
        self.CLIMB = CLIMB_DPS
        self.V_RAMP, self.V_OUT, self.V_X, self.V_IN, self.A, self.MARGIN = V_RAMP, V_OUT, V_X, V_IN, A_BRAKE, MARGIN_DEG
        self.BRAKE_S, self.GAIN, self.R_OUT, self.R_IN = BRAKE_S, GAIN, R_OUT, R_IN
        self.K, self.KAPPA, self.D0, self.LEARN, self.RUN_S, self.OUT = K, KAPPA, D, LEARN, RUN_S, OUT

    def setup(self, io):
        io.duty = 0.0
        self.m, self.tm = 1, 0.0
        self.s, self.n, self.b, self.vsum = [0.0] * 3, 0, [0.0] * 3, 0.0
        self.psi, self.w, self.ramp, self.k, self.V = 0.0, 0.0, None, 0, 2.7
        self.v, self.Dc, self.Ds, self.t_str, self.curve = 0.0, self.D0, [self.D0] * 4, 0.0, False
        self.i = 3                         # which straight: 0 ramp, 1 back (outer lane), 2 crossing, 3 start (inner lane)
        self.f = open(self.OUT, "w") if self.OUT else None
        if self.f:
            self.f.write("time_s,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g,duty,mode,v_est\n")

    def _set(self, m, t):
        self.m, self.tm = m, t

    def phase(self):
        return (-(self.psi - (-172.0 if self.ramp is None else self.ramp))) % 720.0

    def drag(self):
        return self.Dc if self.curve else self.Ds[self.i]

    def estimate(self, dt, duty, ph):
        self.v = max(0.0, self.v + dt * (self.K * (duty * self.V - self.v / self.KAPPA) - self.drag()))
        w = math.radians(abs(self.w))
        curve = abs((ph - 8.0 + 90.0) % 180.0 - 90.0) > 28.0 and w > 1.5
        if curve:
            e = (self.R_OUT if ph < 368.0 else self.R_IN) * w - self.v
            if not self.curve and self.t_str > 0.1:                         # what the model missed on the straight
                self.Ds[self.i] = min(8.0, max(-8.0, self.Ds[self.i] - self.LEARN * 0.6 * e / self.t_str))
            self.v += e * min(1.0, dt / 0.03)
            self.Dc = min(8.0, max(-8.0, self.Dc - self.LEARN * 15.0 * e * dt))
            self.t_str = 0.0
        else:
            self.t_str += dt
            self.i = int(((ph - 8.0 + 90.0) % 720.0) // 180.0)
        self.curve = curve

    def limit(self, ph):
        def before(v, deg_left, r):
            return math.sqrt(v * v + 2.0 * self.A * r * math.radians(max(0.0, deg_left - self.MARGIN)))
        if ph < 190.0:
            return self.V_OUT
        if ph < 365.0:
            return min(self.V_OUT, before(self.V_X, 360.0 - ph, self.R_OUT))
        if ph < 385.0:
            return self.V_X
        if ph < 550.0:
            return self.V_IN
        return min(self.V_IN, before(self.V_RAMP, 720.0 - ph, self.R_IN))

    def step(self, io):
        t, g = io.t, io.gyro
        pitch, yaw = -(g[1] - self.b[1]), g[2] - self.b[2]
        self.w += (yaw - self.w) * min(1.0, io.dt / 0.015)
        ph = self.phase()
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
                self.psi = self.w = self.v = 0.0
                self._set(2, t)
        else:
            self.estimate(io.dt, io.duty or 0.0, ph)
            # duty that holds the limit, plus a correction
            lim = self.limit(ph)
            d = (lim / self.KAPPA + self.drag() / self.K) / self.V + self.GAIN * (lim - self.v)
            d = min(1.0, self.VT / self.V if self.VT > 0.0 else 1.0, max(0.0, d))
            first = self.ramp is None
            togo = self.psi + 172.0 if first else 720.0 - abs(self.psi - self.ramp)
            if self.m == 2 and pitch > self.CLIMB and t - 2.0 > 0.4 and abs(togo) < (90.0 if first else 45.0):
                self.ramp = self.psi
                self._set(4, t)
                d = 0.0
            elif self.m == 4:
                d = 0.0
                if el > self.BRAKE_S:
                    self._set(5, t)
            elif self.m == 5 and el > 0.7:
                self._set(2, t)
            io.duty = 0.0 if self.m == 6 else d
        if self.m != 1:
            self.psi += yaw * io.dt
        self.k += 1
        if self.f and self.k % 2 == 0:
            self.f.write(",".join("%.4f" % x for x in (t, *g, *io.acc, io.duty)) + ",%d,%.3f\n" % (self.m, self.v))
            self.f.flush()
