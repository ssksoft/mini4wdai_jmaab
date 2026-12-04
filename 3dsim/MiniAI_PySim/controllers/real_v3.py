# -*- coding: utf-8 -*-
"""real_v3.py - measure the speed while driving and brake only as much as the ramp needs

The ramp always comes right after a 180 deg curve, so there  speed = yaw rate x curve radius.  On the way to the ramp the
allowed speed is  sqrt(V_RAMP^2 + 2 A_BRAKE x distance left);  the car brakes while it is faster than that and drives at
full power otherwise.  A slow car never brakes early, a fast car brakes earlier.  Everything else is real_v2.py.
HOME_V > 0: when the time is up, go on slowly (HOME_V in curves and at the ramp) and stop on the start straight.
OUT = path of a CSV to write a log in the same form as runFastest.m (empty: none).
"""
import math


class Controller:
    CONTROL_HZ = 285

    def __init__(self, V_RAMP=3.2, A_BRAKE=8.0, MARGIN_DEG=20.0, RADIUS=0.45, BRAKE_S=0.12, TAU=0.015, ZONE_DEG=170.0,
                 V_MAX=99.0, CAP_DUTY=0.5, RUN_DUTY=1.0, RUN_S=10.0, OUT="",
                 HOME_V=0.0, HOME_DELAY_S=0.0, HOME_MAX_S=10.0):
        self.V_RAMP, self.A_BRAKE, self.MARGIN, self.R = V_RAMP, A_BRAKE, MARGIN_DEG, RADIUS
        self.V_MAX, self.CAP_DUTY = V_MAX, CAP_DUTY
        self.HOME_V, self.HOME_DELAY, self.HOME_MAX = HOME_V, HOME_DELAY_S, HOME_MAX_S
        self.BRAKE_S, self.TAU, self.ZONE, self.RUN_DUTY, self.RUN_S, self.OUT = BRAKE_S, TAU, ZONE_DEG, RUN_DUTY, RUN_S, OUT

    def setup(self, io):
        io.duty = 0.0
        self.m, self.tm = 1, 0.0           # 1 WAIT 2 RUN 3 EARLY (speed limit) 4 BRAKE 5 AFTER 6 STOP
        self.s, self.n, self.b = [0.0] * 3, 0, [0.0] * 3
        self.psi, self.w, self.ramp, self.k = 0.0, 0.0, None, 0
        self.th, self.armed, self.tin = None, False, None      # way home: start time, seen another part of the course, on the straight since
        self.f = open(self.OUT, "w") if self.OUT else None
        if self.f:
            self.f.write("time_s,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g,duty,mode\n")

    def _set(self, m, t):
        self.m, self.tm = m, t

    def step(self, io):
        t, g = io.t, io.gyro
        pitch, yaw = -(g[1] - self.b[1]), g[2] - self.b[2]
        self.w += (yaw - self.w) * min(1.0, io.dt / self.TAU)
        # curves: over V_MAX, drive with CAP_DUTY (the yaw rate shows the speed only while turning)
        drive = min(self.RUN_DUTY, self.CAP_DUTY) if self.R * math.radians(abs(self.w)) > self.V_MAX else self.RUN_DUTY
        if self.m not in (1, 6) and t >= 2.0 + self.RUN_S and self.th is None:
            if self.HOME_V > 0.0:
                self.th = t
                self.V_RAMP, self.V_MAX, self.BRAKE_S = min(self.V_RAMP, self.HOME_V), min(self.V_MAX, self.HOME_V), 0.0
            else:
                self._set(6, t)
        if self.m != 6 and self.th is not None:
            ph = (-(self.psi - (-172.0 if self.ramp is None else self.ramp))) % 720.0
            e = (ph - 548.0 + 360.0) % 720.0 - 360.0                  # 0 = heading of the start straight, in the start lane
            if abs(e) > 100.0:
                self.armed = True
            if self.tin is None and self.armed and abs(e) < 25.0 and abs(self.w) < 150.0:
                self.tin = t
            if (self.tin is not None and t - self.tin >= self.HOME_DELAY) or t - self.th > self.HOME_MAX:
                self._set(6, t)
        el = t - self.tm
        if self.m == 1:
            for i in range(3):
                self.s[i] += g[i]
            self.n += 1
            io.duty = 0.0
            if el > 2.0:
                self.b = [x / self.n for x in self.s]
                self.psi = self.w = 0.0
                self._set(2, t)
        elif self.m in (2, 3):
            first = self.ramp is None
            togo = self.psi + 172.0 if first else 720.0 - abs(self.psi - self.ramp)      # degrees left to the ramp
            if pitch > 200.0 and t - 2.0 > 0.4 and abs(togo) < (90.0 if first else 45.0):
                self.ramp = self.psi
                self._set(4, t)
                io.duty = 0.0
            else:
                v = self.R * math.radians(abs(self.w))
                left = self.R * math.radians(max(0.0, togo - self.MARGIN))
                fast = -90.0 < togo < self.ZONE and v > math.sqrt(self.V_RAMP ** 2 + 2.0 * self.A_BRAKE * left)
                if fast != (self.m == 3):
                    self._set(3 if fast else 2, t)
                io.duty = 0.0 if fast else drive
        elif self.m == 4:
            io.duty = 0.0
            if el > self.BRAKE_S:
                self._set(5, t)
        elif self.m == 5:
            io.duty = drive
            if el > 0.7:
                self._set(2, t)
        else:
            io.duty = 0.0
        if self.m != 1:
            self.psi += yaw * io.dt
        self.k += 1
        if self.f and self.k % 2 == 0:
            self.f.write(",".join("%.4f" % x for x in (t, *g, *io.acc, io.duty)) + ",%d\n" % self.m)
            self.f.flush()
