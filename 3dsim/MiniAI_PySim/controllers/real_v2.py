# -*- coding: utf-8 -*-
"""real_v2.py - port of optimize_running.ino v2 (what the real car runs), for comparing and optimizing in simulation

V_TARGET > 0 scales the cruising duty with the resting battery voltage (duty = V_TARGET / V_rest, at most RUN_DUTY):
the firmware does not do this yet, but a LiPo cell needs it.
OUT = path of a CSV to write a log in the same form as runFastest.m (empty: none).
"""


class Controller:
    CONTROL_HZ = 285                      # measured on the car (log interval 7.0 ms, every 2nd step)

    def __init__(self, BRAKE_S=0.12, EARLY_S=0.12, LEAD_DEG=30.0, RUN_DUTY=1.0, V_TARGET=0.0, RUN_S=10.0, OUT=""):
        self.BRAKE_S, self.EARLY_S, self.LEAD_DEG = BRAKE_S, EARLY_S, LEAD_DEG
        self.RUN_DUTY, self.V_TARGET, self.RUN_S, self.OUT = RUN_DUTY, V_TARGET, RUN_S, OUT

    def setup(self, io):
        io.duty = 0.0
        self.m, self.tm = 1, 0.0           # modes as in the firmware: 1 WAIT 2 RUN 3 EARLY 4 BRAKE 5 AFTER 6 STOP
        self.s, self.n, self.b, self.vsum = [0.0] * 3, 0, [0.0] * 3, 0.0
        self.psi, self.ramp, self.k, self.duty = 0.0, None, 0, self.RUN_DUTY
        self.f = open(self.OUT, "w") if self.OUT else None
        if self.f:
            self.f.write("time_s,gx_dps,gy_dps,gz_dps,ax_g,ay_g,az_g,duty,mode\n")

    def _set(self, m, t):
        self.m, self.tm = m, t

    def step(self, io):
        t, g = io.t, io.gyro
        pitch, yaw = -(g[1] - self.b[1]), g[2] - self.b[2]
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
                self.b = [x / self.n for x in self.s]
                if self.V_TARGET > 0.0:
                    self.duty = min(self.RUN_DUTY, self.V_TARGET / (self.vsum / self.n))
                self.psi = 0.0
                self._set(2, t)
        elif self.m == 2:
            io.duty, togo = self.duty, None
            if self.ramp is not None:
                d = -1.0 if self.ramp < 0 else 1.0
                togo = d * (self.ramp + d * 720.0 - self.psi)
            where = abs(togo) < 45.0 if togo is not None else abs(self.psi + 172.0) < 90.0
            if pitch > 200.0 and t - 2.0 > 0.4 and where:
                self.ramp = self.psi
                self._set(4, t)
            elif togo is not None and -90.0 < togo < self.LEAD_DEG:
                self._set(3, t)
        elif self.m == 3:
            io.duty = 0.0
            if pitch > 200.0:
                self.ramp = self.psi
                self._set(4, t)
            elif el > self.EARLY_S:
                self._set(2, t)
        elif self.m == 4:
            io.duty = 0.0
            if el > self.BRAKE_S:
                self._set(5, t)
        elif self.m == 5:
            io.duty = self.duty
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
