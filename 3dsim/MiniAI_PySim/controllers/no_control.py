# -*- coding: utf-8 -*-
"""no_control.py - an ordinary Mini 4WD: the switch is on, the motor always gets the battery (duty 1), no sensing.
Used to compare an ordinary car with the controlled ones (mbse/education/u1_vs_normal.py).
Other parameters (the ones scripts pass to every controller) are accepted and ignored."""


class Controller:
    CONTROL_HZ = 100

    def __init__(self, DUTY=1.0, START_DELAY=0.5, **ignored):
        self.DUTY = DUTY
        self.START_DELAY = START_DELAY

    def setup(self, io):
        io.duty = 0.0

    def step(self, io):
        io.duty = 0.0 if io.t < self.START_DELAY else self.DUTY
