# -*- coding: utf-8 -*-
"""Platform variants: everything that differs between competitions, as data.  Requirements: PSR_V_*."""


class Variant:
    """Base of all variants: vehicle model (K, KAPPA, D, KB), limits by kind of place, race mode and its settings.

    Implements: DES_PF_VARIANT
    """
    vehicle = (2.9, 2.0, 0.3, 3.0)
    lim = dict(high=2.25, mid=3.3, small=4.2, curve=4.1)
    mode, mode_args, final = "endurance", {}, None
    v_map = 2.0

    def limits(self, final=False, tune=None):
        lim, a_brake = dict(self.lim, **(tune or {})), 3.0
        if final and self.final:
            lim["high"] *= self.final[0]
            a_brake *= self.final[1]
        return lim, a_brake


class GAT2026(Variant):
    """GAT2026: 3-minute endurance, NiMH 2 cells, MA chassis + Mach-Dash PRO.

    Implements: DES_PFV_G26
    """


class FSS2026(Variant):
    """FSS2026: 3-minute endurance, LiPo 1 cell, single-shaft chassis + FA-130 type motor, friction trap in the final.

    Implements: DES_PFV_F26
    """
    vehicle = (2.75, 1.9, 0.3, 3.0)
    final = (0.85, 0.7)                     # slopes 15 % slower, braking 30 % weaker


class FSS2025Stop(Variant):
    """FSS2025 event 1: 3 laps and stop on the line; NiMH; a course-out scores 0, so safer limits.

    Implements: DES_PFV_F25
    """
    lim = dict(high=2.1, mid=3.1, small=4.0, curve=3.9)
    mode, mode_args = "stop", dict(laps=3, a_stop=1.6)


class FSS2025Rally(FSS2025Stop):
    """FSS2025 event 2: 3 laps in 21.212 s.

    Implements: DES_PFV_F25
    """
    mode, mode_args = "rally", dict(laps=3, target=21.212, pace=1.12)


VARIANTS = dict(GAT2026=GAT2026, FSS2026=FSS2026, FSS2025_stop=FSS2025Stop, FSS2025_rally=FSS2025Rally)
