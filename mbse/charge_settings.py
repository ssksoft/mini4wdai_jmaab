# -*- coding: utf-8 -*-
"""Best settings of the speed-aware control (real_v3) for each battery charge.

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/charge_settings.py      -> mbse/charge_settings.csv (about 15 min)

The cars match the real one on 2026-12-04 (5 laps in 7.2 s at 2.67 V at rest, V_RAMP 3.2, V_MAX 4.0).
Every setting is run on the same 40 random scenarios; the fastest one that finishes at least 95 % (else the one that
finishes most often) is then run on 120 new scenarios, next to the current setting.
"""
import csv
import itertools
import os
import random
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import speed_control as C  # noqa: E402

CARS = [(1.2, 0.12, 0.03), (1.1, 0.0, 0.06), (1.2, 0.0, 0.06), (1.5, 0.18, 0.06)]      # motor speed, drive friction, wall drag
REST = (2.45, 2.60, 2.72, 2.84)                                                        # battery voltage at rest [V]
GRID = list(itertools.product((2.8, 3.2, 3.6), (3.5, 4.0, 4.5, 5.0), (0.06, 0.12)))    # V_RAMP, V_MAX, BRAKE_S
NOW = (3.2, 4.0, 0.12)


def scen(n, seed):
    r = random.Random(seed)
    return [(CARS[i % 4], r.gauss(0, 0.02), 0.137 + r.gauss(0, 0.001), r.gauss(1, 0.04), r.gauss(0, 0.0015), seed * 1000 + i) for i in range(n)]


def run(ex, rest, sets, sc):
    J = [("real_v3", dict(V_RAMP=a, V_MAX=b, BRAKE_S=c, CAP_DUTY=0.0), car, rest - 0.14 + dv, ms, mt, dz, sd)
         for a, b, c in sets for car, dv, ms, mt, dz, sd in sc]
    O, n = list(ex.map(C.sim, J, chunksize=4)), len(sc)
    out = []
    for i in range(len(sets)):
        x = [y for y in O[n * i:n * (i + 1)] if y]
        out.append((len(x) / n, st.median(x) if x else None))
    return out


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    rows = []
    with ProcessPoolExecutor(max(2, os.cpu_count() - 2)) as ex:
        for rest in REST:
            res = run(ex, rest, GRID, scen(40, 5))
            good = [(t, s) for s, (f, t) in zip(GRID, res) if f >= 0.95]
            best = min(good)[1] if good else max(zip([f for f, _ in res], GRID))[1]
            for s, (f, t) in zip(GRID, res):
                rows.append(dict(rest_V=rest, stage="search", V_RAMP=s[0], V_MAX=s[1], BRAKE_S=s[2], finished=round(f, 3), five_laps_s=t and round(t, 2)))
            for name, s, (f, t) in zip(("best", "current"), (best, NOW), run(ex, rest, [best, NOW], scen(120, 77))):
                rows.append(dict(rest_V=rest, stage="check " + name, V_RAMP=s[0], V_MAX=s[1], BRAKE_S=s[2], finished=round(f, 3), five_laps_s=t and round(t, 2)))
                print(rows[-1], flush=True)
            with open(os.path.join(HERE, "charge_settings.csv"), "w", newline="", encoding="utf-8-sig") as fh:
                w = csv.DictWriter(fh, fieldnames=list(rows[0]))
                w.writeheader()
                w.writerows(rows)
