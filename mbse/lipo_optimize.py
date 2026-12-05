# -*- coding: utf-8 -*-
"""Best settings of the model-based control (real_v4) for Ni-MH and for a 1-cell LiPo, searched with the same effort.

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/lipo_optimize.py      -> mbse/lipo_optimize.csv (about 25 min)

A run that does not finish costs 20 s, so that the search prefers settings that finish. The best three per battery are
run on 120 scenarios per charge that the search never saw. LiPo resistance and mass saving are assumptions.
"""
import csv
import os
import random
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import charge_settings as Q  # noqa: E402
import speed_control as C  # noqa: E402

FAIL_S = 20.0
LIM = dict(V_RAMP=(2.6, 3.8), V_OUT=(3.5, 5.0), V_X=(3.5, 5.0), V_IN=(3.2, 4.5), BRAKE_S=(0.0, 0.3), GAIN=(1.0, 6.0))
BATT = {   # rest voltages, rest V - model V, ohm, mass change, model gain K, extra search range
    "NiMH": ((2.84, 2.45), 0.14, 0.25, 0.0, 2.9, {}),
    "LiPo": ((4.10, 3.65), 0.0, 0.10, 0.0, 3.7, dict(V_TARGET=(2.2, 4.1))),
    "LiPo -30 g": ((4.10, 3.65), 0.0, 0.10, -0.030, 3.7, dict(V_TARGET=(2.2, 4.1))),
}
START = dict(V_RAMP=3.2, V_OUT=4.2, V_X=4.4, V_IN=3.8, BRAKE_S=0.12, GAIN=2.5)      # on the car now


def run(ex, b, sets, n, seed):
    volts, dv0, r, dm, k, _ = BATT[b]
    sc = Q.scen(n, seed)
    J = [("real_v4", dict(P, K=k), car, v - dv0 + dv, ms + dm, mt, dz, sd, r)
         for P in sets for v in volts for car, dv, ms, mt, dz, sd in sc]
    O, m = list(ex.map(C.sim, J, chunksize=4)), n * len(volts)
    return [[O[i * m + j * n:i * m + (j + 1) * n] for j in range(len(volts))] for i in range(len(sets))]


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    rows = []
    with ProcessPoolExecutor(max(2, os.cpu_count() - 2)) as ex:
        for b, (volts, *_, extra) in BATT.items():
            rnd, rng = random.Random(4), dict(LIM, **extra)
            near = lambda c: {k: round(min(max(c[k] + rnd.gauss(0, 0.1) * (r[1] - r[0]), r[0]), r[1]), 2) for k, r in rng.items()}
            S = [dict(START, **{k: r[1] for k, r in extra.items()})]
            S += [{k: round(rnd.uniform(*r), 2) for k, r in rng.items()} for _ in range(59)]
            for n, seed, keep, children in ((8, 1, 8, 2), (16, 2, 6, 1), (32, 3, 3, 0)):
                cost = [st.mean(FAIL_S if t is None else t for x in res for t in x) for res in run(ex, b, S, n, seed)]
                S = [s for _, s in sorted(zip(cost, S), key=lambda z: z[0])[:keep]]
                S = S + [near(s) for s in S for _ in range(children)]
            for i, (s, res) in enumerate(zip(S, run(ex, b, S, 120, 177))):
                for v, x in zip(volts, res):
                    ok = [t for t in x if t]
                    rows.append(dict(battery=b, setting=i + 1, rest_V=v, finished=round(len(ok) / len(x), 3),
                                     five_laps_s=round(st.median(ok), 2) if ok else None, **{k: s.get(k, "") for k in (*LIM, "V_TARGET")}))
                    print(rows[-1], flush=True)
    with open(os.path.join(HERE, "lipo_optimize.csv"), "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
