# -*- coding: utf-8 -*-
"""One set of speed limits for every battery charge, for the model-based control (real_v4).

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/model_control.py      -> mbse/model_control.csv (about 15 min)

Random search over all charges together, then the best two settings on the same 120 scenarios per charge that
charge_settings.py used for the earlier control (real_v3), so that the rows "check ..." of both files compare directly.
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

FAIL_S = 12.0
RANGE = dict(V_RAMP=(2.8, 3.8), V_OUT=(3.8, 5.2), V_X=(3.6, 5.0), V_IN=(3.4, 4.8), BRAKE_S=(0.0, 0.12), GAIN=(1.0, 5.0))
START = dict(V_RAMP=3.76, V_OUT=3.92, V_X=4.52, V_IN=3.84, BRAKE_S=0.11, GAIN=3.98)      # best of the first search


def run(ex, sets, n, seed):
    """per setting and charge: list of 5-lap totals (None = did not finish)"""
    sc = Q.scen(n, seed)
    J = [("real_v4", P, car, rest - 0.14 + dv, ms, mt, dz, sd) for P in sets for rest in Q.REST for car, dv, ms, mt, dz, sd in sc]
    O = list(ex.map(C.sim, J, chunksize=4))
    return [[O[(i * len(Q.REST) + k) * n:(i * len(Q.REST) + k + 1) * n] for k in range(len(Q.REST))] for i in range(len(sets))]


def cost(per_charge):
    return st.mean(FAIL_S if t is None else t for x in per_charge for t in x)


if __name__ == "__main__":
    from concurrent.futures import ProcessPoolExecutor
    rnd = random.Random(4)
    new = lambda: {k: round(rnd.uniform(*r), 2) for k, r in RANGE.items()}
    near = lambda c: {k: round(min(max(c[k] + rnd.gauss(0, 0.1) * (r[1] - r[0]), r[0]), r[1]), 2) for k, r in RANGE.items()}
    rows = []
    with ProcessPoolExecutor(max(2, os.cpu_count() - 2)) as ex:
        S = [START] + [new() for _ in range(59)]
        for n, seed, keep, children in ((4, 1, 8, 2), (8, 2, 6, 1), (16, 3, 2, 0)):
            S = [s for _, s in sorted(zip([cost(x) for x in run(ex, S, n, seed)], S), key=lambda z: z[0])[:keep]]
            print("best so far", S[0], flush=True)
            S = S + [near(s) for s in S for _ in range(children)]
        for i, (s, res) in enumerate(zip(S, run(ex, S, 120, 77))):
            for rest, x in zip(Q.REST, res):
                ok = [t for t in x if t]
                rows.append(dict(setting=i + 1, rest_V=rest, finished=round(len(ok) / len(x), 3), five_laps_s=round(st.median(ok), 2), **s))
                print(rows[-1], flush=True)
    with open(os.path.join(HERE, "model_control.csv"), "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
