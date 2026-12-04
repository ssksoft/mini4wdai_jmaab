# -*- coding: utf-8 -*-
"""Combined optimization: fastest 5 laps that still finish over the whole battery range.

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/optimize.py        -> mbse/optimize.csv + table on screen (about 10 min)

For each hardware configuration the control values are searched by successive halving on random scenarios
(battery charge, friction, wall drag, grip, mass, centre of gravity); the finalists and the current settings are then
run on 100 new scenarios that the search never saw.
"""
import csv
import os
import random
import statistics
from concurrent.futures import ProcessPoolExecutor

import sensitivity as SA

HERE = os.path.dirname(os.path.abspath(__file__))
FAIL_S = 14.0                      # time charged for a run that does not finish

CONFIGS = {   # label: (fixed values, battery range = open-circuit voltage under load, control ranges)
    "A ニッケル水素・今の車体": (dict(r=0.25, mass=0.137), (2.35, 2.72), {}),
    "B ニッケル水素・10 g 軽量化・ローラー抵抗 -25%": (dict(r=0.25, mass=0.127, mu_wall=0.045), (2.35, 2.72), {}),
    "C LiPo・今の重さのまま": (dict(r=0.10, mass=0.137), (3.60, 4.05), dict(V_TARGET=(2.2, 3.2))),
    "D LiPo・35 g 軽い想定": (dict(r=0.10, mass=0.102), (3.60, 4.05), dict(V_TARGET=(2.0, 3.2))),
}
CONTROL = dict(BRAKE_S=(0.0, 0.24), EARLY_S=(0.0, 0.24), LEAD_DEG=(0.0, 60.0))
CURRENT = dict(BRAKE_S=0.12, EARLY_S=0.12, LEAD_DEG=30.0)


def scenarios(n, seed, vrange):
    rnd = random.Random(seed)
    out = []
    for _ in range(n):
        out.append((rnd.uniform(*vrange), rnd.gauss(0, 0.0015),
                    dict(voc=0.0, fr=rnd.gauss(0, 0.015), mw=rnd.gauss(0, 0.008), mass=rnd.gauss(0, 0.001), mt=rnd.gauss(0, 0.03))))
    return out


def jobs(fixed, ctl, sc):
    for voc, dz, v in sc:
        yield dict(SA.COMMON, **dict(fixed, **ctl), voc=voc, com_dz=-0.008 + dz), v


def evaluate(ex, fixed, cands, sc):
    J = [j for c in cands for j in jobs(fixed, c, sc)]
    o = list(ex.map(SA.simulate, J, chunksize=4))
    n = len(sc)
    return [o[n * i:n * (i + 1)] for i in range(len(cands))]


def cost(x):
    return statistics.mean(FAIL_S if t is None else t for t in x)


def main():
    rows = []
    rnd = random.Random(11)
    with ProcessPoolExecutor(max_workers=max(2, (os.cpu_count() or 4) - 2)) as ex:
        for name, (fixed, vr, extra) in CONFIGS.items():
            rng = dict(CONTROL, **extra)
            cur = dict(CURRENT, **({"V_TARGET": 2.65} if extra else {}))
            C = [cur] + [{k: round(rnd.uniform(*r), 3) for k, r in rng.items()} for _ in range(79)]
            for n, keep, seed in ((6, 20, 1), (14, 6, 2)):
                res = evaluate(ex, fixed, C, scenarios(n, seed, vr))
                C = [c for _, c in sorted(zip([cost(x) for x in res], C), key=lambda z: z[0])[:keep]]
            # local refinement around the best six
            near = [{k: round(min(max(c[k] + rnd.gauss(0, 0.08) * (r[1] - r[0]), r[0]), r[1]), 3) for k, r in rng.items()}
                    for c in C for _ in range(4)]
            C = C + near
            res = evaluate(ex, fixed, C, scenarios(20, 3, vr))
            C = [c for _, c in sorted(zip([cost(x) for x in res], C), key=lambda z: z[0])[:4]]
            for label, c, x in zip(["現在の設定"] + ["候補 %d" % (i + 1) for i in range(len(C))], [cur] + C,
                                   evaluate(ex, fixed, [cur] + C, scenarios(100, 99, vr))):
                ok = sorted(t for t in x if t is not None)
                rows.append(dict(config=name, design=label, finished=len(ok), runs=len(x),
                                 median_s=round(statistics.median(ok), 2) if ok else None,
                                 slowest_s=round(ok[-1], 2) if ok else None, **{k: c.get(k) for k in ("BRAKE_S", "EARLY_S", "LEAD_DEG", "V_TARGET")}))
                print(rows[-1], flush=True)
    with open(os.path.join(HERE, "optimize.csv"), "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    main()
