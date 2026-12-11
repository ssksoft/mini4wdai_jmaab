# -*- coding: utf-8 -*-
"""Declared-laps scoring: before the race every team declares how many laps it will run; the score rewards laps and
punishes the miss.  Does knowing your own car (measuring it) start to matter, when everyone optimises equally well?

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/race_declare.py      (needs mbse/race_spec_cells.csv; about 10 min)

Cars, lap data and course-out rule as in race_spec.py (spec motor and LiPo, no capacity limit, 12 hardware x 48 controls).
A car's real condition is one of the 10 scenarios of the lap data (motor, drive friction, wall drag, grip, mass, ...).
Teams: every hardware x 3 levels of knowing their own car, all choosing control and declaration optimally for what they know:
  measured   knows the scenario (has measured its car and fitted the model)
  partly     knows the motor and drive-train condition only (the car type), not grip, mass and so on
  none       knows nothing about its own car (uses the average car of the simulation)
Rules:  score = laps - lam x |laps - declared|  (lam 0 = plain most laps, 1, 3)
        "bid": score = declared if laps >= declared, else laps - (declared - laps)   (laps over the declaration do not count)
Sim-to-real gap: every real car runs (1 + g) x the laps the simulation gives, g ~ N(0, GAP_SD) (env GAP_SD, default 0.04;
GAP_SD=0 gives the simulation-only world).  "measured" knows g (from its own test runs), "partly" knows it to +-GAP_SD/2,
"none" does not know it.
"""
import itertools
import os
import random
import statistics as st
import sys
from collections import Counter, defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import race_endurance as E  # noqa: E402
import race_spec as S  # noqa: E402

N_SAMPLE, N_RACES = 24, 300
GAP_SD = float(os.environ.get("GAP_SD", "0.04"))   # sim-to-real gap of each real car's speed (real runs: about +4 %)
LEVELS = ("measured", "partly", "none")
LEVEL_JA = {"measured": "実測あり", "partly": "モーターと駆動系だけ測った", "none": "測っていない"}
RULES = (("予告なし（周回数だけ）", "abs", 0.0), ("周回数 − 1 × ずれ", "abs", 1.0), ("周回数 − 3 × ずれ", "abs", 3.0),
         ("予告超えは数えない（入札）", "bid", 1.0))
_T = None


def _init():
    global _T
    _T = S.load()


def _samples(a):
    h, k, j, limit, seed = a
    rnd = random.Random(seed)
    lv = _T[(S.hname(h),) + k]
    return [-S.drive(rnd, lv, j, limit, 1e9)[0][0] for _ in range(N_SAMPLE)]


def score(laps, d, rule):
    kind, lam = rule[1], rule[2]
    if kind == "abs":
        return laps - lam * abs(laps - d)
    return d if laps >= d else laps - lam * (d - laps)


def plan(dist, rule):
    """best declaration for a list of possible lap counts -> (expected score, declaration)"""
    import numpy as np
    x = np.asarray(dist, dtype=float)
    if rule[1] == "abs":                          # the median is the best declaration for any lam
        d = float(np.median(x))
        return float(np.mean(x - rule[2] * np.abs(x - d))), d
    c = np.unique(np.floor(x))[:, None]
    s = np.where(x[None, :] >= c, c, x[None, :] - rule[2] * (c - x[None, :])).mean(axis=1)
    i = int(np.argmax(s))
    return float(s[i]), float(c[i, 0])


def main():
    from concurrent.futures import ProcessPoolExecutor
    scen = E.scenarios()
    groups = defaultdict(list)                      # car type -> scenarios
    for j, s in enumerate(scen):
        groups[s[0]].append(j)
    info = {"measured": lambda j: (j,), "partly": lambda j: tuple(groups[scen[j][0]]), "none": lambda j: tuple(range(E.N_SCEN))}
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2), initializer=_init) as ex:
        for minutes in (5, 10):
            limit = 60 * minutes
            keys = [(h, k, j) for h in S.HW for k in S.CTRL for j in range(E.N_SCEN)]
            O = list(ex.map(_samples, [(h, k, j, limit, 1000 + i) for i, (h, k, j) in enumerate(keys)], chunksize=16))
            D = dict(zip(keys, O))
            print("\n######## %d 分（シミュレーションと実車のずれ ±%.0f%%）" % (minutes, 100 * GAP_SD))
            for rule in RULES:
                # each team's choice for each set of scenarios it cannot tell apart
                choice = {}
                for h in S.HW:
                    for lvl in LEVELS:
                        for js in set(info[lvl](j) for j in range(E.N_SCEN)):
                            best = max((plan([x for j in js for x in D[(h, k, j)]], rule), k) for k in S.CTRL)
                            choice[(h, lvl, js)] = (best[1], best[0][1])
                rnd = random.Random(99)
                wins, wins_lvl, err, top10 = Counter(), Counter(), defaultdict(list), Counter()
                scale_lvl = defaultdict(list)
                for _ in range(N_RACES):
                    R = []
                    for h, lvl in itertools.product(S.HW, LEVELS):
                        j = rnd.randrange(E.N_SCEN)
                        k, d = choice[(h, lvl, info[lvl](j))]
                        g = rnd.gauss(0, GAP_SD)
                        g_known = {"measured": g, "partly": g + rnd.gauss(0, GAP_SD / 2), "none": 0.0}[lvl]
                        d = round(d * (1 + g_known))
                        laps = round(-S.drive(rnd, _T_main[(S.hname(h),) + k], j, limit, 1e9)[0][0] * (1 + g))
                        R.append((score(laps, d, rule), rnd.random(), S.hname(h), lvl))
                        err[lvl].append(abs(laps - d))
                        scale_lvl[lvl].append(k[0])
                    R.sort(reverse=True)
                    wins[(R[0][2], R[0][3])] += 1
                    wins_lvl[R[0][3]] += 1
                    for r in R[:10]:
                        top10[r[3]] += 1
                n = sum(wins.values())
                hw = Counter()
                for (nm, _), v in wins.items():
                    hw[nm] += v
                print("\n=== %s（36 チーム = ハード 12 x 自分の車の知り方 3）" % rule[0])
                print("優勝したハード: 実質 %.1f / 12、最多 %.0f%%" % (1 / sum((v / n) ** 2 for v in hw.values()), 100 * max(hw.values()) / n))
                for lvl in LEVELS:
                    print("  %-16s 優勝 %3d%%  上位10に入った割合 %3.0f%%  予告とのずれ 平均 %4.1f 周  速度上限の平均 x%.3f"
                          % (LEVEL_JA[lvl], 100 * wins_lvl[lvl] / n, 100 * top10[lvl] / (10 * n), st.mean(err[lvl]), st.mean(scale_lvl[lvl])))


if __name__ == "__main__":
    _T_main = S.load()
    main()
