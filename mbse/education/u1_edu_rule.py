"""Scoring rules for MBSE education: does modelling your own car and the day's course pay, and is the best choice unique?

Data: newcourse2.json (5 strategies x 3 layouts x 8 start conditions x 10 cars, 10 laps, one run each).
Event: the course layout is drawn on the day; every team has its own car (one of 10) and runs K times, each run with a
drawn start condition.  A run's result: 10-lap time, or PEN seconds when the car courses out.
Teams choose a strategy (and declare a predicted total) from what they know:
  model+measure  knows its car and simulates the day's course       (outcomes of its car on this layout)
  model only     simulates the day's course with an average car      (all cars on this layout)
  experience     knows only the usual course, average car            (all cars on the usual course)
  guess          picks a strategy at random, predicts like experience
Rules:
  rank           points by place in each run (10-8-6-5-4-3-...), most points wins       (others' choices matter)
  absolute       sum of run results (time, PEN when out), lowest wins                    (no interaction)
  absolute+pred  absolute + LAM x |declared total - actual total|                        (prediction counts too)
"""
import json, os, random, statistics as st
from collections import Counter, defaultdict
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RES, OUTD = os.path.join(HERE, "results"), os.path.join(HERE, "runs")   # summaries (kept in git) / raw runs (not)
R = json.load(open(os.path.join(RES, "newcourse2.json"), encoding="utf-8"))
K, PEN, LAM = int(os.environ.get("K", "4")), float(os.environ.get("PEN", "30")), float(os.environ.get("LAM", "1.0"))
STRATS = list(dict.fromkeys(a[0][0] for a in R))
LAYS = list(dict.fromkeys(a[0][1] for a in R))
RES = defaultdict(list)                 # (strategy, layout, car) -> run results over the 8 start conditions
for a, laps, ok, vr in R:
    name, lay, piece, lane, rev, j = a
    RES[(name, lay, j)].append(sum(laps) if ok else PEN)
LEVELS = ("model+measure", "model only", "experience", "guess")
JA = {"model+measure": "モデル＋自分の車を実測", "model only": "モデルのみ（平均の車）", "experience": "経験だけ（いつものコース）", "guess": "勘（ランダム）"}


def known(level, lay, car):
    """outcome samples a team believes in, per strategy"""
    if level == "model+measure":
        return {s: RES[(s, lay, car)] for s in STRATS}
    if level == "model only":
        return {s: [x for c in range(10) for x in RES[(s, lay, c)]] for s in STRATS}
    return {s: [x for c in range(10) for x in RES[(s, LAYS[0], c)]] for s in STRATS}


def choose(level, lay, car, rnd):
    kn = known(level, lay, car)
    if level == "guess":
        s = rnd.choice(STRATS)
    else:
        s = min(STRATS, key=lambda x: st.mean(kn[x]))
    # declared total: K x the median-ish expectation (mean of believed outcomes)
    return s, K * st.mean(kn[s])


def uniqueness():
    """for a team that models and measures: how clearly is one strategy the best (gap to the 2nd, in s per run)"""
    gaps = []
    for lay in LAYS:
        for c in range(10):
            m = sorted(st.mean(RES[(s, lay, c)]) for s in STRATS)
            gaps.append(m[1] - m[0])
    return gaps


def event(rnd, teams):
    lay = rnd.choice(LAYS)
    picks = []
    for lvl, car in teams:
        s, d = choose(lvl, lay, car, rnd)
        runs = [rnd.choice(RES[(s, lay, car)]) for _ in range(K)]
        picks.append((lvl, s, d, runs))
    # rank rule: points per run among all teams
    pts = [0.0] * len(teams)
    P = [10, 8, 6, 5, 4, 3, 2, 1]
    for k in range(K):
        order = sorted(range(len(teams)), key=lambda i: (picks[i][3][k], rnd.random()))
        for place, i in enumerate(order):
            if picks[i][3][k] < PEN:
                pts[i] += P[place] if place < len(P) else 0
    absol = [sum(p[3]) for p in picks]
    pred = [sum(p[3]) + LAM * abs(p[2] - sum(p[3])) for p in picks]
    return lay, picks, {"rank": [-x for x in pts], "absolute": absol, "absolute+pred": pred}


if __name__ == "__main__":
    g = uniqueness()
    print("最善の一意性（モデル＋実測のチームから見た 1 位と 2 位の差、1 走あたり）: 中央値 %.2f s、0.1 s 未満 %d/%d、1 s 以上 %d/%d"
          % (st.median(g), sum(x < 0.1 for x in g), len(g), sum(x >= 1.0 for x in g), len(g)))
    rnd = random.Random(5)
    N = 20000
    teams_per_level = 2
    win = defaultdict(Counter)
    rank_sum = defaultdict(lambda: defaultdict(list))
    dev = defaultdict(list)
    choice = defaultdict(Counter)
    for _ in range(N):
        teams = [(lvl, rnd.randrange(10)) for lvl in LEVELS for _ in range(teams_per_level)]
        lay, picks, sc = event(rnd, teams)
        for p in picks:
            dev[p[0]].append(abs(p[2] - sum(p[3])))
            choice[(p[0], lay)][p[1]] += 1
        for rule, v in sc.items():
            order = sorted(range(len(teams)), key=lambda i: (v[i], rnd.random()))
            win[rule][teams[order[0]][0]] += 1
            for r, i in enumerate(order):
                rank_sum[rule][teams[i][0]].append(r + 1)
    print("\n%d チーム（知り方 4 段階 x 各 %d チーム）、%d 走で採点、コースアウトは %.0f 秒、予測のずれの重み %.1f、%d 大会"
          % (len(LEVELS) * teams_per_level, teams_per_level, K, PEN, LAM, N))
    for rule in ("rank", "absolute", "absolute+pred"):
        print("\n== %s" % {"rank": "順位で点（従来）", "absolute": "絶対評価（タイム合計、コースアウトは罰）", "absolute+pred": "絶対評価＋予測のずれ"}[rule])
        for lvl in LEVELS:
            print("   %-22s 優勝 %5.1f%%   平均順位 %.2f" % (JA[lvl], 100 * win[rule][lvl] / N, st.mean(rank_sum[rule][lvl])))
    print("\n予測（宣言した合計タイム）と実際のずれ、平均:")
    for lvl in LEVELS:
        print("   %-22s %.1f 秒" % (JA[lvl], st.mean(dev[lvl])))
    print("\nコースごとに選ばれた戦略（モデル＋実測 / 経験だけ）:")
    for lay in LAYS:
        for lvl in ("model+measure", "experience"):
            c = choice[(lvl, lay)]
            n = sum(c.values())
            print("   %-8s %-22s %s" % (lay[:4], JA[lvl], "  ".join("%s %2.0f%%" % (s.split(" ")[0] + ("" if not s.startswith("固定") else s.split(" ")[1]), 100 * v / n) for s, v in c.most_common())))
