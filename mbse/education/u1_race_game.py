"""Races between strategies on newcourse2.json: the course of each heat is drawn from a set of layouts.
Points 10-8-6-5-4-3-2-1, 0 when out; a team keeps its car (one of 10) for all heats; ties broken at random."""
import json, os, random, sys
from collections import Counter, defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
RES, OUTD = os.path.join(HERE, "results"), os.path.join(HERE, "runs")   # summaries (kept in git) / raw runs (not)
R = json.load(open(os.path.join(RES, "newcourse2.json"), encoding="utf-8"))
OUT = {}
for a, laps, ok, vr in R:
    name, lay, piece, lane, rev, j = a
    OUT[(name, (lay, piece, lane, rev), j)] = sum(laps) if ok else None
STRATS = list(dict.fromkeys(a[0][0] for a in R))
LAYS = list(dict.fromkeys(a[0][1] for a in R))
PTS = [10, 8, 6, 5, 4, 3, 2, 1]


def winners(teams, n, heats, lays, seed=1):
    rnd = random.Random(seed)
    V = sorted({k[1] for k in OUT if k[1][0] in lays})
    w = Counter()
    for _ in range(n):
        cars = [rnd.randrange(10) for _ in teams]
        pts = [0] * len(teams)
        for _ in range(heats):
            v = rnd.choice(V)
            fin = sorted((OUT[(s, v, c)], rnd.random(), i) for i, (s, c) in enumerate(zip(teams, cars)) if OUT[(s, v, c)] is not None)
            for place, (_, _, i) in enumerate(fin):
                pts[i] += PTS[place] if place < len(PTS) else 0
        best = max(pts)
        top = [i for i, x in enumerate(pts) if x == best]
        for i in top:
            w[i] += 1 / len(top)
    return w


if __name__ == "__main__":
    import statistics as st
    print("完走数と 10 周の平均（完走した車）")
    for s in STRATS:
        row = []
        for lay in LAYS:
            v = [OUT[k] for k in OUT if k[0] == s and k[1][0] == lay]
            f = [x for x in v if x is not None]
            row.append("%s %2d/%d %s" % (lay[:3], len(f), len(v), "%.2f" % st.mean(f) if f else "  -  "))
        print("  %-24s %s" % (s, "   ".join(row)))
    for title, lays in (("いつものコースだけ（事前に調べられる）", LAYS[:1]), ("当日発表の新しいコース（長円A・B）", LAYS[1:]), ("3 コースから抽選", LAYS)):
        for heats in (1, 3):
            w = winners(STRATS, 20000, heats, lays)
            print("\n=== %s、%d ヒート: 全戦略 1 チームずつの優勝率" % (title, heats))
            for i, s in enumerate(STRATS):
                print("   %-24s %5.1f%%" % (s, 100 * w[i] / 20000))
    print("\n=== 新しいコース、3 ヒート: 相手 4 チームが同じ戦略のとき、残る 1 チームの最善")
    for x in STRATS:
        row = [winners([y] + [x] * 4, 3000, 3, LAYS[1:], seed=7)[0] / 30 for y in STRATS]
        k = max(range(len(STRATS)), key=lambda i: row[i])
        print("  相手 %-24s → %-24s %3.0f%%（同じ戦略なら %3.0f%%）" % (x, STRATS[k], row[k], row[STRATS.index(x)]))
