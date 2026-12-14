# -*- coding: utf-8 -*-
"""Rule proposal: spec motor and spec battery (handed out by the organiser), free gear / rollers / weight, free control,
most laps in a fixed time, and a battery capacity that may be too small to run flat out to the end.

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/race_spec.py            -> mbse/race_spec_cells.csv, then the tables (about 45 min)
    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/race_spec.py --report   -> tables only

Spec parts: Mach-Dash PRO (each car draws its own motor condition, as in race3.py), 1-cell LiPo (30 g lighter than AA).
Free hardware: gear 3.5 / 3.7, rollers 13 mm plastic / 13 mm ball bearing / 19 mm ball bearing, body standard / -8 g.
Free control: speed limits x 0.90 ... 1.25, and V_TARGET (duty cap = V_TARGET / battery voltage) 2.4 ... 3.9 V.
Lap data are built as in race_endurance.py (4 battery levels x 10 scenarios x 10 laps per hardware and control).

Per rule, every hardware picks its best control (on separate draws), then 300 races between the 12 cars. Shown:
- winners: how many hardware combinations won, effective number, top share
- hardware: spread of the expected score between hardware, each with its own best control
- control: what the best hardware loses with the control that is best without a capacity limit (re-tuning needed?)
- coupling: what a hardware loses with another hardware's best control (hardware and control must be chosen together?)
- luck: race-to-race spread of the score of one car
Course-out: 10 s lost, then a start from rest.  The course-out chance per lap gets a floor of 0.5 / 101 (see the
report of race_endurance.py: about 100 laps per cell cannot show smaller chances).
"""
import csv
import itertools
import os
import random
import statistics as st
import sys
import tempfile
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import race_endurance as E  # noqa: E402

CELLS = os.path.join(HERE, "race_spec_cells.csv")
BAT = "LiPo 300mAh"                      # electrical data and mass of race_endurance.py; the capacity is set per rule
LEVELS, CURVE, CUT = E.BATT[BAT][0], E.BATT[BAT][7], E.BATT[BAT][8]
HW = list(itertools.product(("3.5:1", "3.7:1"), E.ROLLER, E.BODY))
SCALES = (0.90, 0.95, 1.00, 1.05, 1.10, 1.15, 1.20, 1.25)
VTS = (2.4, 2.7, 3.0, 3.3, 3.6, 3.9)
CTRL = list(itertools.product(SCALES, VTS))
FLOOR = 0.5 / 101


def combo(h):
    return ("マッハダッシュPRO", h[0], BAT, h[1], h[2])


def hname(h):
    return " / ".join(h)


def sim(a):
    h, (s, vt), rest, scen = a
    c = combo(h)
    P = E.setting(c, s)
    P["V_TARGET"] = vt
    orig = E.setting
    E.setting = lambda c_, s_: P
    try:
        return E.sim((c, s, rest) + scen)
    finally:
        E.setting = orig


def run_cells():
    from concurrent.futures import ProcessPoolExecutor
    sc = E.scenarios()
    have = set()
    if os.path.exists(CELLS):
        have = {(r["hardware"], float(r["scale"]), float(r["v_target"])) for r in csv.DictReader(open(CELLS, encoding="utf-8-sig"))}
    keys = [(h, k, li, j) for h in HW for k in CTRL if (hname(h),) + k not in have for li in range(4) for j in range(E.N_SCEN)]
    if not keys:
        return
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2)) as ex:
        O = list(ex.map(sim, [(h, k, LEVELS[li], sc[j]) for h, k, li, j in keys], chunksize=8))
    new = not os.path.exists(CELLS)
    with open(CELLS, "a", newline="", encoding="utf-8-sig" if new else "utf-8") as fh:
        w = csv.writer(fh)
        if new:
            w.writerow(["hardware", "scale", "v_target", "level", "scenario", "finished", "mean_A", "laps"])
        for (h, (s, vt), li, j), (laps, ok, amp) in zip(keys, O):
            w.writerow([hname(h), s, vt, li, j, int(ok), round(amp, 4), " ".join("%.4f" % x for x in laps)])


def load():
    D = {}
    for r in csv.DictReader(open(CELLS, encoding="utf-8-sig")):
        D[(r["hardware"], float(r["scale"]), float(r["v_target"]), int(r["level"]), int(r["scenario"]))] = (
            [float(x) for x in r["laps"].split()], r["finished"] == "1", float(r["mean_A"]))
    T = {}
    for h in HW:
        for s, vt in CTRL:
            lv = []
            for li in range(4):
                runs = [D[(hname(h), s, vt, li, j)] for j in range(E.N_SCEN)]
                crashes = sum(not ok for _, ok, _ in runs)
                hz = crashes / (sum(len(l) for l, _, _ in runs) + crashes)
                steady = [x for l, _, _ in runs for x in l[1:9]]
                pm = st.mean(steady) if steady else 99.0
                starts = [l[0] - st.mean(l[1:9]) for l, _, _ in runs if len(l) >= 3]
                ex0 = st.mean(starts) if starts else 0.5
                per = [((st.mean(l[1:9]) if len(l) >= 3 else pm), ((l[0] - st.mean(l[1:9])) if len(l) >= 3 else ex0),
                        amp * (st.mean(l[1:9]) if len(l) >= 3 else pm) / 3.6) for l, _, amp in runs]
                lv.append((hz + FLOOR * (1 - hz), st.pstdev(steady) if len(steady) > 1 else 0.0, per))
            T[(hname(h), s, vt)] = lv
    return T


def drive(rnd, lv, j, limit, cap):
    """-> (score, mAh used): 3 laps (limit None) -> time or None; else (-laps, time of the last lap)"""
    per = lambda v, k: E.interp(LEVELS, v, [x[2][j][k] for x in lv])     # noqa: E731
    hz = lambda v: E.interp(LEVELS, v, [x[0] for x in lv])                # noqa: E731
    sdv = lambda v: E.interp(LEVELS, v, [x[1] for x in lv])               # noqa: E731
    if limit is None:
        v = LEVELS[0]
        t = per(v, 1)
        for _ in range(3):
            if rnd.random() < hz(v):
                return None, 0.0
            t += per(v, 0) + rnd.gauss(0, sdv(v))
        return t, 0.0
    t, laps, last, used, fresh = 0.0, 0, 0.0, 0.0, True
    while True:
        v = E.rest_v(CURVE, 1.0 - used / cap)
        if v < CUT:
            break
        lap = per(v, 0) + rnd.gauss(0, sdv(v)) + (per(v, 1) if fresh else 0.0)
        if rnd.random() < hz(v):
            t += E.PENALTY_S + lap * rnd.random()
            fresh = True
            if t > limit:
                break
            continue
        if t + lap > limit:
            break
        t, laps, last, fresh = t + lap, laps + 1, t + lap, False
        used += per(v, 2)
    return (-laps, last), used


def expected(rnd, T, h, k, limit, cap, n=60):
    x = [drive(rnd, T[(hname(h),) + k], rnd.randrange(E.N_SCEN), limit, cap)[0] for _ in range(n)]
    if limit is None:
        ok = [t for t in x if t is not None]
        return st.median(ok) if len(ok) >= 0.75 * n else 99.0 + (n - len(ok))      # seconds, lower is better
    return st.mean(v[0] for v in x)                                                # -laps, lower is better


def rule(T, label, limit, cap, free_ctrl=None):
    rnd = random.Random(5)
    E_ = {(h, k): expected(rnd, T, h, k, limit, cap) for h in HW for k in CTRL}
    best = {h: min(CTRL, key=lambda k: E_[(h, k)]) for h in HW}
    hw_best = min(HW, key=lambda h: E_[(h, best[h])])
    vals = sorted(E_[(h, best[h])] for h in HW)
    coupling = st.mean(E_[(h, best[g])] - E_[(h, best[h])] for h in HW for g in HW if g != h)
    ctrl_loss = None if free_ctrl is None else E_[(hw_best, free_ctrl[hw_best])] - E_[(hw_best, best[hw_best])]
    rnd = random.Random(99)
    wins, scores = Counter(), {h: [] for h in HW}
    for _ in range(300):
        R = []
        for h in HW:
            r, _ = drive(rnd, T[(hname(h),) + best[h]], rnd.randrange(E.N_SCEN), limit, cap)
            if r is not None:
                R.append((r, hname(h)))
                scores[h].append(r if limit is None else -r[0])
        if R:
            wins[min(R)[1]] += 1
    n = sum(wins.values())
    luck = st.mean(st.pstdev(v) for v in scores.values() if len(v) > 1)
    unit = "s" if limit is None else "周"
    sign = 1 if limit is None else -1
    print("\n=== %s" % label)
    print("優勝した組み合わせ %d / %d、実質 %.1f、最多 %.0f%%" % (len(wins), len(HW), 1 / sum((v / n) ** 2 for v in wins.values()),
                                                     100 * max(wins.values()) / n))
    print("ハードの差（最良と最悪、各自の最良の制御）: %.2f %s ／ 上位 3 つの差 %.2f %s" % (abs(vals[-1] - vals[0]), unit, abs(vals[2] - vals[0]), unit))
    if limit is not None:
        print("組み合わせの結び付き（他のハードの最良制御を使ったときの損）: %.2f %s" % (coupling, unit))
    r2 = random.Random(3)
    per_j = [st.mean(drive(r2, T[(hname(hw_best),) + best[hw_best]], j, limit, cap)[0][0] for _ in range(30)) if limit
             else 0.0 for j in range(E.N_SCEN)]
    if limit is not None:
        print("モーターの当たり外れ（最良の車、配られたモーターと車の状態ごとの期待値の幅）: %.1f 周" % (max(per_j) - min(per_j)))
    if ctrl_loss is not None:
        print("制御の調整し直し（容量制限なしの最良制御のままだと）: %.2f %s" % (ctrl_loss, unit))
    print("運（同じ車のレースごとのばらつき、標準偏差）: %.2f %s" % (luck, unit))
    for nm, w in wins.most_common(4):
        h = tuple(nm.split(" / "))
        print("  %3d勝  速度上限 x%.2f  V_TARGET %.1f  期待値 %.2f %s  %s" % (w, best[h][0], best[h][1], sign * E_[(h, best[h])], unit, nm))
    return best


def main():
    if "--report" not in sys.argv:
        run_cells()
    T = load()
    rule(T, "3周タイムアタック", None, 1e9)
    for minutes in (5, 10):
        limit = 60 * minutes
        free = rule(T, "%d分・容量制限なし" % minutes, limit, 1e9)
        rnd = random.Random(7)          # charge the best car uses when the capacity does not matter
        h0 = min(HW, key=lambda h: expected(random.Random(5), T, h, free[h], limit, 1e9))
        need = st.median(drive(rnd, T[(hname(h0),) + free[h0]], rnd.randrange(E.N_SCEN), limit, 1e9)[1] for _ in range(60))
        for f in (0.85, 0.70):
            rule(T, "%d分・容量 %.0f mAh（制限なしの最速車が使う量 %.0f mAh の %.0f%%）" % (minutes, need * f / 0.958, need, 100 * f),
                 limit, need * f / 0.958, free)


if __name__ == "__main__":
    main()
