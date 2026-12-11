# -*- coding: utf-8 -*-
"""Same course, other start place / start lane / running direction: does a controller tuned for the usual start still work?

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/race_course_var.py          (about 10 min; CONTROLLER=real_v5_loc.py for the other controller)
    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/race_course_var.py mbse/race_course_var_real_v4.csv    (table only)

Car: the best car of race_spec.py without a capacity limit (Mach-Dash PRO, 3.7:1, LiPo, 19 mm ball bearings, -8 g,
speed limits x1.20, V_TARGET 3.0), full battery, the 10 car conditions of race_endurance.py, 10 laps each.
Controller: env CONTROLLER (default real_v4.py, which assumes the usual start: start straight, inner lane, clockwise;
real_v5_loc.py finds its place by itself).  Raw results go to mbse/race_course_var_<controller>.csv.
Start places are pieces of the layout LC_UP, (bridge), LC_DOWN, R x4, S, S, R x4 (placed index); the car stands at the
start of the piece.  Reversed: the car stands at the same place facing the other way and runs the course backwards.
"""
import os
import statistics as st
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "3dsim", "mini4wd_course", "mjsim"))
import race_endurance as E  # noqa: E402
import race_spec as S  # noqa: E402

H, K = ("3.7:1", "19mmベアリング", "肉抜き -8g"), (1.20, 3.0)
STARTS = [(8, "スタートの直線（いつもの位置）"), (7, "スタート手前の直線"), (9, "スタート直後のカーブ入口"),
          (11, "そのカーブの途中"), (0, "レーンチェンジの手前"), (3, "レーンチェンジ直後のカーブ入口"), (5, "そのカーブの途中")]
LANES = ((1, "右レーン"), (-1, "左レーン"))
DIRS = ((False, "いつもの向き"), (True, "逆向き"))


def run(a):
    piece, lane, rev, j = a
    import m4wd_mj as MJ
    MJ.START_PIECE, MJ.LANE_OFFSET, MJ._COURSE = piece, 0.0585 * lane, None
    C = MJ.course()
    if rev:
        C["fin_f"], C["fin_l"] = -C["fin_f"], -C["fin_l"]
    laps, ok, _ = S.sim((H, K, S.LEVELS[0], E.scenarios()[j]))
    return a, laps, ok


def main():
    import csv
    ctrl = os.path.splitext(E.CONTROLLER)[0]
    out = os.path.join(HERE, "race_course_var_%s.csv" % ctrl)
    jobs = [(p, ln, rv, j) for rv, _ in DIRS for p, _ in STARTS for ln, _ in LANES for j in range(E.N_SCEN)]
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2)) as ex:
        R = list(ex.map(run, jobs))
    with open(out, "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.writer(fh)
        w.writerow(["reverse", "piece", "lane", "scenario", "finished", "laps"])
        for (p, ln, rv, j), laps, ok in R:
            w.writerow([int(rv), p, ln, j, int(ok), " ".join("%.4f" % x for x in laps)])
    report(out)


def report(path):
    import csv
    res = {}
    for r in csv.DictReader(open(path, encoding="utf-8-sig")):
        laps = [float(x) for x in r["laps"].split()]
        res.setdefault((r["reverse"] == "1", int(r["piece"]), int(r["lane"])), []).append((laps, r["finished"] == "1"))
    print("%s: 10 周の完走数、10 周の合計（完走した車）、3〜10 周目の 1 周平均" % os.path.basename(path))
    for rv, dn in DIRS:
        print("\n== %s" % dn)
        for p, pn in STARTS:
            for ln, lnn in LANES:
                v = res[(rv, p, ln)]
                fin = [l for l, ok in v if ok]
                tot = st.mean(sum(l) for l in fin) if fin else float("nan")
                late = st.mean(x for l in fin for x in l[2:10]) if fin else float("nan")
                print("  %-26s %s  完走 %2d/10  合計 %6.2f s  1周 %.3f s" % (pn, lnn, len(fin), tot, late))


if __name__ == "__main__":
    if len(sys.argv) > 1:
        report(sys.argv[1])
    else:
        main()
