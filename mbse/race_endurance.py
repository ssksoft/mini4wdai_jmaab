# -*- coding: utf-8 -*-
"""3-lap time attack against 5- and 10-minute endurance races (most laps wins), with the battery running down.

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/race_endurance.py           -> mbse/race_endurance_cells.csv, then the tables (about 1 h)
    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/race_endurance.py --report  -> tables only, from the CSV

A whole 10-minute race per car is too slow to simulate (72 cars x many races), so the races are built from lap data:
1. Cells: every combination x control setting x battery level runs 10 laps on the same 10 scenarios (car condition,
   mass, grip, IMU seed).  Kept per run: the laps, whether it left the course, and the battery charge it used.
2. Races (Monte Carlo): each car gets one scenario.  Lap by lap, the battery's rest voltage follows its discharge curve;
   lap time, course-out chance per lap and charge per lap are interpolated between the battery levels.
   Formats: 3 laps (fastest time), 5 min and 10 min (most laps; ties: who finished the last lap first).
   Course-out rules for the endurance races: "restart" = 10 s lost, then a start from rest; "out" = the car's race ends.
3. Every team picks its control setting for each format on separate draws: 3 laps -> fastest setting finishing >= 75 %,
   endurance -> most laps on average.

Assumed, not measured (besides those of race3.py): capacities and discharge curves below; LiPo cuts off at 3.45 V at rest
(R5); board current 0.05 A; the per-lap course-out chance does not change over a race except through the battery.
The mass damper is left out (race3.py: it never won, and its damping is not in the model).
"""
import bisect
import csv
import itertools
import os
import random
import statistics as st
import sys
import tempfile
from collections import Counter

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "3dsim", "MiniAI_PySim", "sil"))
CELLS = os.path.join(HERE, "race_endurance_cells.csv")

MOTOR = {"マッハダッシュPRO": 1.0, "ハイパーダッシュPRO": 0.86}
GEAR = {"3.5:1": 1.0, "3.7:1": 3.7 / 3.5}
NIMH_SET = dict(V_RAMP=3.57, V_OUT=3.85, V_X=4.66, V_IN=3.66, BRAKE_S=0.16, GAIN=1.0)
LIPO_SET = dict(V_RAMP=3.32, V_OUT=3.95, V_X=3.5, V_IN=3.3, BRAKE_S=0.23, GAIN=2.72, V_TARGET=3.61)
BATT = {   # levels (rest V), rest V - model V, ohm, mass change [kg], model gain, base setting, capacity [mAh], curve (SOC, rest V), cutoff
    "ニッケル水素 1900mAh": ((2.84, 2.70, 2.58, 2.45), 0.14, 0.25, 0.0, 2.9, NIMH_SET, 1900,
                         ((0.0, 2.20), (0.08, 2.44), (0.2, 2.52), (0.5, 2.60), (0.8, 2.68), (0.95, 2.74), (1.0, 2.84)), 0.0),
    "LiPo 300mAh": ((4.15, 3.95, 3.78, 3.60), 0.0, 0.10, -0.030, 3.7, LIPO_SET, 300,
                    ((0.0, 3.20), (0.05, 3.50), (0.15, 3.66), (0.3, 3.74), (0.5, 3.80), (0.7, 3.88), (0.9, 4.00), (1.0, 4.15)), 3.45),
    "LiPo 600mAh": ((4.15, 3.95, 3.78, 3.60), 0.0, 0.10, -0.023, 3.7, LIPO_SET, 600,
                    ((0.0, 3.20), (0.05, 3.50), (0.15, 3.66), (0.3, 3.74), (0.5, 3.80), (0.7, 3.88), (0.9, 4.00), (1.0, 4.15)), 3.45),
}
ROLLER = {"13mmプラ": (0.0065, 1.0, 0.0), "13mmベアリング": (0.0065, 0.6, 0.004), "19mmベアリング": (0.0095, 0.6, 0.006)}
BODY = {"標準": 0.0, "肉抜き -8g": -0.008}
CARS = [(1.2, 0.12, 0.03), (1.1, 0.0, 0.06), (1.2, 0.0, 0.06), (1.5, 0.18, 0.06)]
SCALES = (0.95, 1.00, 1.05, 1.10, 1.15, 1.20, 1.25)
LIMITS = ("V_RAMP", "V_OUT", "V_X", "V_IN")
N_SCEN, LAPS, BOARD_A, PENALTY_S = 10, 10, 0.05, 10.0
CONTROLLER = os.environ.get("CONTROLLER", "real_v4.py")   # file in 3dsim/MiniAI_PySim/controllers
COMBOS = list(itertools.product(MOTOR, GEAR, BATT, ROLLER, BODY))
FORMATS = (("3周", None, None), ("5分・再スタート", 300, "restart"), ("5分・一発退場", 300, "out"),
           ("10分・再スタート", 600, "restart"), ("10分・一発退場", 600, "out"))


def name(c):
    return " / ".join(c)


def setting(c, s):
    P = dict(BATT[c[2]][5])
    for k in LIMITS:
        P[k] = round(P[k] * s, 3)
    return P


def sim(a):
    import run_headless as RH
    import sil_core
    c, s, rest, (k0, fr, mw), dm, mt, dz, seed = a
    m, g = MOTOR[c[0]], GEAR[c[1]]
    _, dv0, ohm, dmb, gain, *_ = BATT[c[2]]
    rr, wf, dmr = ROLLER[c[3]]
    k, mass = k0 * m, 0.137 + dm + dmb + dmr + BODY[c[4]]
    sil_core.MOTORS["x"] = ("x", 7.0 * k / g, 13 * 0.1259 * k * g, 0.5 / k ** 2)
    sil_core.DRIVE_FRICTION["x"], sil_core.BATTERIES["x"] = fr, ("x", rest - dv0, ohm)
    out = os.path.join(tempfile.gettempdir(), "race_end_%d" % os.getpid())
    args = [os.path.join(ROOT, "3dsim", "MiniAI_PySim", "controllers", CONTROLLER), "--motor", "x", "--battery", "x",
            "--laps", str(LAPS), "--timeout", "22", "--quiet", "--seed", str(seed), "--out", out, "--mass", str(mass),
            "--param", "RUN_S=20"]
    for n, v in dict(setting(c, s), K=round(gain * m * g * 0.137 / mass, 3), KAPPA=round(2.0 * m / g, 3)).items():
        args += ["--param", "%s=%s" % (n, v)]
    for n, v in (("com_dz", -0.008 + dz), ("mu_wall", mw * wf), ("mu_tire", mt), ("roller_r", rr), ("roller_y", 0.0485 - rr)):
        args += ["--design", "%s=%s" % (n, v)]
    r = RH.main(args)
    q, tp, t0 = 0.0, 0.0, None                       # battery charge [A s] from the car's start until the run ends
    with open(os.path.join(out, "log.csv")) as fh:
        for x in csv.DictReader(fh):
            t = float(x["t_s"])
            if t0 is None and float(x["v_mps"]) > 0.3:
                t0 = t
            if t0 is not None:
                q += (float(x["duty"]) * float(x["i_motor_A"]) + BOARD_A) * (t - tp)
            tp = t
    return r["laps"], r["outcome"] == "ok", q / max(1e-6, tp - (t0 or 0.0))


def scenarios():
    rnd = random.Random(31)
    return [(rnd.choice(CARS), rnd.gauss(0, 0.001), rnd.gauss(1, 0.04), rnd.gauss(0, 0.0015), 7000 + i) for i in range(N_SCEN)]


def run_cells():
    from concurrent.futures import ProcessPoolExecutor
    sc = scenarios()
    keys = [(c, s, li, j) for c in COMBOS for s in SCALES for li in range(4) for j in range(N_SCEN)]
    J = [(c, s, BATT[c[2]][0][li]) + sc[j] for c, s, li, j in keys]
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2)) as ex:
        O = list(ex.map(sim, J, chunksize=8))
    with open(CELLS, "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.writer(fh)
        w.writerow(["combo", "scale", "level", "scenario", "finished", "mean_A", "laps"])
        for (c, s, li, j), (laps, ok, amp) in zip(keys, O):
            w.writerow([name(c), s, li, j, int(ok), round(amp, 4), " ".join("%.4f" % x for x in laps)])


def load():
    D = {}
    for r in csv.DictReader(open(CELLS, encoding="utf-8-sig")):
        laps = [float(x) for x in r["laps"].split()]
        D[(r["combo"], float(r["scale"]), int(r["level"]), int(r["scenario"]))] = (laps, r["finished"] == "1", float(r["mean_A"]))
    T = {}   # (combo, scale) -> per level: hazard, pooled steady lap, lap sd, per scenario (steady lap, start extra, mAh per lap)
    for c in COMBOS:
        for s in SCALES:
            lv = []
            for li in range(4):
                runs = [D[(name(c), s, li, j)] for j in range(N_SCEN)]
                crashes = sum(not ok for _, ok, _ in runs)
                hz = crashes / (sum(len(l) for l, _, _ in runs) + crashes)
                steady = [x for l, _, _ in runs for x in l[1:9]]
                pm = st.mean(steady) if steady else 99.0
                sd = st.pstdev(steady) if len(steady) > 1 else 0.0
                starts = [l[0] - st.mean(l[1:9]) for l, _, _ in runs if len(l) >= 3]
                ex0 = st.mean(starts) if starts else 0.5
                per = []
                for l, ok, amp in runs:
                    lap = st.mean(l[1:9]) if len(l) >= 3 else pm
                    per.append((lap, (l[0] - lap) if len(l) >= 3 else ex0, amp * lap / 3.6))
                lv.append((hz, sd, per))
            T[(name(c), s)] = lv
    return T


def interp(levels, v, vals):
    """vals per level (levels high -> low voltage); linear in voltage, held at the ends"""
    if v >= levels[0]:
        return vals[0]
    if v <= levels[-1]:
        return vals[-1]
    for i in range(len(levels) - 1):
        if levels[i] >= v >= levels[i + 1]:
            f = (levels[i] - v) / (levels[i] - levels[i + 1])
            return vals[i] + f * (vals[i + 1] - vals[i])


def rest_v(curve, soc):
    xs = [p[0] for p in curve]
    i = min(max(1, bisect.bisect_left(xs, soc)), len(xs) - 1)
    (x0, y0), (x1, y1) = curve[i - 1], curve[i]
    return y0 + (y1 - y0) * (min(max(soc, 0.0), 1.0) - x0) / (x1 - x0)


def drive(rnd, c, lv, j, fmt):
    """one car, one race -> score (lower is better): 3 laps -> time or None; endurance -> (-laps, time of last lap)"""
    _, limit, rule = fmt
    levels, cap, curve, cut = BATT[c[2]][0], BATT[c[2]][6], BATT[c[2]][7], BATT[c[2]][8]
    per = lambda v, k: interp(levels, v, [x[2][j][k] for x in lv])     # noqa: E731
    hz = lambda v: interp(levels, v, [x[0] for x in lv])                # noqa: E731
    sdv = lambda v: interp(levels, v, [x[1] for x in lv])               # noqa: E731
    if limit is None:
        v = levels[0]
        t = per(v, 1)
        for _ in range(3):
            if rnd.random() < hz(v):
                return None
            t += per(v, 0) + rnd.gauss(0, sdv(v))
        return t
    t, laps, last, soc, fresh = 0.0, 0, 0.0, 1.0, True
    while True:
        v = rest_v(curve, soc)
        if v < cut:
            break
        lap = per(v, 0) + rnd.gauss(0, sdv(v)) + (per(v, 1) if fresh else 0.0)
        if rnd.random() < hz(v):
            if rule == "out":
                break
            t += PENALTY_S + lap * rnd.random()
            fresh = True
            if t > limit:
                break
            continue
        if t + lap > limit:
            break
        t += lap
        laps, last, fresh = laps + 1, t, False
        soc -= per(v, 2) / cap
    return (-laps, last)


def score_mean(rnd, c, T, s, fmt, n):
    lv = T[(name(c), s)]
    x = [drive(rnd, c, lv, rnd.randrange(N_SCEN), fmt) for _ in range(n)]
    if fmt[1] is None:
        ok = [t for t in x if t is not None]
        return (0, st.median(ok)) if len(ok) >= 0.75 * n else (1, -len(ok))
    return (st.mean(v[0] for v in x), 0)


def races(T, fmt, n_races=300):
    rnd = random.Random(5)
    pick = {name(c): min(SCALES, key=lambda s: score_mean(rnd, c, T, s, fmt, 40)) for c in COMBOS}
    rnd = random.Random(99)
    wins, podium, res = Counter(), Counter(), {name(c): [] for c in COMBOS}
    for _ in range(n_races):
        R = []
        for c in COMBOS:
            r = drive(rnd, c, T[(name(c), pick[name(c)])], rnd.randrange(N_SCEN), fmt)
            res[name(c)].append(r)
            if r is not None:
                R.append((r, name(c)))
        R.sort()
        if R:
            wins[R[0][1]] += 1
            for _, nm in R[:3]:
                podium[nm] += 1
    return pick, wins, podium, res


def report(T):
    summary = []
    for fmt in FORMATS:
        pick, wins, podium, res = races(T, fmt)
        n = sum(wins.values())
        hhi = sum((v / n) ** 2 for v in wins.values())
        print("\n=== %s: %d combinations won at least once, effective winners %.1f, top share %.0f %%"
              % (fmt[0], len(wins), 1 / hhi, 100 * max(wins.values()) / n))
        for nm, w in wins.most_common(8):
            x = res[nm]
            if fmt[1] is None:
                ok = [t for t in x if t is not None]
                val = "finish %3.0f%%  median %.3f s" % (100 * len(ok) / len(x), st.median(ok))
            else:
                val = "laps median %d" % st.median(-v[0] for v in x)
            print("%4d %4d  x%.2f  %s  %s" % (w, podium[nm], pick[nm], val, nm))
        for i, label in enumerate(("モーター", "ギア", "電池", "ローラー", "車体")):
            cnt = Counter()
            for nm, v in wins.items():
                cnt[nm.split(" / ")[i]] += v
            print("  %s: %s" % (label, ", ".join("%s %d" % kv for kv in cnt.most_common())))
        summary.append((fmt[0], len(wins), 1 / hhi, max(wins.values()) / n))
    print("\nformat, winners, effective winners, top share")
    for s in summary:
        print("%s  %d  %.1f  %.0f%%" % (s[0], s[1], s[2], 100 * s[3]))


if __name__ == "__main__":
    if "--report" not in sys.argv and not os.path.exists(CELLS):
        run_cells()
    report(load())
