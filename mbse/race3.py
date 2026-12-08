# -*- coding: utf-8 -*-
"""Is the 3-lap time attack won by only a few part combinations?  Many simulated 3-lap races between promising
combinations of commercial Mini 4WD parts, each with its own tuned control (real_v4).

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/race3.py            -> mbse/race3_tune.csv, mbse/race3_races.csv (about 70 min)
    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/race3.py --report   -> tables from the CSVs

1. Tuning: every combination tries 8 control settings (speed limits x 0.95 ... 1.30) on the same 12 scenarios and keeps
   the fastest one that finishes at least 75 % (else the one that finishes most often).
2. Races: every combination starts once in each race.  A race has its own track condition (wall drag, grip); every car
   has its own condition (motor, drive friction: the 4 cars fitted to the real runs), battery charge, mass and IMU seed.
   Winner = fastest of the cars that finish 3 laps.

Assumed, not measured: Hyper-Dash PRO = 0.86 x the Mach-Dash PRO speed and force (rated speed ratio); gear ratio g scales
speed by 1/g and force by g; ball-bearing rollers have 40 % less wall drag; masses of the parts; LiPo 30 g lighter than two
AA cells, 0.10 ohm.  Mass damper: only its mass and a 2 mm lower centre of gravity (no damping of landings).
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
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "3dsim", "MiniAI_PySim", "sil"))
TUNE_CSV, RACE_CSV = os.path.join(HERE, "race3_tune.csv"), os.path.join(HERE, "race3_races.csv")

MOTOR = {"マッハダッシュPRO": 1.0, "ハイパーダッシュPRO": 0.86}
GEAR = {"3.5:1": 1.0, "3.7:1": 3.7 / 3.5}
BATT = {   # rest voltage range at the start (charged), rest V - model V, ohm, mass change [kg], model gain, base setting
    "ニッケル水素": ((2.74, 2.86), 0.14, 0.25, 0.0, 2.9,
                 dict(V_RAMP=3.57, V_OUT=3.85, V_X=4.66, V_IN=3.66, BRAKE_S=0.16, GAIN=1.0)),          # lipo_optimize.csv
    "LiPo 1セル": ((4.00, 4.15), 0.0, 0.10, -0.030, 3.7,
                 dict(V_RAMP=3.32, V_OUT=3.95, V_X=3.5, V_IN=3.3, BRAKE_S=0.23, GAIN=2.72, V_TARGET=3.61)),
}
ROLLER = {   # radius [m], wall drag factor, mass change [kg]
    "13mmプラ": (0.0065, 1.0, 0.0), "13mmベアリング": (0.0065, 0.6, 0.004), "19mmベアリング": (0.0095, 0.6, 0.006),
}
BODY = {"標準": (0.0, 0.0), "肉抜き -8g": (-0.008, 0.0), "マスダンパー +10g": (0.010, -0.002)}    # mass [kg], COM height [m]
CARS = [(1.2, 0.12, 0.03), (1.1, 0.0, 0.06), (1.2, 0.0, 0.06), (1.5, 0.18, 0.06)]   # motor speed, drive friction, wall drag (charge_settings.py)
SCALES = (0.95, 1.00, 1.05, 1.10, 1.15, 1.20, 1.25, 1.30)
LIMITS = ("V_RAMP", "V_OUT", "V_X", "V_IN")
N_TUNE, N_RACE = 12, 150
COMBOS = list(itertools.product(MOTOR, GEAR, BATT, ROLLER, BODY))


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
    c, P, (k0, fr, mw), rest, dm, mt, dz, seed, wall_env = a
    m, g = MOTOR[c[0]], GEAR[c[1]]
    _, dv0, ohm, dmb, gain, _ = BATT[c[2]]
    rr, wf, dmr = ROLLER[c[3]]
    dmbody, dzb = BODY[c[4]]
    k = k0 * m
    mass = 0.137 + dm + dmb + dmr + dmbody
    sil_core.MOTORS["x"] = ("x", 7.0 * k / g, 13 * 0.1259 * k * g, 0.5 / k ** 2)
    sil_core.DRIVE_FRICTION["x"], sil_core.BATTERIES["x"] = fr, ("x", rest - dv0, ohm)
    args = [os.path.join(ROOT, "3dsim", "MiniAI_PySim", "controllers", "real_v4.py"), "--motor", "x", "--battery", "x",
            "--laps", "3", "--timeout", "10", "--quiet", "--seed", str(seed),
            "--out", os.path.join(tempfile.gettempdir(), "race3_%d" % os.getpid()), "--mass", str(mass), "--param", "RUN_S=8"]
    # the team calibrates its vehicle model to its own motor, gear and mass
    for n, v in dict(P, K=round(gain * m * g * 0.137 / mass, 3), KAPPA=round(2.0 * m / g, 3)).items():
        args += ["--param", "%s=%s" % (n, v)]
    for n, v in (("com_dz", -0.008 + dz + dzb), ("mu_wall", mw * wf * wall_env), ("mu_tire", mt),
                 ("roller_r", rr), ("roller_y", 0.0485 - rr)):
        args += ["--design", "%s=%s" % (n, v)]
    r = RH.main(args)
    return r["total"] if r["outcome"] == "ok" else None


def car_draw(rnd, c, seed):
    lo, hi = BATT[c[2]][0]
    return (rnd.choice(CARS), rnd.uniform(lo, hi), rnd.gauss(0, 0.001), rnd.gauss(0, 0.0015), seed)


def tune(ex):
    rnd = random.Random(11)
    sc = [(rnd.choice(CARS), rnd.random(), rnd.gauss(0, 0.001), rnd.gauss(1, 0.04), rnd.gauss(0, 0.0015), 5000 + i)
          for i in range(N_TUNE)]
    J = []
    for c in COMBOS:
        lo, hi = BATT[c[2]][0]
        for s in SCALES:
            J += [(c, setting(c, s), car, lo + u * (hi - lo), dm, mt, dz, sd, 1.0) for car, u, dm, mt, dz, sd in sc]
    O = list(ex.map(sim, J, chunksize=4))
    rows = []
    for i, (c, s) in enumerate(itertools.product(COMBOS, SCALES)):
        x = [t for t in O[i * N_TUNE:(i + 1) * N_TUNE] if t]
        rows.append(dict(combo=name(c), scale=s, finished=round(len(x) / N_TUNE, 3), three_laps_s=round(st.median(x), 3) if x else ""))
    with open(TUNE_CSV, "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    return rows


def chosen(rows):
    best = {}
    for c in COMBOS:
        R = [r for r in rows if r["combo"] == name(c)]
        ok = [r for r in R if float(r["finished"]) >= 0.75 and r["three_laps_s"] != ""]
        best[name(c)] = float(min(ok, key=lambda r: float(r["three_laps_s"]))["scale"] if ok else
                              max(R, key=lambda r: float(r["finished"]))["scale"])
    return best


def races(ex, best):
    rnd = random.Random(23)
    J, meta = [], []
    for race in range(N_RACE):
        wall_env, grip = rnd.gauss(1.0, 0.10), rnd.gauss(1.0, 0.03)
        for c in COMBOS:
            car, rest, dm, dz, sd = car_draw(rnd, c, 100000 + race * 1000 + len(meta) % 1000)
            J.append((c, setting(c, best[name(c)]), car, rest, dm, grip * rnd.gauss(1, 0.02), dz, sd, wall_env))
            meta.append((race, name(c), best[name(c)], round(rest, 3)))
    O = list(ex.map(sim, J, chunksize=4))
    rows = [dict(race=r, combo=n, scale=s, rest_V=v, three_laps_s=t if t else "") for (r, n, s, v), t in zip(meta, O)]
    with open(RACE_CSV, "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def report():
    rows = list(csv.DictReader(open(RACE_CSV, encoding="utf-8-sig")))
    by = {}
    for r in rows:
        by.setdefault(int(r["race"]), []).append(r)
    wins, podium, fin, times = Counter(), Counter(), Counter(), {}
    for race, R in by.items():
        ok = sorted((float(r["three_laps_s"]), r["combo"]) for r in R if r["three_laps_s"])
        if ok:
            wins[ok[0][1]] += 1
            for _, n in ok[:3]:
                podium[n] += 1
        for r in R:
            fin[r["combo"]] += bool(r["three_laps_s"])
            if r["three_laps_s"]:
                times.setdefault(r["combo"], []).append(float(r["three_laps_s"]))
    n = len(by)
    print("races: %d, entrants per race: %d, combinations that won at least once: %d" % (n, len(COMBOS), len(wins)))
    print("HHI of wins: %.3f (1/HHI = %.1f effective winners)" % (sum((v / n) ** 2 for v in wins.values()),
                                                                     1 / sum((v / n) ** 2 for v in wins.values())))
    print("\nwins  podium  finish  median_s  combination")
    for c in sorted({r["combo"] for r in rows}, key=lambda c: (-wins[c], -podium[c], st.median(times.get(c, [99])))):
        if wins[c] or podium[c]:
            print("%4d  %6d  %5.0f%%  %8.3f  %s" % (wins[c], podium[c], 100 * fin[c] / n, st.median(times[c]), c))
    for i, label in enumerate(("motor", "gear", "battery", "roller", "body")):
        cnt = Counter()
        for c, v in wins.items():
            cnt[c.split(" / ")[i]] += v
        print("\nwins by %s: %s" % (label, ", ".join("%s %d" % kv for kv in cnt.most_common())))


if __name__ == "__main__":
    if "--report" not in sys.argv:
        from concurrent.futures import ProcessPoolExecutor
        with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 2)) as ex:
            rows = list(csv.DictReader(open(TUNE_CSV, encoding="utf-8-sig"))) if os.path.exists(TUNE_CSV) else tune(ex)
            races(ex, chosen(rows))
    report()
