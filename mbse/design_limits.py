# -*- coding: utf-8 -*-
"""Course-out speeds of commercial chassis set-ups on the AI-FT course pieces (3D physics, MuJoCo).

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/design_limits.py          -> mbse/design_limits.csv

Set-up = tyres x front weight x rollers x roller stance x mass (all commercial parts or simple modifications of them):
  tyres    24 mm low-profile / 26 mm / 31 mm large-diameter
  weight   none / 5 g setting weight at the front (centre of gravity 5 mm forward)
  rollers  13 mm plastic / 13 mm ball-bearing (half the wall drag) / 19 mm aluminium ball-bearing
  stance   standard / front and rear rollers 5 mm farther out (FRP or carbon plates)
  mass     137 g (the current car) / 122 g (lightened)
Pieces and physics: 3dsim/mini4wd_course/mjsim/aift_pieces.py.  The car is held at a set speed (ideal AI).
  Every piece is run from 15 start variants (lateral offset up to 8 mm, heading up to 1.7 deg); the limit is the
  worst of them.  With 5 variants the slope limit of one set-up moved by up to 0.2 m/s between variant sets, as much
  as the differences between set-ups, so fewer variants rank the set-ups by chance.
  slope:      bisection to 1 cm/s; every start variant has to stay within the 0.55 m jump rule
  lane change and curves: the set speed is raised in 0.1 m/s steps; the limit is the last speed where all start
              variants pass (above about 5 m/s the curves are chaotic, so the first failure counts)
The wave never failed below 8 m/s in the 3D model, so it is not measured here.
"""
import csv
import itertools
import os
import sys
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(REPO, "3dsim", "mini4wd_course", "mjsim"))
sys.dont_write_bytecode = True

TYRES = {"t24": ("小径 24 mm", dict(tire_d=0.024)), "t26": ("中径 26 mm", dict(tire_d=0.026)),
         "t31": ("大径 31 mm", dict(tire_d=0.031))}
WEIGHTS = {"w0": ("おもりなし", {}), "wF": ("前に 5 g", dict(com_dx=0.005, dm=0.005))}
ROLLERS = {"r13": ("13 mm 樹脂", {}), "r13b": ("13 mm ベアリング", dict(mu_wall=0.03)),
           "r19b": ("19 mm アルミ・ベアリング", dict(roller_r=0.0095, roller_y=0.039, mu_wall=0.03))}
STANCES = {"s0": ("標準", {}), "sW": ("前後 5 mm 外", dict(roller_front_x=0.0765, roller_rear_x=-0.0765))}
MASSES = {"m137": ("137 g", 0.137), "m122": ("122 g（軽量化）", 0.122)}
PIECES = ("slope", "lc", "curve0.41", "curve0.53", "curve0.64")


def design(key):
    t, w, r, s, m = key
    d = dict(mass=MASSES[m][1])
    for part in (TYRES[t][1], WEIGHTS[w][1], ROLLERS[r][1], STANCES[s][1]):
        d.update(part)
    d["mass"] += d.pop("dm", 0.0)
    return d


def slope_limit(A, segs, des, lo=1.8, hi=3.6, tol=0.01):
    model = A.build(segs, des)
    passes = lambda v: all(A.trial(model, v, dy=dy, dyaw=dyaw)[0] for dy, dyaw in A.STARTS)
    while hi - lo > tol:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if passes(mid) else (lo, mid)
    ok, _, info = A.trial(model, lo)
    return lo, info.get("v_crest")


STARTS = ((0.0, 0.0), (0.004, 0.0), (-0.004, 0.0), (0.0, 0.02), (0.0, -0.02),
          (0.002, 0.01), (-0.006, 0.0), (0.006, -0.01), (0.0, 0.03), (0.0, -0.03),
          (0.001, -0.005), (0.003, 0.015), (-0.003, -0.015), (0.008, 0.0), (-0.008, 0.0))


def job(a):
    import aift_pieces as A
    A.STARTS = STARTS
    key, piece = a
    des = design(key)
    segs = A.pieces()[piece][0]
    if piece == "slope":
        v, vc = slope_limit(A, segs, des)
        return key, piece, round(v, 3), round(vc, 3)
    v, why, _ = A.limit(segs, des, lo=3.0 if piece == "lc" else 3.5)
    return key, piece, round(v, 2), why


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    keys = list(itertools.product(TYRES, WEIGHTS, ROLLERS, STANCES, MASSES))
    with ProcessPoolExecutor(max(2, (os.cpu_count() or 4) - 1)) as ex:
        res = list(ex.map(job, [(k, p) for k in keys for p in PIECES], chunksize=2))
    rows = []
    for k in keys:
        r = dict(key="-".join(k), tyre=TYRES[k[0]][0], weight=WEIGHTS[k[1]][0], rollers=ROLLERS[k[2]][0],
                 stance=STANCES[k[3]][0], mass=MASSES[k[4]][0])
        for kk, p, v, x in res:
            if kk == k:
                r[p] = v
                if p == "slope":
                    r["slope_crest"] = x
        rows.append(r)
    with open(os.path.join(HERE, "design_limits.csv"), "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for r in sorted(rows, key=lambda r: -r["slope_crest"]):
        print("%-24s %-10s %-8s %-22s %-12s %-14s crest %.2f lc %.1f curve %.1f/%.1f/%.1f" % (
            r["key"], r["tyre"], r["weight"], r["rollers"], r["stance"], r["mass"], r["slope_crest"], r["lc"],
            r["curve0.41"], r["curve0.53"], r["curve0.64"]))
