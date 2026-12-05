# -*- coding: utf-8 -*-
"""One-at-a-time sensitivity of the lap time and the course-out rate, with run-to-run variation.

    3dsim/MiniAI_PySim/.venv/Scripts/python mbse/sensitivity.py        -> mbse/sensitivity.csv + table on screen

Every case is run N times with the same set of random variations (battery voltage, friction, wall drag, mass, grip),
so that cases can be compared with each other. Motors are scaled from the Mach-Dash PRO by their rated speed ratio k:
VMAX ~ k, stall force ~ k, winding resistance ~ 1/k^2.  gear = ratio / 3.5 (VMAX / gear, force x gear).
"""
import csv
import os
import random
import statistics
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
PYSIM = os.path.join(os.path.dirname(HERE), "3dsim", "MiniAI_PySim")
sys.path.insert(0, os.path.join(PYSIM, "sil"))
N = 12

BASES = {
    "NiMH": dict(voc=2.65, r=0.25, mass=0.135),                  # charged Ni-MH: estimate, not yet measured
    "LiPo": dict(voc=3.90, r=0.10, mass=0.135, V_TARGET=2.65),   # duty scaled with voltage
}
COMMON = dict(k=1.0, gear=1.0, friction=0.18, mu_wall=0.06, mu_tire=1.0, com_dz=-0.008, com_dx=0.0,
              roller_r=0.0065, roller_front_x=0.0715, roller_rear_x=-0.0715, BRAKE_S=0.12, EARLY_S=0.12, LEAD_DEG=30.0)
FACTORS = [   # (group, label, changes)
    ("電池", "電圧 -0.15 V", dict(dvoc=-0.15)), ("電池", "電圧 +0.15 V", dict(dvoc=0.15)),
    ("電池", "内部抵抗 -0.08 Ω", dict(dr=-0.08)), ("電池", "内部抵抗 +0.08 Ω", dict(dr=0.08)),
    ("モーター", "ハイパーダッシュPRO 相当", dict(k=0.86)), ("モーター", "レブチューン2 PRO 相当", dict(k=0.63)),
    ("ギア比", "3.7:1", dict(gear=3.7 / 3.5)), ("ギア比", "4:1", dict(gear=4.0 / 3.5)),
    ("車重", "-15 g", dict(dmass=-0.015)), ("車重", "-30 g", dict(dmass=-0.030)), ("車重", "+15 g", dict(dmass=0.015)),
    ("重心", "3 mm 低い", dict(com_dz=-0.011)), ("重心", "3 mm 高い", dict(com_dz=-0.005)),
    ("重心", "5 mm 前", dict(com_dx=0.005)), ("重心", "5 mm 後ろ", dict(com_dx=-0.005)),
    ("タイヤ", "グリップ -20%", dict(mu_tire=0.8)), ("タイヤ", "グリップ +20%", dict(mu_tire=1.2)),
    ("ローラー", "壁の抵抗 -50%", dict(mu_wall=0.03)), ("ローラー", "壁の抵抗 +50%", dict(mu_wall=0.09)),
    ("ローラー", "直径 9 mm", dict(roller_r=0.0045)), ("ローラー", "直径 19 mm", dict(roller_r=0.0095)),
    ("ローラー", "前を 5 mm 前へ", dict(roller_front_x=0.0765)), ("ローラー", "後ろを 5 mm 後ろへ", dict(roller_rear_x=-0.0765)),
    ("駆動系", "摩擦 -0.06 N", dict(friction=0.12)), ("駆動系", "摩擦 +0.06 N", dict(friction=0.24)),
    ("制御", "BRAKE_S 0.06", dict(BRAKE_S=0.06)), ("制御", "BRAKE_S 0.18", dict(BRAKE_S=0.18)),
    ("制御", "EARLY_S 0.06", dict(EARLY_S=0.06)), ("制御", "EARLY_S 0.18", dict(EARLY_S=0.18)),
    ("制御", "LEAD_DEG 15", dict(LEAD_DEG=15.0)), ("制御", "LEAD_DEG 45", dict(LEAD_DEG=45.0)),
]
VAR = []
_rnd = random.Random(7)
for _ in range(N):
    VAR.append(dict(voc=_rnd.gauss(0, 0.03), fr=_rnd.gauss(0, 0.015), mw=_rnd.gauss(0, 0.008),
                    mass=_rnd.gauss(0, 0.001), mt=_rnd.gauss(0, 0.03)))


def simulate(a):
    d, v = a
    import run_headless as RH
    import sil_core
    g = d["gear"]
    sil_core.MOTORS["x"] = ("x", 7.0 * d["k"] / g, 13.0 * 0.1259 * d["k"] * g, 0.50 / d["k"] ** 2)
    sil_core.DRIVE_FRICTION["x"] = max(0.0, d["friction"] + v["fr"])
    sil_core.BATTERIES["x"] = ("x", d["voc"] + d.get("dvoc", 0.0) + v["voc"], max(0.02, d["r"] + d.get("dr", 0.0)))
    args = [os.path.join(PYSIM, "controllers", "real_v2.py"), "--motor", "x", "--battery", "x", "--laps", "5", "--timeout", "18",
            "--quiet", "--out", os.path.join(tempfile.gettempdir(), "mbse_%d" % os.getpid()),
            "--mass", str(d["mass"] + d.get("dmass", 0.0) + v["mass"]), "--param", "RUN_S=15"]
    for key in ("BRAKE_S", "EARLY_S", "LEAD_DEG", "V_TARGET"):
        if key in d:
            args += ["--param", "%s=%s" % (key, d[key])]
    design = dict(com_dz=d["com_dz"], com_dx=d["com_dx"], roller_r=d["roller_r"], roller_y=0.0485 - d["roller_r"],
                  roller_front_x=d["roller_front_x"], roller_rear_x=d["roller_rear_x"],
                  mu_wall=max(0.001, d["mu_wall"] + v["mw"]), mu_tire=d["mu_tire"] + v["mt"])
    for key, x in design.items():
        args += ["--design", "%s=%s" % (key, x)]
    r = RH.main(args)
    return r["total"] if r["outcome"] == "ok" else None


def main():
    cases = [(b, "基準", "", dict(COMMON, **BASES[b])) for b in BASES]
    cases += [(b, g, lab, dict(COMMON, **dict(BASES[b], **ch))) for b in BASES for g, lab, ch in FACTORS]
    with ProcessPoolExecutor(max_workers=max(2, (os.cpu_count() or 4) - 2)) as ex:
        out = list(ex.map(simulate, [(d, v) for _, _, _, d in cases for v in VAR], chunksize=4))
    rows, ref = [], {}
    for i, (b, g, lab, d) in enumerate(cases):
        x = out[N * i:N * (i + 1)]
        ok = [t for t in x if t is not None]
        med = statistics.median(ok) if ok else None
        if g == "基準":
            ref[b] = med
        rows.append(dict(base=b, group=g, change=lab, finished=len(ok), runs=N, total_s=None if med is None else round(med, 2),
                         delta_s=None if med is None or ref[b] is None else round(med - ref[b], 2)))
    with open(os.path.join(HERE, "sensitivity.csv"), "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print("%-5s %-8s %-22s %2d/%d  %s  %s" % (r["base"], r["group"], r["change"], r["finished"], r["runs"], r["total_s"], r["delta_s"]))


if __name__ == "__main__":
    main()
